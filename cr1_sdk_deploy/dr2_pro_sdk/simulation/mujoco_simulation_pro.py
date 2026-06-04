"""
 * @file mujoco_simulation_pro.py
 * @brief simulation in MuJoCo
 * @author chenchangshuo
 * @version 1.4
 * @date 2026-03-30
 *
 * @copyright Copyright (c) 2024  DeepRobotics
"""

import os
import sys
# Fix conda robostack lib path for ROS2 type support
_conda_lib = os.path.join(os.environ.get("CONDA_PREFIX", ""), "lib")
if _conda_lib and os.path.isdir(_conda_lib):
    os.environ["LD_LIBRARY_PATH"] = _conda_lib + ":" + os.environ.get("LD_LIBRARY_PATH", "")
import time
import csv
from pathlib import Path

import numpy as np
import mujoco
import mujoco.viewer

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from drdds.msg import ImuData, ImuDataValue, Joints, JointsCmd, JointValue, MetaType

MODEL_NAME = "CR1PRO"
# Get the directory of the current Python file
CURRENT_DIR = Path(__file__).resolve().parent

# Define the XML path relative to the Python file
XML_PATH = CURRENT_DIR / "urdf_model" / "CR1-PRO-B1" / "CR1_PRO_B1_v3.xml"

# Convert to absolute path as string
XML_PATH = str(XML_PATH.resolve())
USE_VIEWER = True
DT = 0.001
RENDER_INTERVAL = 40
SAVE_INTERVAL = 100  # Steps between CSV writes

URDF_INIT = {
    "CR1PRO": np.array([0, ] * 29, dtype=np.float32)
}

virtual_joint_num = {
    "k1w": 0,
    "m20": 0,
    "CR1LEG": 0,
    "CR1PRO": 2,
    "CR1STANDARD": 0,
}


class MuJoCoSimulationNode(Node):
    def __init__(self,
                 model_key: str = MODEL_NAME,
                 xml_path: str = XML_PATH):
        super().__init__('mujoco_simulation_pro')

        self.robot_name = "CR1PRO"

        # 加载 MJCF
        if not os.path.isfile(xml_path):
            raise FileNotFoundError(f"Cannot find MJCF: {xml_path}")

        self.model = mujoco.MjModel.from_xml_path(xml_path)

        self.model.opt.timestep = DT
        self.data = mujoco.MjData(self.model)

        # 机器人自由度列表
        self.actuator_ids = [a for a in range(self.model.nu)]
        self.dof_num = len(self.actuator_ids)
        self.get_logger().info(f"model_key: {model_key}, dof = {self.dof_num}")
        if self.dof_num == 0:
            raise RuntimeError(
                f"Loaded model has zero actuator (nu=0): {xml_path}. "
                "Please use MJCF .xml with actuators."
            )

        self.virtual_joint_num = virtual_joint_num[self.robot_name]
        self.total_joint_num = self.dof_num + self.virtual_joint_num
        self.virtual_joint = np.zeros(self.virtual_joint_num, dtype=np.float32) if self.virtual_joint_num > 0 else None

        # Initialize torque history for CSV
        self.torque_history = []
        self.time_history = []
        self.csv_file = 'joint_torques.csv'
        with open(self.csv_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['time'] + [f'joint_{i}' for i in range(self.dof_num)])

        # 初始化站立姿态
        self._set_initial_pose(model_key)

        # 控制缓存
        self.kp_cmd = np.zeros((self.dof_num, 1), np.float32)
        self.kd_cmd = np.zeros_like(self.kp_cmd)
        self.pos_cmd = np.zeros_like(self.kp_cmd)
        self.vel_cmd = np.zeros_like(self.kp_cmd)
        self.tau_ff = np.zeros_like(self.kp_cmd)
        self.input_tq = np.zeros_like(self.kp_cmd)
        self.has_cmd = False

        # IMU
        self.timestamp = 0.0

        # ROS2 DDS 通信
        self.joint_pub = self.create_publisher(Joints, '/JOINTS_DATA', 50)
        self.imu_body_pub = self.create_publisher(ImuData, '/IMU_DATA_BODY', 50)
        self.imu_leg_pub = self.create_publisher(ImuData, '/IMU_DATA_LEG', 50)
        self.cmd_sub = self.create_subscription(JointsCmd, '/JOINTS_CMD', self._cmd_callback, 50)

        self.get_logger().info("DDS topics ready: /JOINTS_CMD, /JOINTS_DATA, /IMU_DATA_BODY, /IMU_DATA_LEG")

        # 可视化
        self.viewer = None
        if USE_VIEWER:
            try:
                self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
                self.viewer.cam.distance = 3.0
                self.viewer.cam.lookat = [0.0, 0.0, 0.8]
                self.viewer.cam.azimuth = 45.0
                self.viewer.cam.elevation = -30.0
            except Exception as e:
                self.get_logger().warning(f"Failed to launch viewer: {e}")

        dof_list = [0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0,
                    0.0, 0.0, 0.0, 0.0,
                    0.0, 0.0]
        self.arr_pos = np.array([0., 0., 0.9], dtype=np.float64)
        self.arr_quat = np.array([0., 0., 0., 1.0], dtype=np.float64)
        self.arr_init_dof = np.array(dof_list, dtype=np.float64)

    def _set_initial_pose(self, key: str):
        qpos0 = self.data.qpos.copy()
        qpos0[7:7 + self.dof_num] = URDF_INIT[key]
        qpos0[:3] = np.array([0, 0, 0.5])
        qpos0[3:7] = np.array([0.707, 0, -0.707, 0])
        self.data.qpos[:] = qpos0
        mujoco.mj_forward(self.model, self.data)

    def _cmd_callback(self, msg: JointsCmd):
        if len(msg.data) < self.dof_num:
            self.get_logger().warning(
                f"Received JointsCmd size {len(msg.data)} < required {self.dof_num}, ignore"
            )
            return

        # 兼容 dof 或 dof+virtual_joint 的命令长度
        for i in range(self.dof_num):
            cmd = msg.data[i]
            self.kp_cmd[i] = cmd.kp
            self.kd_cmd[i] = cmd.kd
            self.pos_cmd[i] = cmd.position
            self.vel_cmd[i] = cmd.velocity
            self.tau_ff[i] = cmd.torque
        self.has_cmd = True

    def save_torques_to_csv(self):
        if not self.torque_history or not self.time_history:
            return

        if len(self.torque_history[0]) != self.dof_num:
            self.get_logger().warning(
                f"Torque array size ({len(self.torque_history[0])}) does not match DoF ({self.dof_num})"
            )
            return

        try:
            with open(self.csv_file, 'a', newline='') as f:
                writer = csv.writer(f)
                for t, torques in zip(self.time_history[-SAVE_INTERVAL:], self.torque_history[-SAVE_INTERVAL:]):
                    writer.writerow([t] + list(torques))

            self.torque_history = self.torque_history[-SAVE_INTERVAL:]
            self.time_history = self.time_history[-SAVE_INTERVAL:]
        except Exception as e:
            self.get_logger().error(f"Failed to write to CSV: {e}")

    def start(self):
        step = 0
        last_time = time.time()
        init_time = time.time()

        # Initialize once, then hold a stable stand pose until external command arrives.
        # self._set_mimic_init_state()
        # mujoco.mj_forward(self.model, self.data)
        # self.pos_cmd[:] = self.data.qpos[7:7 + self.dof_num].reshape(-1, 1).astype(np.float32)
        # self.vel_cmd.fill(0.0)
        # self.kp_cmd.fill(self.default_hold_kp)
        # self.kd_cmd.fill(self.default_hold_kd)
        # self.tau_ff.fill(0.0)

        while rclpy.ok():
            if time.time() - last_time >= DT:
                last_time = time.time()
                step += 1

                # Before first /JOINTS_CMD, keep stand pose.
                # After first command, switch to command control.
                if not self.has_cmd:
                    self._set_mimic_init_state()
                    self.input_tq.fill(0.0)
                    self.data.ctrl[:] = 0.0
                else:
                    self._apply_joint_torque()

                if self.input_tq.size == 0 or self.input_tq.flatten().shape[0] != self.dof_num:
                    self.get_logger().warning(
                        f"Invalid torque array: size={self.input_tq.flatten().shape[0]}, expected={self.dof_num}"
                    )
                else:
                    self.torque_history.append(self.input_tq.flatten().copy())
                    self.time_history.append(self.timestamp)

                if step % SAVE_INTERVAL == 0 and self.torque_history:
                    self.save_torques_to_csv()

                # Simulate one step
                mujoco.mj_step(self.model, self.data)
                self.timestamp = time.time() - init_time
                self._publish_robot_state()

                # Visualize
                if self.viewer and step % RENDER_INTERVAL == 0:
                    try:
                        self.viewer.sync()
                    except Exception as e:
                        self.get_logger().warning(f"Viewer sync failed: {e}")

            rclpy.spin_once(self, timeout_sec=0.0)

    def _apply_joint_torque(self):
        q = self.data.qpos[7:7 + self.dof_num].reshape(-1, 1)
        dq = self.data.qvel[6:6 + self.dof_num].reshape(-1, 1)
        self.input_tq = (
            self.kp_cmd * (self.pos_cmd - q) +
            self.kd_cmd * (self.vel_cmd - dq)
        )
        self.data.ctrl[:] = self.input_tq.flatten()

    def _set_mimic_init_state(self):
        self.data.qpos[-self.dof_num:] = self.arr_init_dof.astype(np.float64)
        self.data.qpos[0:3] = self.arr_pos.astype(np.float64)
        self.data.qpos[3:7] = self.arr_quat.astype(np.float64)
        self.data.qvel[:] = np.zeros((35,), dtype=np.float64)

    def quaternion_to_euler(self, q):
        w, x, y, z = q
        t0 = 2.0 * (w * x + y * z)
        t1 = 1.0 - 2.0 * (x * x + y * y)
        roll = np.arctan2(t0, t1)
        t2 = 2.0 * (w * y - z * x)
        t2 = np.clip(t2, -1.0, 1.0)
        pitch = np.arcsin(t2)
        t3 = 2.0 * (w * z + x * y)
        t4 = 1.0 - 2.0 * (y * y + z * z)
        yaw = np.arctan2(t3, t4)
        return np.array([roll, pitch, yaw], dtype=np.float32)

    def _build_meta(self) -> MetaType:
        sec = int(self.timestamp)
        nanosec = int((self.timestamp - sec) * 1e9)
        stamp = Time()
        stamp.sec = sec
        stamp.nanosec = nanosec
        header = MetaType()
        header.frame_id = 0
        header.stamp = stamp
        return header

    def _publish_robot_state(self):
        q_world = self.data.sensordata[:4]
        rpy_rad = self.quaternion_to_euler(q_world)
        rpy_deg = rpy_rad * (180.0 / np.pi)

        body_acc = self.data.sensordata[4:7]
        angvel_b = self.data.sensordata[7:10]

        q = self.data.qpos[7:7 + self.dof_num]
        dq = self.data.qvel[6:6 + self.dof_num]
        tau = self.input_tq.flatten()

        # IMU body
        imu_body_msg = ImuData()
        imu_body_msg.header = self._build_meta()
        imu_body_msg.data = ImuDataValue()
        imu_body_msg.data.roll = float(rpy_deg[0])
        imu_body_msg.data.pitch = float(rpy_deg[1])
        imu_body_msg.data.yaw = float(rpy_deg[2])
        imu_body_msg.data.omega_x = float(angvel_b[0])
        imu_body_msg.data.omega_y = float(angvel_b[1])
        imu_body_msg.data.omega_z = float(angvel_b[2])
        imu_body_msg.data.acc_x = float(body_acc[0])
        imu_body_msg.data.acc_y = float(body_acc[1])
        imu_body_msg.data.acc_z = float(body_acc[2])
        self.imu_body_pub.publish(imu_body_msg)

        # IMU leg (仿真当前只有一套IMU，发布相同数据)
        imu_leg_msg = ImuData()
        imu_leg_msg.header = imu_body_msg.header
        imu_leg_msg.data = ImuDataValue()
        imu_leg_msg.data.roll = imu_body_msg.data.roll
        imu_leg_msg.data.pitch = imu_body_msg.data.pitch
        imu_leg_msg.data.yaw = imu_body_msg.data.yaw
        imu_leg_msg.data.omega_x = imu_body_msg.data.omega_x
        imu_leg_msg.data.omega_y = imu_body_msg.data.omega_y
        imu_leg_msg.data.omega_z = imu_body_msg.data.omega_z
        imu_leg_msg.data.acc_x = imu_body_msg.data.acc_x
        imu_leg_msg.data.acc_y = imu_body_msg.data.acc_y
        imu_leg_msg.data.acc_z = imu_body_msg.data.acc_z
        self.imu_leg_pub.publish(imu_leg_msg)

        joints_msg = Joints()
        joints_msg.header = self._build_meta()
        joints_msg.data = [JointValue() for _ in range(self.total_joint_num)]

        for i in range(self.dof_num):
            joint = joints_msg.data[i]
            joint.name = [32, 32, 32, 32]
            joint.data_id = 0
            joint.status_word = 1
            joint.position = float(q[i])
            joint.torque = float(tau[i])
            joint.velocity = float(dq[i])
            joint.motion_temp = 40.0
            joint.driver_temp = 45.0

        for i in range(self.dof_num, self.total_joint_num):
            joint = joints_msg.data[i]
            joint.name = [32, 32, 32, 32]
            joint.data_id = 0
            joint.status_word = 1
            joint.position = float(q[0])
            joint.torque = float(tau[0])
            joint.velocity = float(dq[0])
            joint.motion_temp = 40.0
            joint.driver_temp = 45.0

        self.joint_pub.publish(joints_msg)


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    rclpy.init()
    sim_node = None
    try:
        sim_node = MuJoCoSimulationNode()
        sim_node.start()
    except KeyboardInterrupt:
        pass
    finally:
        if sim_node is not None:
            if sim_node.viewer is not None:
                try:
                    sim_node.viewer.close()
                except Exception:
                    pass
            sim_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
