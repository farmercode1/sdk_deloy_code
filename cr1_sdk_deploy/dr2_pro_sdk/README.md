## 🛠️ Secondary Development Guide

This SDK provides the motion control program for the DR2 Pro robot. This repository uses ROS2 to implement the entire Sim-to-sim and Sim-to-real workflow. 


```bash
# ros2 topic list
/IMU_DATA_BODY
/IMU_DATA_LEG
/JOINTS_CMD
/JOINTS_DATA
/parameter_events
/rosout


# ros2 node info /sdk_deploy 
/sdk_deploy
  Subscribers:
    /IMU_DATA_BODY: drdds/msg/ImuData
    /IMU_DATA_LEG: drdds/msg/ImuData
    /JOINTS_DATA: drdds/msg/Joints
    /parameter_events: rcl_interfaces/msg/ParameterEvent
  Publishers:
    /JOINTS_CMD: drdds/msg/JointsCmd
    /parameter_events: rcl_interfaces/msg/ParameterEvent
    /rosout: rcl_interfaces/msg/Log
  Service Servers:
    /sdk_deploy/describe_parameters: rcl_interfaces/srv/DescribeParameters
    /sdk_deploy/get_parameter_types: rcl_interfaces/srv/GetParameterTypes
    /sdk_deploy/get_parameters: rcl_interfaces/srv/GetParameters
    /sdk_deploy/list_parameters: rcl_interfaces/srv/ListParameters
    /sdk_deploy/set_parameters: rcl_interfaces/srv/SetParameters
    /sdk_deploy/set_parameters_atomically: rcl_interfaces/srv/SetParametersAtomically
  Service Clients:

  Action Servers:

  Action Clients:

```

## Contribution 

Everyone is welcome to contribute to this repo. If you discover a bug or optimize our training config, just submit a pull request and we will look into it.
## Sim-to-sim

```bash
pip install "numpy < 2.0" mujoco
git clone https://github.com/DeepRoboticsLab/sdk_deploy.git

# Compile
cd sdk_deploy
source /opt/ros/<ros-distro>/setup.bash
colcon build --packages-up-to dr2_pro_sdk --cmake-args -DBUILD_PLATFORM=x86 -DBUILD_SIM=on
```

```bash
# Run (Open 2 terminals)
# Terminal 1
export ROS_DOMAIN_ID=1
source install/setup.bash
ros2 run dr2_pro_sdk sdk_deploy

# Terminal 2 
export ROS_DOMAIN_ID=1
source install/setup.bash
python3 src/dr2_pro_sdk/simulation/mujoco_simulation_pro.py
```

### Control (Terminal 1)
> - z： default position
> - c： rl control default position
> - wasd：forward/leftward/backward/rightward
> - qe：clockwise/counter clockwise



# Sim-to-Real
This process is almost identical to simulation-simulation. You only need to add the step of connecting to Wi-Fi to transfer data, and then modify the compilation instructions.Real-robot control is divided into keyboard mode and gamepad control mode. You need to modify the RemoteCommandType parameter in the main function to select the desired mode.

```bash
# computer and gamepad should both connect to WiFi
# WiFi: ********
# Passward: 12345678 (If wrong, contact technical support)


# scp to transfer files to quadruped (open a terminal on your local computer) password is ' (a single quote)
scp -r ~/sdk_deploy user@10.21.33.103:~/sdk_deploy/

# ssh connect for remote development
ssh user@10.21.33.103
cd sdk_deploy
source /opt/ros/humble/setup.bash
colcon build --packages-select dr2_pro_sdk --cmake-args -DBUILD_PLATFORM=arm -DBUILD_SIM=off


sudo su # Root
source /opt/ros/humble/setup.bash #source ROS2 env
source /opt/robot/scripts/setup_ros2.sh
ros2 service call /MOTION_SDK_MODE drdds/srv/StdSrvInt32 command:\ 2 #0: 退出SDK模式  1:上肢SDK模式   2：全身SDK模式

# Run
source install/setup.bash
ros2 run dr2_pro_sdk sdk_deploy

# exit sdk mode：
ros2 service call /MOTION_SDK_MODE drdds/srv/StdSrvInt32 command:\ 0

```

### ⌨️ Keyboard Control
- z： default position
- c： rl control default position
- wasd：forward/leftward/backward/rightward
- qe：clockwise/counter clockwise

<!-- ### 🎮 Gamepad Control
- L1： default position
- L2： rl control default position
- R2： joint damping
- Left joystick：forward/leftward/backward/rightward
- Right joystick：clockwise/counter clockwise

user@host.v2.0:~/ccs/cr1_sdk_deploy$ sudo cp /usr/bin/su ./
user@host.v2.0:~/ccs/cr1_sdk_deploy$ sudo ./su -->
