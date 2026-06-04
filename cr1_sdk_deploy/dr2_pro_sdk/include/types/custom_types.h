#pragma once

#include "common_types.h"

namespace types {
enum RobotName {
    DR2PRO = 0,
};

enum RobotMotionState {
    Idle = 0,
    JointDamping = 1,
    ZeroPos = 2,
    RLControlMode = 3,
};

enum RobotGaitType {
    HumanWALK = 0x21000,  // 普通走路
};

enum StateName {
    kInvalid = -1,
    kIdle = RobotMotionState::Idle,
    kJointDamping = RobotMotionState::JointDamping,
    kZeroPos = RobotMotionState::ZeroPos,
    kRLControl = RobotMotionState::RLControlMode,
};

enum RemoteCommandType {
    kKeyBoard = 0,
};

enum CommandIndex {
  kIndexDisable = 1,
  kIndexEnable = 2,
  kIndexMotorControl = 4,
  kIndexErrorReset = 17
};

};  // namespace types
