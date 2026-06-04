/**
 * @file idle_state.hpp
 * @brief robot need to confirm sensor input while in idle state
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-12-12
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */
#pragma once
#include "state_base.h"

namespace humanoid {
class IdleState : public StateBase {
public:
    IdleState(const RobotName& robot_name, const std::string& state_name, std::shared_ptr<ControllerData> data_ptr)
        : StateBase(robot_name, state_name, data_ptr) {
      }
  ~IdleState() {}

    virtual void OnEnter() {
        StateBase::msfb_.UpdateCurrentState(RobotMotionState::Idle);
    };

    virtual void OnExit() { }

    virtual void Run() {
    }

    virtual bool LoseControlJudge() { return false; }

    virtual StateName GetNextStateName() {

        if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) {
            std::cout << "safe_control_mode:" << std::dec << uc_ptr_->GetUserCommand()->safe_control_mode << std::endl;
            return StateName::kIdle;
        }

        if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::ZeroPos)) {
            return StateName::kZeroPos;
        }

        return StateName::kIdle;
    }
};

};