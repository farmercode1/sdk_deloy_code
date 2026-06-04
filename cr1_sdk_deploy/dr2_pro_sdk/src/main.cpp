#include "humanoid_state_machine.hpp"

using namespace types;
MotionStateFeedback StateBase::msfb_ = MotionStateFeedback();

int main() {
  std::cout << "State Machine Start Running" << std::endl;
  rclcpp::init(0, 0);

  std::shared_ptr<humanoid::HumanoidStateMachine> fsm =
      std::make_shared<humanoid::HumanoidStateMachine>(RobotName::DR2PRO, RemoteCommandType::kKeyBoard);

  fsm->Start();
  fsm->Run();
  fsm->Stop();

  rclcpp::shutdown();
  return 0;
}
