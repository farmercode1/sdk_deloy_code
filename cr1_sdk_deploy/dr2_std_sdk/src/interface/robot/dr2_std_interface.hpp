#pragma once

#include "basic_function.hpp"
#include "robot_interface.hpp"

/**
 * @class DR2StdInterface
 * @brief Hardware interface implementation for M20 series robots
 *
 * @details Specializes DDS interface for M20-specific configurations:
 * - Custom joint offset initialization
 * - Joint position calibration sequence
 * - Wheel joint special handling
 */
class DR2StdInterface : public interface::RobotInterface {
public:
    DR2StdInterface(const std::string& robot_name = "DR2STD")
        : interface::RobotInterface(robot_name, 21, 12, 8, 1, 0) {

    }
    ~DR2StdInterface(){};
};
