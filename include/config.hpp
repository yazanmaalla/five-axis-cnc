#pragma once

#include <array>
#include <string>


#include "kinematics.hpp"

namespace ik {

struct Input
{
    double tool_length{};
    UserFrame frame;
    ToolPose tool_tip;
    /* data */
};



Calibration loadCalibration(const std::string& path);

Input loadInput(const std::string& path);


}