#pragma once


#include <string>


#include "kinematics.hpp"

struct Input
{
    double tool_length{};
    UserFrame frame;
    ToolPose tool_tip;
};



Calibration loadCalibration(const std::string& path);

Input loadInput(const std::string& path);

