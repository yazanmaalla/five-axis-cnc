#pragma once


namespace ik {

constexpr double kMaxToolLength = 300.0;  // mm


struct Vec3
{
    double x{}, y{}, z{};
};

struct Calibration{
double off_x_c{}, off_y_c{}, off_z_c{};  
  double off_x_a{}, off_y_a{}, off_z_a{}; 
};

struct UserFrame {
  Vec3 offset;
  Vec3 rotation_deg;
};

struct ToolPose {
  Vec3 position;
  double a_deg{}, c_deg{};
};

struct Joints {
  double x{}, y{}, z{}; 
  double a_deg{}, c_deg{};
};




Joints inverse(const ToolPose& target, const UserFrame& frame, const Calibration& cal, double tool_length);


}

