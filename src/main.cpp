#include <cstdio>
#include <exception>
#include <iostream>

#include <cmath>
#include <limits>

#include "config.hpp"
// #include "kinematics.hpp"

int main(int argc, char **argv)
{
  if (argc > 3)
  {
    std::cerr << "usage: main [input.json] [calibration.json]\n";
    return 1;
  }
  const char *input_path = argc > 1 ? argv[1] : "config/input.json";
  const char *cal_path = argc > 2 ? argv[2] : "config/calibration.json";

  try
  {
    // read the config and input files
    //
    const Input in = loadInput(input_path);
    const Calibration cal = loadCalibration(cal_path);

    // solve the inverse kinematics
    const Joints q = inverse(in.tool_tip, in.frame, cal, in.tool_length);

    // check using the forward kinematics
    const Vec3 desired = userToMachine(in.tool_tip.position, in.frame);

    const Vec3 actual = forward(q, cal, in.tool_length).position;

    const double error = std::hypot(actual.x - desired.x, actual.y - desired.y, actual.z - desired.z);

    double tolerance_mm = 1e-6;
    if (!std::isfinite(error) || error > tolerance_mm)
    {
      std::cerr << "Error: kinematics verification failed\n";

      return 1;
    }

    std::printf("X = %12.6f mm\nY = %12.6f mm\nZ = %12.6f mm\n",
                q.x, q.y, q.z);
    std::printf("A = %12.6f deg\nC = %12.6f deg\n",
                q.a_deg, q.c_deg);

    std::printf("Position error = %.6e mm\n", error);
  }

  
  catch (const std::exception &e)
  {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}