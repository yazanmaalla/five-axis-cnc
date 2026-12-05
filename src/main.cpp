#include <cstdio>
#include <exception>
#include <iostream>

#include "config.hpp"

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
    const Input in = loadInput(input_path);
    const Calibration cal = loadCalibration(cal_path);

    // solve the inverse kinematics
    const Joints q = inverse(in.tool_tip, in.frame, cal, in.tool_length);

    std::printf("X = %12.6f mm\nY = %12.6f mm\nZ = %12.6f mm\n", q.x, q.y, q.z);
    std::printf("A = %12.6f deg\nC = %12.6f deg\n", q.a_deg, q.c_deg);
  }
  catch (const std::exception &e)
  {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
  return 0;
}