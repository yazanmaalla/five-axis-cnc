#include "config.hpp"

#include <fstream>
#include <stdexcept>

#include <nlohmann/json.hpp>


namespace ik {
namespace {

using json = nlohmann::json;

json readJson(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path);
  json j;
  file >> j;
  return j;
}

double number(const json& j, const char* key) { return j.at(key).get<double>(); }

Vec3 vec3(const json& j) { return {number(j, "x"), number(j, "y"), number(j, "z")}; }

}  // namespace

Calibration loadCalibration(const std::string& path) {
  const json j = readJson(path);
  return {number(j, "OFF_X_C"), number(j, "OFF_Y_C"), number(j, "OFF_Y_A"), number(j, "OFF_Z_A")};
}

Input loadInput(const std::string& path) {
  const json j = readJson(path);
  const json& frame = j.at("user_frame");
  const json& tip = j.at("tool_tip");

  Input in;
  in.tool_length = number(j, "tool_length");
  in.frame = {vec3(frame.at("offset")), vec3(frame.at("rotation_deg"))};
  in.tool_tip = {vec3(tip), number(tip, "a"), number(tip, "c")};
  return in;
}

}  

