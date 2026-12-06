#include "config.hpp"

#include <cmath>

#include <fstream>
#include <stdexcept>

#include <nlohmann/json.hpp>

// loading the config values from json files

namespace
{
    using json = nlohmann::json;
    json readJson(const std::string &path)
    {
        std::ifstream file(path);
        if (!file)
            throw std::runtime_error("cannot open " + path);
        json j;
        file >> j;
        return j;
    }

    double number(const json &j, const char *key)
    {
        // return j.at(key).get<double>();

        const json& value = j.at(key);

        if (!value.is_number())
            throw std::invalid_argument(
                std::string(key) + " must be a number");

        const double result = value.get<double>();

        if (!std::isfinite(result))
            throw std::invalid_argument(
                std::string(key) + " must be finite");

        return result;
    }

    Vec3 vec3(const json &j)
    {
        return {number(j, "x"), number(j, "y"), number(j, "z")};
    }

}

Calibration loadCalibration(const std::string &path)
{
    // load offset of pivots
    const json j = readJson(path);
    const json &pivot = j.at("pivot_offset");

    const Vec3 c = vec3(pivot.at("c"));
    const Vec3 a = vec3(pivot.at("a"));
    // if (c.z != 0.0 || a.x != 0.0)
    //     throw std::runtime_error("pivot_offset c.z and a.x must be 0");

    return {c.x, c.y, c.z, a.x, a.y, a.z};
}

Input loadInput(const std::string &path)
{
    const json j = readJson(path);
    // target tool pose
    const json &tool = j.at("tool_in_U");
    const json &frame = j.at("user_frame");
    const json &angles = tool.at("angular");

    Input in;

    in.tool_length = number(j, "tool_length");


    if (in.tool_length < 0.0 || in.tool_length > MaxToolLength)
    {
        throw std::invalid_argument(
            "tool_length must be between 0 and 300 mm");
    }


    // user frame wrt machine frame
    in.frame = {vec3(frame.at("linear")), vec3(frame.at("angular"))};

    // target tool pose (position and angles of a,c)
    in.tool_tip = {vec3(tool.at("linear")), number(angles, "a"), number(angles, "c")};
    return in;
}