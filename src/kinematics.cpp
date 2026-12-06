#include "kinematics.hpp"

#include <cmath>
#include <stdexcept>

namespace
{

    const double Pi = 3.14159265358979323846;
    // const double Eps = 1e-9;

    double rad(double deg) { return deg * Pi / 180.0; }
    double deg(double r) { return r * 180.0 / Pi; }

    Vec3 operator+(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
    Vec3 operator-(const Vec3 &a, const Vec3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
    Vec3 operator*(double s, const Vec3 &v) { return {s * v.x, s * v.y, s * v.z}; }

    Vec3 rotX(const Vec3 &v, double a)
    {
        double c = std::cos(a), s = std::sin(a);
        return {v.x, c * v.y - s * v.z, s * v.y + c * v.z};
    }
    Vec3 rotY(const Vec3 &v, double a)
    {
        double c = std::cos(a), s = std::sin(a);

        return {c * v.x + s * v.z, v.y, -s * v.x + c * v.z};
    }
    Vec3 rotZ(const Vec3 &v, double a)
    {
        double c = std::cos(a), s = std::sin(a);
        return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
    }

    // Equivalent of angle (degrees) that is closest to ref.
    double nearest(double angle, double ref)
    {
        return ref + std::remainder(angle - ref, 360.0);
    }

    // Vector from the machine XYZ reference point to the tool tip.
    Vec3 referenceToTip(double a_deg, double c_deg, const Calibration &cal, double length)
    {
        const Vec3 c_center{cal.off_x_c, cal.off_y_c, 0.0};
        const Vec3 a_center{0.0, cal.off_y_a, cal.off_z_a};

        // const Vec3 a_center = rotZ(a_center, rad(c_deg));

        return c_center + rotZ(a_center, rad(c_deg)) + length * toolAxis(a_deg, c_deg);
    }

    // void checkToolLength(double length)
    // {
    //     if (!(length >= 0.0 && length <= MaxToolLength))
    //     {
    //         throw std::invalid_argument("tool_length must be between 0 and 300 mm");
    //     }
    // }

}

Vec3 toolAxis(double a_deg, double c_deg)
{
    // tool direction rotated by a and c
    return rotZ(rotX({0.0, 0.0, -1.0}, rad(a_deg)), rad(c_deg));
}

Vec3 rotateUserToMachine(const Vec3 &v, const Vec3 &r)
{
    // rotate from user frame to machine frame, x then y then z
    return rotZ(rotY(rotX(v, rad(r.x)), rad(r.y)), rad(r.z));
}

Vec3 userToMachine(const Vec3& point, const UserFrame& frame)
{
   return frame.offset +rotateUserToMachine(point, frame.rotation_deg);
}




Joints inverse(const ToolPose &target, const UserFrame &frame, const Calibration &cal, double tool_length)
{
    // check the length of the tool
    // checkToolLength(tool_length);

    // 1. Target position and tool direction in machine frame
    const Vec3 tip = frame.offset + rotateUserToMachine(target.position, frame.rotation_deg);

    const double a = target.a_deg;
    const double c = target.c_deg;

    //     // const Vec3 d = rotateUserToMachine(toolAxis(target.a_deg, target.c_deg), frame.rotation_deg);

    // // Solve d = (sinC sinA, -cosC sinA, cosA) for A and C.
    // const double sin_a = std::hypot(d.x, d.y);
    // double a = deg(std::atan2(sin_a, d.z));
    // double c = target.c_deg; // singularity (tool parallel to C): C is free, keep it

    // if (sin_a > 1e-9)
    // {
    //     c = deg(std::atan2(d.x, -d.y));
    //     // Two solutions: (A, C) and (-A, C + 180). Take the one closest to the request.
    //     const double c1 = nearest(c, target.c_deg);
    //     const double c2 = nearest(c + 180.0, target.c_deg);
    //     const double cost1 = std::abs(c1 - target.c_deg) + std::abs(nearest(a, target.a_deg) - target.a_deg);
    //     const double cost2 = std::abs(c2 - target.c_deg) + std::abs(nearest(-a, target.a_deg) - target.a_deg);
    //     if (cost2 < cost1)
    //     {
    //         a = -a;
    //         c = c2;
    //     }
    //     else
    //     {
    //         c = c1;
    //     }
    // }

    //  Linear axes: remove the head geometry from the tip position.
    const Vec3 xyz = tip - referenceToTip(a, c, cal, tool_length);
    return {xyz.x, xyz.y, xyz.z, a, c};
}

ToolPose forward(const Joints &j, const Calibration &cal, double tool_length)
{
    // checkToolLength(tool_length);
    const Vec3 tip = Vec3{j.x, j.y, j.z} + referenceToTip(j.a_deg, j.c_deg, cal, tool_length);
    return {tip, j.a_deg, j.c_deg};
}