#pragma once

const double MaxToolLength = 300.0;

struct Vec3
{
    double x{}, y{}, z{};
};

struct Calibration //  pivot offset
{
    double off_x_c{}, off_y_c{}, off_z_c{};
    double off_x_a{}, off_y_a{}, off_z_a{};
    double off_x_mount{}, off_y_mount{}, off_z_mount{};
};

struct UserFrame // user frame wrt machine frame
{
    Vec3 offset;
    Vec3 rotation_deg;
};

struct ToolPose // given TCP target
{
    Vec3 position;
    double a_deg{}, c_deg{};
};

struct Joints // needed joints output values
{
    double x{}, y{}, z{};
    double a_deg{}, c_deg{};
};

// solve the Inverse kinematics to get the joints values
Joints inverse(const ToolPose &target, const UserFrame &frame, const Calibration &cal, double tool_length);

// unit direction from mounting point to TCP
Vec3 toolAxis(double a_deg, double c_deg);

Vec3 userToMachine(const Vec3 &point, const UserFrame &frame);
Vec3 rotateUserToMachine(const Vec3 &v, const Vec3 &rotation_deg);

// forward kinematics, return the tcp in machine frame
ToolPose forward(const Joints &joints, const Calibration &cal, double tool_length);
