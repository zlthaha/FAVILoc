#pragma once

#include <Eigen/Core>

#include <cmath>

namespace loose_vpr_common
{

constexpr double kPi = 3.14159265358979323846;

inline double degreesToRadians(double degrees)
{
    return degrees * kPi / 180.0;
}

inline double radiansToDegrees(double radians)
{
    return radians * 180.0 / kPi;
}

inline double normalizeAngleRadians(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

// Preserve both endpoints so callers retain the existing [-180, 180] contract.
inline double normalizeAngleDegrees(double angle)
{
    while (angle > 180.0) angle -= 360.0;
    while (angle < -180.0) angle += 360.0;
    return angle;
}

inline Eigen::Matrix2d rotationMatrix2d(double yaw)
{
    Eigen::Matrix2d rotation;
    rotation << std::cos(yaw), -std::sin(yaw),
                std::sin(yaw),  std::cos(yaw);
    return rotation;
}

}  // namespace loose_vpr_common
