#pragma once

#include "loose_vpr_common/planar_math.h"

#include <geometry_msgs/msg/quaternion.hpp>

#include <Eigen/Geometry>

#include <cmath>

namespace loose_vpr_common
{

// Suitable for inputs that will be normalized immediately after validation.
inline bool isFiniteNonzeroQuaternion(
    const Eigen::Quaterniond& quaternion, double minimum_norm = 0.5)
{
    return quaternion.coeffs().allFinite() &&
        quaternion.squaredNorm() > minimum_norm * minimum_norm;
}

// Suitable for message contracts that expect a near-unit quaternion already.
inline bool isNormalizedQuaternion(
    const Eigen::Quaterniond& quaternion,
    double squared_norm_tolerance = 0.5)
{
    const double squared_norm = quaternion.squaredNorm();
    return quaternion.coeffs().allFinite() &&
        std::abs(squared_norm - 1.0) < squared_norm_tolerance;
}

inline bool isNormalizedQuaternion(
    const geometry_msgs::msg::Quaternion& quaternion,
    double squared_norm_tolerance = 0.5)
{
    const double squared_norm =
        quaternion.x * quaternion.x + quaternion.y * quaternion.y +
        quaternion.z * quaternion.z + quaternion.w * quaternion.w;
    return std::isfinite(squared_norm) &&
        std::abs(squared_norm - 1.0) < squared_norm_tolerance;
}

// The input must represent a normalized rotation quaternion.
inline double quaternionYawRadians(const Eigen::Quaterniond& quaternion)
{
    const double sin_yaw = 2.0 *
        (quaternion.w() * quaternion.z() +
         quaternion.x() * quaternion.y());
    const double cos_yaw = 1.0 - 2.0 *
        (quaternion.y() * quaternion.y() +
         quaternion.z() * quaternion.z());
    return std::atan2(sin_yaw, cos_yaw);
}

inline double quaternionYawDegrees(const Eigen::Quaterniond& quaternion)
{
    return radiansToDegrees(quaternionYawRadians(quaternion));
}

}  // namespace loose_vpr_common
