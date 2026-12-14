#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace vins_diagnostics
{
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Matrix12 = Eigen::Matrix<double, 12, 12>;
using RelativeJacobian = Eigen::Matrix<double, 6, 12>;

// T_i^-1 T_j; positions are additive in world, rotations right-multiplicative.
inline RelativeJacobian relativeJacobian(const Eigen::Matrix3d &Ri,
                                        const Eigen::Matrix3d &Rj,
                                        const Eigen::Vector3d &displacement)
{
    const Eigen::Vector3d t = Ri.transpose() * displacement;
    Eigen::Matrix3d skew;
    skew << 0, -t.z(), t.y(), t.z(), 0, -t.x(), -t.y(), t.x(), 0;
    RelativeJacobian J = RelativeJacobian::Zero();
    J.block<3, 3>(0, 0) = -Ri.transpose();
    J.block<3, 3>(0, 3) = skew;
    J.block<3, 3>(0, 6) = Ri.transpose();
    J.block<3, 3>(3, 3) = -Rj.transpose() * Ri;
    J.block<3, 3>(3, 9).setIdentity();
    return J;
}
}
