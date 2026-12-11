#pragma once

#include <ceres/ceres.h>
#include <Eigen/Dense>
#include "../parameters.h"

// Zero-mean prior on the initial accelerometer and gyroscope biases.  This is
// intentionally the same residual used by VINS-Fusion.  It is added only to
// the first optimization and then retained through marginalization.
class BiasFactor : public ceres::SizedCostFunction<6, 9>
{
public:
    BiasFactor()
    {
        sqrt_info = Eigen::Matrix<double, 6, 6>::Identity();
        sqrt_info.block<3, 3>(0, 0) *= 1.0 / INITIAL_BAS_VAR;
        sqrt_info.block<3, 3>(3, 3) *= 1.0 / INITIAL_BGS_VAR;
    }

    bool Evaluate(double const *const *parameters, double *residuals,
                  double **jacobians) const override
    {
        Eigen::Map<Eigen::Matrix<double, 6, 1>> r(residuals);
        r.head<3>() = Eigen::Map<const Eigen::Vector3d>(parameters[0] + 3);
        r.tail<3>() = Eigen::Map<const Eigen::Vector3d>(parameters[0] + 6);
        r = sqrt_info * r;

        if (jacobians && jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 6, 9, Eigen::RowMajor>> J(jacobians[0]);
            J.setZero();
            J.block<3, 3>(0, 3).setIdentity();
            J.block<3, 3>(3, 6).setIdentity();
            J = sqrt_info * J;
        }
        return true;
    }

private:
    Eigen::Matrix<double, 6, 6> sqrt_info;
};
