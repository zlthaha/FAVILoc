#pragma once

#include "loose_vpr_fusion/fusion_types.h"

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <ceres/ceres.h>

#include <cmath>

namespace loose_vpr_fusion
{
namespace detail
{

struct RelativePoseAndScale2dError
{
    RelativePoseAndScale2dError(const Eigen::Vector2d& translation_i,
                                double yaw_i_j, double translation_sigma,
                                double yaw_sigma,
                                double log_scale_random_walk_sigma)
        : translation_i_(translation_i), yaw_i_j_(yaw_i_j),
          inverse_translation_sigma_(1.0 / translation_sigma),
          inverse_yaw_sigma_(1.0 / yaw_sigma),
          inverse_log_scale_random_walk_sigma_(
              1.0 / log_scale_random_walk_sigma)
    {
    }

    template <typename T>
    bool operator()(const T* const pose_i, const T* const pose_j,
                    T* residuals) const
    {
        const T delta_x = pose_j[0] - pose_i[0];
        const T delta_y = pose_j[1] - pose_i[1];
        const T cosine = ceres::cos(pose_i[2]);
        const T sine = ceres::sin(pose_i[2]);
        const T scale = ceres::exp(pose_i[3]);
        residuals[0] =
            (cosine * delta_x + sine * delta_y -
             scale * T(translation_i_.x())) * T(inverse_translation_sigma_);
        residuals[1] =
            (-sine * delta_x + cosine * delta_y -
             scale * T(translation_i_.y())) * T(inverse_translation_sigma_);
        const T yaw_error = pose_j[2] - pose_i[2] - T(yaw_i_j_);
        residuals[2] = T(2.0 * inverse_yaw_sigma_) *
            ceres::sin(yaw_error / T(2.0));
        residuals[3] = (pose_j[3] - pose_i[3]) *
            T(inverse_log_scale_random_walk_sigma_);
        return true;
    }

    static ceres::CostFunction* Create(
        const Eigen::Vector2d& translation_i, double yaw_i_j,
        double translation_sigma, double yaw_sigma,
        double log_scale_random_walk_sigma)
    {
        return new ceres::AutoDiffCostFunction<
            RelativePoseAndScale2dError, 4, 4, 4>(
                new RelativePoseAndScale2dError(
                    translation_i, yaw_i_j, translation_sigma, yaw_sigma,
                    log_scale_random_walk_sigma));
    }

    Eigen::Vector2d translation_i_;
    double yaw_i_j_;
    double inverse_translation_sigma_;
    double inverse_yaw_sigma_;
    double inverse_log_scale_random_walk_sigma_;
};

// Relative SE(2) factor with a metric translation frozen at edge creation.
// The fourth array slot may carry the external scale predictor for API
// compatibility, but it is not read by this factor.
struct RelativePose2dFixedEdgeError
{
    RelativePose2dFixedEdgeError(const Eigen::Vector2d& translation_i_m,
                                 double yaw_i_j, double translation_sigma,
                                 double yaw_sigma)
        : translation_i_m_(translation_i_m), yaw_i_j_(yaw_i_j),
          inverse_translation_sigma_(1.0 / translation_sigma),
          inverse_yaw_sigma_(1.0 / yaw_sigma)
    {
    }

    template <typename T>
    bool operator()(const T* const pose_i, const T* const pose_j,
                    T* residuals) const
    {
        const T delta_x = pose_j[0] - pose_i[0];
        const T delta_y = pose_j[1] - pose_i[1];
        const T cosine = ceres::cos(pose_i[2]);
        const T sine = ceres::sin(pose_i[2]);
        residuals[0] =
            (cosine * delta_x + sine * delta_y -
             T(translation_i_m_.x())) * T(inverse_translation_sigma_);
        residuals[1] =
            (-sine * delta_x + cosine * delta_y -
             T(translation_i_m_.y())) * T(inverse_translation_sigma_);
        const T yaw_error = pose_j[2] - pose_i[2] - T(yaw_i_j_);
        residuals[2] = T(2.0 * inverse_yaw_sigma_) *
            ceres::sin(yaw_error / T(2.0));
        return true;
    }

    static ceres::CostFunction* Create(
        const Eigen::Vector2d& translation_i_m, double yaw_i_j,
        double translation_sigma, double yaw_sigma)
    {
        return new ceres::AutoDiffCostFunction<
            RelativePose2dFixedEdgeError, 3, 4, 4>(
                new RelativePose2dFixedEdgeError(
                    translation_i_m, yaw_i_j, translation_sigma, yaw_sigma));
    }

    Eigen::Vector2d translation_i_m_;
    double yaw_i_j_;
    double inverse_translation_sigma_;
    double inverse_yaw_sigma_;
};

struct AbsoluteCameraPositionError
{
    AbsoluteCameraPositionError(
        const Eigen::Vector2d& camera_offset_body_heading,
        const Eigen::Vector2d& measurement,
        const Eigen::Matrix2d& square_root_information)
        : camera_offset_body_heading_(camera_offset_body_heading),
          measurement_(measurement),
          square_root_information_(square_root_information)
    {
    }

    template <typename T>
    bool operator()(const T* const pose, T* residuals) const
    {
        const T cosine = ceres::cos(pose[2]);
        const T sine = ceres::sin(pose[2]);
        const T error_x =
            pose[0] + cosine * T(camera_offset_body_heading_.x()) -
            sine * T(camera_offset_body_heading_.y()) - T(measurement_.x());
        const T error_y =
            pose[1] + sine * T(camera_offset_body_heading_.x()) +
            cosine * T(camera_offset_body_heading_.y()) - T(measurement_.y());
        residuals[0] = T(square_root_information_(0, 0)) * error_x +
            T(square_root_information_(0, 1)) * error_y;
        residuals[1] = T(square_root_information_(1, 0)) * error_x +
            T(square_root_information_(1, 1)) * error_y;
        return true;
    }

    static ceres::CostFunction* Create(
        const Eigen::Vector2d& camera_offset_body_heading,
        const Eigen::Vector2d& measurement,
        const Eigen::Matrix2d& covariance)
    {
        const Eigen::LLT<Eigen::Matrix2d> information_llt(covariance.inverse());
        return new ceres::AutoDiffCostFunction<
            AbsoluteCameraPositionError, 2, 4>(
                new AbsoluteCameraPositionError(
                    camera_offset_body_heading, measurement,
                    information_llt.matrixU()));
    }

    Eigen::Vector2d camera_offset_body_heading_;
    Eigen::Vector2d measurement_;
    Eigen::Matrix2d square_root_information_;
};

struct LogScalePriorError
{
    LogScalePriorError(double log_scale, double sigma)
        : log_scale_(log_scale), inverse_sigma_(1.0 / sigma)
    {
    }

    template <typename T>
    bool operator()(const T* const pose, T* residuals) const
    {
        residuals[0] = (pose[3] - T(log_scale_)) * T(inverse_sigma_);
        return true;
    }

    static ceres::CostFunction* Create(double log_scale, double sigma)
    {
        return new ceres::AutoDiffCostFunction<LogScalePriorError, 1, 4>(
            new LogScalePriorError(log_scale, sigma));
    }

    double log_scale_;
    double inverse_sigma_;
};

struct MarginalizationPriorError
{
    MarginalizationPriorError(
        const Eigen::Vector4d& linearization_point,
        const Eigen::Matrix4d& square_root_information,
        const Eigen::Vector4d& residual_offset)
        : linearization_point_(linearization_point),
          square_root_information_(square_root_information),
          residual_offset_(residual_offset)
    {
    }

    template <typename T>
    bool operator()(const T* const pose, T* residuals) const
    {
        Eigen::Matrix<T, 4, 1> delta;
        delta(0) = pose[0] - T(linearization_point_(0));
        delta(1) = pose[1] - T(linearization_point_(1));
        // This sine form is smooth across the +/-pi representation boundary
        // and has unit derivative at the linearization point.
        delta(2) = T(2.0) *
            ceres::sin((pose[2] - T(linearization_point_(2))) / T(2.0));
        delta(3) = pose[3] - T(linearization_point_(3));
        for (int row = 0; row < 4; ++row)
        {
            residuals[row] = T(residual_offset_(row));
            for (int column = 0; column < 4; ++column)
                residuals[row] +=
                    T(square_root_information_(row, column)) * delta(column);
        }
        return true;
    }

    static ceres::CostFunction* Create(const MarginalizationPrior& prior)
    {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eigensolver(
            0.5 * (prior.information + prior.information.transpose()));
        if (eigensolver.info() != Eigen::Success) return nullptr;

        Eigen::Vector4d eigenvalues = eigensolver.eigenvalues();
        const Eigen::Matrix4d eigenvectors = eigensolver.eigenvectors();
        Eigen::Vector4d square_roots = Eigen::Vector4d::Zero();
        Eigen::Vector4d residual_offset = Eigen::Vector4d::Zero();
        const Eigen::Vector4d projected_gradient =
            eigenvectors.transpose() * prior.gradient;
        for (int index = 0; index < 4; ++index)
        {
            if (eigenvalues(index) <= 1e-12) continue;
            square_roots(index) = std::sqrt(eigenvalues(index));
            residual_offset(index) =
                projected_gradient(index) / square_roots(index);
        }
        const Eigen::Matrix4d square_root_information =
            square_roots.asDiagonal() * eigenvectors.transpose();
        return new ceres::AutoDiffCostFunction<
            MarginalizationPriorError, 4, 4>(
                new MarginalizationPriorError(
                    prior.linearization_point, square_root_information,
                    residual_offset));
    }

    Eigen::Vector4d linearization_point_;
    Eigen::Matrix4d square_root_information_;
    Eigen::Vector4d residual_offset_;
};

}  // namespace detail
}  // namespace loose_vpr_fusion
