#include "loose_vpr_fusion/fusion_bootstrap.h"

#include "loose_vpr_common/planar_math.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace loose_vpr_fusion
{
namespace
{

double meanMahalanobisSquared(
    const std::deque<Observation>& observations,
    const Eigen::Vector4d& state,
    const std::vector<size_t>& indices)
{
    if (indices.empty()) return std::numeric_limits<double>::infinity();
    const Eigen::Matrix2d rotation =
        loose_vpr_common::rotationMatrix2d(state(2));
    const double scale = std::exp(state(3));
    double chi2_sum = 0.0;
    for (const size_t index : indices)
    {
        const Observation& observation = observations[index];
        const Eigen::Vector2d residual = observation.map_position_en -
            (scale * rotation * observation.camera_position_v +
             state.head<2>());
        const Eigen::LDLT<Eigen::Matrix2d> solver(
            observation.covariance_en);
        if (solver.info() != Eigen::Success || !solver.isPositive())
            return std::numeric_limits<double>::infinity();
        chi2_sum += residual.dot(solver.solve(residual));
    }
    return chi2_sum / static_cast<double>(indices.size());
}

}  // namespace

FusionBootstrapEstimator::FusionBootstrapEstimator(const FusionConfig& config)
    : bootstrap_config_(config.bootstrap)
{
}

size_t FusionBootstrapEstimator::uniqueTileCount(
    const std::deque<Observation>& observations,
    const std::vector<size_t>* indices) const
{
    std::set<std::string> tiles;
    if (indices)
    {
        for (const size_t index : *indices)
            tiles.insert(observations[index].tile_id);
    }
    else
    {
        for (const Observation& observation : observations)
            tiles.insert(observation.tile_id);
    }
    return tiles.size();
}

double FusionBootstrapEstimator::baseline(
    const std::deque<Observation>& observations,
    const std::vector<size_t>& indices) const
{
    double maximum_baseline_m = 0.0;
    for (size_t first = 0; first < indices.size(); ++first)
    {
        for (size_t second = first + 1; second < indices.size(); ++second)
        {
            maximum_baseline_m = std::max(
                maximum_baseline_m,
                (observations[indices[first]].camera_position_v -
                 observations[indices[second]].camera_position_v).norm());
        }
    }
    return maximum_baseline_m;
}

double FusionBootstrapEstimator::mapBaseline(
    const std::deque<Observation>& observations,
    const std::vector<size_t>& indices) const
{
    double maximum_baseline_m = 0.0;
    for (size_t first = 0; first < indices.size(); ++first)
    {
        for (size_t second = first + 1; second < indices.size(); ++second)
        {
            maximum_baseline_m = std::max(
                maximum_baseline_m,
                (observations[indices[first]].map_position_en -
                 observations[indices[second]].map_position_en).norm());
        }
    }
    return maximum_baseline_m;
}

double FusionBootstrapEstimator::hybridBaseline(
    const std::deque<Observation>& observations,
    const std::vector<size_t>& indices, double scale) const
{
    if (!std::isfinite(scale) || scale <= 0.0) return 0.0;
    const double map_baseline = mapBaseline(observations, indices);
    const double scaled_vio_baseline = scale * baseline(observations, indices);
    return std::min(map_baseline, scaled_vio_baseline);
}

std::vector<size_t> FusionBootstrapEstimator::inliers(
    const std::deque<Observation>& observations,
    const Eigen::Vector4d& state, double* rmse_m) const
{
    const Eigen::Matrix2d rotation = loose_vpr_common::rotationMatrix2d(state(2));
    const double scale = std::exp(state(3));
    std::vector<size_t> result;
    double squared_error_sum = 0.0;
    for (size_t index = 0; index < observations.size(); ++index)
    {
        const Observation& observation = observations[index];
        const Eigen::Vector2d residual = observation.map_position_en -
            (scale * rotation * observation.camera_position_v +
             state.head<2>());
        if (residual.norm() > bootstrap_config_.ransac_threshold_m) continue;
        result.push_back(index);
        squared_error_sum += residual.squaredNorm();
    }
    if (rmse_m)
    {
        *rmse_m = result.empty() ?
            std::numeric_limits<double>::quiet_NaN() :
            std::sqrt(squared_error_sum / static_cast<double>(result.size()));
    }
    return result;
}

bool FusionBootstrapEstimator::refine(
    const std::deque<Observation>& observations,
    const std::vector<size_t>& inlier_indices, bool allow_scale,
    Alignment* alignment, double* estimated_scale,
    double* log_scale_variance) const
{
    if (!alignment || !estimated_scale || !log_scale_variance ||
        inlier_indices.size() < 2)
    {
        return false;
    }
    *log_scale_variance = std::numeric_limits<double>::infinity();
    double weight_sum = 0.0;
    Eigen::Vector2d mean_v = Eigen::Vector2d::Zero();
    Eigen::Vector2d mean_m = Eigen::Vector2d::Zero();
    for (const size_t index : inlier_indices)
    {
        const Observation& observation = observations[index];
        const double weight =
            1.0 / std::max(1e-6, observation.covariance_en.trace());
        weight_sum += weight;
        mean_v += weight * observation.camera_position_v;
        mean_m += weight * observation.map_position_en;
    }
    if (weight_sum <= 0.0) return false;
    mean_v /= weight_sum;
    mean_m /= weight_sum;

    double cosine_term = 0.0;
    double sine_term = 0.0;
    for (const size_t index : inlier_indices)
    {
        const Observation& observation = observations[index];
        const double weight =
            1.0 / std::max(1e-6, observation.covariance_en.trace());
        const Eigen::Vector2d centered_v =
            observation.camera_position_v - mean_v;
        const Eigen::Vector2d centered_m =
            observation.map_position_en - mean_m;
        cosine_term += weight * centered_v.dot(centered_m);
        sine_term += weight *
            (centered_v.x() * centered_m.y() -
             centered_v.y() * centered_m.x());
    }
    if (std::hypot(cosine_term, sine_term) < 1e-9) return false;

    const double yaw = std::atan2(sine_term, cosine_term);
    double scale = 1.0;
    if (allow_scale)
    {
        double centered_v_energy = 0.0;
        for (const size_t index : inlier_indices)
        {
            const Observation& observation = observations[index];
            const double weight =
                1.0 / std::max(1e-6, observation.covariance_en.trace());
            centered_v_energy += weight *
                (observation.camera_position_v - mean_v).squaredNorm();
        }
        if (centered_v_energy < 1e-9) return false;
        scale = std::hypot(cosine_term, sine_term) / centered_v_energy;
        if (!std::isfinite(scale) ||
            scale < bootstrap_config_.scale_min ||
            scale > bootstrap_config_.scale_max)
        {
            return false;
        }
    }

    const Eigen::Vector2d translation =
        mean_m - scale * loose_vpr_common::rotationMatrix2d(yaw) * mean_v;
    alignment->state << translation.x(), translation.y(), yaw;
    *estimated_scale = scale;

    Eigen::Matrix4d similarity_information = Eigen::Matrix4d::Zero();
    for (const size_t index : inlier_indices)
    {
        const Observation& observation = observations[index];
        const Eigen::Vector2d rotated_position =
            scale * loose_vpr_common::rotationMatrix2d(yaw) * observation.camera_position_v;
        Eigen::Matrix<double, 2, 4> jacobian;
        jacobian << 1.0, 0.0, -rotated_position.y(), rotated_position.x(),
                    0.0, 1.0,  rotated_position.x(), rotated_position.y();
        const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(
            observation.covariance_en);
        if (covariance_solver.info() != Eigen::Success ||
            !covariance_solver.isPositive())
        {
            return false;
        }
        similarity_information += jacobian.transpose() *
            covariance_solver.solve(jacobian);
    }

    if (allow_scale)
    {
        const Eigen::LDLT<Eigen::Matrix4d> information_solver(
            similarity_information);
        if (information_solver.info() != Eigen::Success ||
            !information_solver.isPositive())
        {
            return false;
        }
        const Eigen::Matrix4d similarity_covariance =
            information_solver.solve(Eigen::Matrix4d::Identity());
        if (!similarity_covariance.allFinite() ||
            similarity_covariance(3, 3) <= 0.0)
        {
            return false;
        }
        alignment->covariance = similarity_covariance.topLeftCorner<3, 3>();
        *log_scale_variance = similarity_covariance(3, 3);
    }
    else
    {
        const Eigen::Matrix3d information =
            similarity_information.topLeftCorner<3, 3>();
        const Eigen::LDLT<Eigen::Matrix3d> information_solver(information);
        if (information_solver.info() != Eigen::Success ||
            !information_solver.isPositive())
        {
            return false;
        }
        alignment->covariance =
            information_solver.solve(Eigen::Matrix3d::Identity());
    }
    alignment->covariance(0, 0) +=
        std::pow(bootstrap_config_.translation_sigma_floor_m, 2.0);
    alignment->covariance(1, 1) +=
        std::pow(bootstrap_config_.translation_sigma_floor_m, 2.0);
    alignment->covariance(2, 2) += std::pow(
        loose_vpr_common::degreesToRadians(bootstrap_config_.yaw_sigma_floor_deg), 2.0);
    alignment->covariance = 0.5 *
        (alignment->covariance + alignment->covariance.transpose());
    return alignment->state.allFinite() &&
        alignment->covariance.allFinite();
}

BootstrapSolution FusionBootstrapEstimator::solve(
    const std::deque<Observation>& observations, bool allow_scale,
    size_t minimum_unique_tiles_override) const
{
    const size_t required_unique_tiles = minimum_unique_tiles_override > 0 ?
        minimum_unique_tiles_override :
        static_cast<size_t>(bootstrap_config_.min_unique_tiles);
    BootstrapSolution best;
    best.reason = BootstrapSolveReason::kInsufficientSamples;
    if (observations.size() <
        static_cast<size_t>(bootstrap_config_.min_samples))
    {
        return best;
    }

    size_t best_count = 0;
    double best_rmse_m = std::numeric_limits<double>::infinity();
    double best_mean_chi2 = std::numeric_limits<double>::infinity();
    Eigen::Vector4d best_state = Eigen::Vector4d::Zero();
    std::vector<size_t> best_inliers;
    bool pair_hypothesis_found = false;
    for (size_t first = 0; first < observations.size(); ++first)
    {
        for (size_t second = first + 1; second < observations.size(); ++second)
        {
            const Eigen::Vector2d delta_v =
                observations[second].camera_position_v -
                observations[first].camera_position_v;
            const Eigen::Vector2d delta_m =
                observations[second].map_position_en -
                observations[first].map_position_en;
            // Pair separation is evaluated in the metric map frame. Using
            // raw VIO separation here rejects valid pairs when startup VIO
            // scale is collapsed.
            if (delta_m.norm() < bootstrap_config_.min_pair_baseline_m ||
                delta_m.norm() < 1e-6)
            {
                continue;
            }
            pair_hypothesis_found = true;
            const double scale =
                allow_scale ? delta_m.norm() / delta_v.norm() : 1.0;
            if (!std::isfinite(scale) ||
                scale < bootstrap_config_.scale_min ||
                scale > bootstrap_config_.scale_max)
            {
                continue;
            }
            const double yaw = std::atan2(
                delta_v.x() * delta_m.y() - delta_v.y() * delta_m.x(),
                delta_v.dot(delta_m));
            const Eigen::Vector2d translation =
                observations[first].map_position_en -
                scale * loose_vpr_common::rotationMatrix2d(yaw) *
                    observations[first].camera_position_v;
            const Eigen::Vector4d state(
                translation.x(), translation.y(), yaw, std::log(scale));
            double rmse_m = std::numeric_limits<double>::quiet_NaN();
            const std::vector<size_t> hypothesis_inliers =
                inliers(observations, state, &rmse_m);
            const double mean_chi2 = meanMahalanobisSquared(
                observations, state, hypothesis_inliers);
            if (hypothesis_inliers.size() > best_count ||
                (hypothesis_inliers.size() == best_count &&
                 (mean_chi2 < best_mean_chi2 ||
                  (mean_chi2 == best_mean_chi2 && rmse_m < best_rmse_m))))
            {
                best_count = hypothesis_inliers.size();
                best_rmse_m = rmse_m;
                best_mean_chi2 = mean_chi2;
                best_state = state;
                best_inliers = hypothesis_inliers;
            }
        }
    }
    best.candidate_inlier_count = best_inliers.size();
    best.candidate_unique_tile_count = uniqueTileCount(
        observations, &best_inliers);
    best.candidate_baseline_m = hybridBaseline(
        observations, best_inliers, std::exp(best_state(3)));
    best.candidate_rmse_m = std::isfinite(best_rmse_m) ?
        best_rmse_m : std::numeric_limits<double>::quiet_NaN();
    if (!pair_hypothesis_found)
    {
        best.reason = BootstrapSolveReason::kNoPairBaseline;
        return best;
    }
    if (best_count < static_cast<size_t>(bootstrap_config_.min_samples))
    {
        best.reason = BootstrapSolveReason::kInsufficientRansacSupport;
        return best;
    }

    double provisional_rmse_m = std::numeric_limits<double>::quiet_NaN();
    std::vector<size_t> refined_inliers =
        inliers(observations, best_state, &provisional_rmse_m);
    Alignment refined;
    double refined_scale = 1.0;
    double refined_log_scale_variance =
        std::numeric_limits<double>::infinity();
    if (!refine(observations, refined_inliers, allow_scale, &refined,
                &refined_scale, &refined_log_scale_variance))
    {
        best.reason = BootstrapSolveReason::kRefinementFailed;
        return best;
    }

    Eigen::Vector4d refined_state(
        refined.state(0), refined.state(1), refined.state(2),
        std::log(refined_scale));
    refined_inliers = inliers(observations, refined_state, &best.rmse_m);
    best.candidate_inlier_count = refined_inliers.size();
    best.candidate_unique_tile_count = uniqueTileCount(
        observations, &refined_inliers);
    best.candidate_baseline_m = hybridBaseline(
        observations, refined_inliers, refined_scale);
    best.candidate_rmse_m = best.rmse_m;
    if (refined_inliers.size() <
            static_cast<size_t>(bootstrap_config_.min_samples) ||
        uniqueTileCount(observations, &refined_inliers) <
            required_unique_tiles)
    {
        best.reason = refined_inliers.size() <
                static_cast<size_t>(bootstrap_config_.min_samples) ?
            BootstrapSolveReason::kInsufficientRefinedInliers :
            BootstrapSolveReason::kInsufficientUniqueTiles;
        return best;
    }
    if (!refine(observations, refined_inliers, allow_scale, &refined,
                &refined_scale, &refined_log_scale_variance))
    {
        best.reason = BootstrapSolveReason::kRefinementFailed;
        return best;
    }

    refined_state << refined.state(0), refined.state(1), refined.state(2),
        std::log(refined_scale);
    refined_inliers = inliers(observations, refined_state, &best.rmse_m);
    best.candidate_inlier_count = refined_inliers.size();
    best.candidate_unique_tile_count = uniqueTileCount(
        observations, &refined_inliers);
    best.candidate_baseline_m = hybridBaseline(
        observations, refined_inliers, refined_scale);
    best.candidate_rmse_m = best.rmse_m;
    best.baseline_m = hybridBaseline(
        observations, refined_inliers, refined_scale);
    if (refined_inliers.size() <
            static_cast<size_t>(bootstrap_config_.min_samples))
    {
        best.reason = BootstrapSolveReason::kInsufficientRefinedInliers;
        return best;
    }
    if (uniqueTileCount(observations, &refined_inliers) <
        required_unique_tiles)
    {
        best.reason = BootstrapSolveReason::kInsufficientUniqueTiles;
        return best;
    }
    if (best.baseline_m < bootstrap_config_.min_baseline_m)
    {
        best.reason = BootstrapSolveReason::kBaselineTooShort;
        return best;
    }
    if (!std::isfinite(best.rmse_m) ||
        best.rmse_m > bootstrap_config_.max_rmse_m)
    {
        best.reason = BootstrapSolveReason::kRmseTooLarge;
        return best;
    }

    best.valid = true;
    best.reason = BootstrapSolveReason::kValid;
    best.alignment = refined;
    best.scale = refined_scale;
    best.log_scale_variance = refined_log_scale_variance;
    best.raw_scale = refined_scale;
    best.raw_log_scale_variance = refined_log_scale_variance;
    best.inliers = refined_inliers;
    return best;
}

bool FusionBootstrapEstimator::applyLogScalePrior(
    const std::deque<Observation>& observations,
    double prior_log_scale, double prior_log_scale_variance,
    BootstrapSolution* solution) const
{
    if (!solution || !solution->valid || solution->inliers.empty() ||
        !std::isfinite(prior_log_scale) ||
        !std::isfinite(prior_log_scale_variance) ||
        prior_log_scale_variance <= 0.0 ||
        !std::isfinite(solution->scale) || solution->scale <= 0.0 ||
        !std::isfinite(solution->log_scale_variance) ||
        solution->log_scale_variance <= 0.0)
    {
        return false;
    }

    const double raw_scale = solution->scale;
    const double raw_log_scale = std::log(raw_scale);
    const double raw_variance = solution->log_scale_variance;
    const double prior_information = 1.0 / prior_log_scale_variance;
    const double raw_information = 1.0 / raw_variance;
    const double posterior_variance =
        1.0 / (prior_information + raw_information);
    const double posterior_log_scale = posterior_variance *
        (prior_information * prior_log_scale +
         raw_information * raw_log_scale);
    const double posterior_scale = std::exp(posterior_log_scale);
    if (!std::isfinite(posterior_scale) ||
        posterior_scale < bootstrap_config_.scale_min ||
        posterior_scale > bootstrap_config_.scale_max)
    {
        return false;
    }

    double weight_sum = 0.0;
    Eigen::Vector2d mean_v = Eigen::Vector2d::Zero();
    Eigen::Vector2d mean_m = Eigen::Vector2d::Zero();
    for (const size_t index : solution->inliers)
    {
        if (index >= observations.size()) return false;
        const Observation& observation = observations[index];
        const double weight =
            1.0 / std::max(1e-6, observation.covariance_en.trace());
        weight_sum += weight;
        mean_v += weight * observation.camera_position_v;
        mean_m += weight * observation.map_position_en;
    }
    if (weight_sum <= 0.0) return false;
    mean_v /= weight_sum;
    mean_m /= weight_sum;

    const double yaw = solution->alignment.state(2);
    const Eigen::Vector2d translation =
        mean_m - posterior_scale *
            loose_vpr_common::rotationMatrix2d(yaw) * mean_v;
    const Eigen::Vector4d posterior_state(
        translation.x(), translation.y(), yaw, posterior_log_scale);
    double posterior_rmse_m = std::numeric_limits<double>::quiet_NaN();
    const std::vector<size_t> posterior_inliers =
        inliers(observations, posterior_state, &posterior_rmse_m);
    if (posterior_inliers.size() <
            static_cast<size_t>(bootstrap_config_.min_samples) ||
        uniqueTileCount(observations, &posterior_inliers) <
            static_cast<size_t>(bootstrap_config_.min_unique_tiles) ||
        baseline(observations, posterior_inliers) <
            bootstrap_config_.min_baseline_m ||
        !std::isfinite(posterior_rmse_m) ||
        posterior_rmse_m > bootstrap_config_.max_rmse_m)
    {
        return false;
    }

    Eigen::Matrix4d posterior_information = Eigen::Matrix4d::Zero();
    for (const size_t index : posterior_inliers)
    {
        const Observation& observation = observations[index];
        const Eigen::Vector2d rotated_position =
            posterior_scale * loose_vpr_common::rotationMatrix2d(yaw) *
            observation.camera_position_v;
        Eigen::Matrix<double, 2, 4> jacobian;
        jacobian << 1.0, 0.0, -rotated_position.y(), rotated_position.x(),
                    0.0, 1.0,  rotated_position.x(), rotated_position.y();
        const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(
            observation.covariance_en);
        if (covariance_solver.info() != Eigen::Success ||
            !covariance_solver.isPositive())
        {
            return false;
        }
        posterior_information += jacobian.transpose() *
            covariance_solver.solve(jacobian);
    }
    posterior_information(3, 3) += prior_information;
    const Eigen::LDLT<Eigen::Matrix4d> posterior_solver(
        posterior_information);
    if (posterior_solver.info() != Eigen::Success ||
        !posterior_solver.isPositive())
    {
        return false;
    }
    const Eigen::Matrix4d posterior_covariance =
        posterior_solver.solve(Eigen::Matrix4d::Identity());
    if (!posterior_covariance.allFinite() ||
        posterior_covariance(3, 3) <= 0.0)
    {
        return false;
    }

    solution->raw_scale = raw_scale;
    solution->raw_log_scale_variance = raw_variance;
    solution->prior_scale = std::exp(prior_log_scale);
    solution->prior_log_scale_variance = prior_log_scale_variance;
    solution->scale = posterior_scale;
    solution->log_scale_variance = posterior_covariance(3, 3);
    solution->alignment.state << translation.x(), translation.y(), yaw;
    solution->alignment.covariance =
        posterior_covariance.topLeftCorner<3, 3>();
    solution->alignment.covariance(0, 0) +=
        std::pow(bootstrap_config_.translation_sigma_floor_m, 2.0);
    solution->alignment.covariance(1, 1) +=
        std::pow(bootstrap_config_.translation_sigma_floor_m, 2.0);
    solution->alignment.covariance(2, 2) += std::pow(
        loose_vpr_common::degreesToRadians(
            bootstrap_config_.yaw_sigma_floor_deg), 2.0);
    solution->alignment.covariance = 0.5 *
        (solution->alignment.covariance +
         solution->alignment.covariance.transpose());
    solution->inliers = posterior_inliers;
    solution->baseline_m = baseline(observations, posterior_inliers);
    solution->rmse_m = posterior_rmse_m;
    return solution->alignment.state.allFinite() &&
        solution->alignment.covariance.allFinite();
}

bool FusionBootstrapEstimator::independentScaleEstimatesConsistent(
    const BootstrapSolution& first,
    const BootstrapSolution& second) const
{
    if (!first.valid || !second.valid ||
        !std::isfinite(first.raw_scale) || first.raw_scale <= 0.0 ||
        !std::isfinite(second.raw_scale) || second.raw_scale <= 0.0 ||
        !std::isfinite(first.raw_log_scale_variance) ||
        first.raw_log_scale_variance <= 0.0 ||
        !std::isfinite(second.raw_log_scale_variance) ||
        second.raw_log_scale_variance <= 0.0 ||
        !std::isfinite(first.baseline_m) || first.baseline_m <= 0.0 ||
        !std::isfinite(second.baseline_m) || second.baseline_m <= 0.0)
    {
        return false;
    }

    const double log_scale_difference = std::abs(
        std::log(first.raw_scale / second.raw_scale));
    const double joint_sigma = std::sqrt(
        first.raw_log_scale_variance + second.raw_log_scale_variance);
    const double common_baseline_m =
        std::min(first.baseline_m, second.baseline_m);
    return std::isfinite(log_scale_difference) &&
        std::isfinite(joint_sigma) && joint_sigma > 0.0 &&
        log_scale_difference <= 2.0 * joint_sigma &&
        scaleDifferenceFitsGeometryBudget(
            first.raw_scale, second.raw_scale, common_baseline_m);
}

bool FusionBootstrapEstimator::scaleDifferenceFitsGeometryBudget(
    double first_scale, double second_scale,
    double baseline_m) const
{
    if (!std::isfinite(first_scale) || first_scale <= 0.0 ||
        !std::isfinite(second_scale) || second_scale <= 0.0 ||
        !std::isfinite(baseline_m) || baseline_m <= 0.0)
    {
        return false;
    }

    // Statistical scale uncertainty can remain broad even after a 120 m
    // estimate. Also require the disagreement to stay inside half of the
    // geometric RANSAC budget over the baseline shared by both estimates.
    const double disagreement_m =
        std::abs(std::log(first_scale / second_scale)) * baseline_m;
    return std::isfinite(disagreement_m) &&
        disagreement_m <= 0.5 * bootstrap_config_.ransac_threshold_m;
}

bool FusionBootstrapEstimator::independentScaleEvidenceSupportsRollback(
    const BootstrapSolution& evidence,
    double previous_scale, double committed_scale) const
{
    if (!evidence.valid ||
        evidence.inliers.size() <
            static_cast<size_t>(bootstrap_config_.min_samples) ||
        !std::isfinite(evidence.raw_scale) || evidence.raw_scale <= 0.0 ||
        !std::isfinite(evidence.baseline_m) ||
        evidence.baseline_m < bootstrap_config_.min_baseline_m ||
        !std::isfinite(evidence.rmse_m) ||
        evidence.rmse_m > bootstrap_config_.max_rmse_m ||
        !std::isfinite(previous_scale) || previous_scale <= 0.0 ||
        !std::isfinite(committed_scale) || committed_scale <= 0.0)
    {
        return false;
    }

    // Express scale disagreement as the position drift it would accumulate
    // over this evidence baseline. Roll back only when the old scale remains
    // inside half of the geometric inlier budget and the committed scale does
    // not; this is deliberately stricter than merely choosing the closer one.
    const double previous_drift_m =
        std::abs(evidence.raw_scale / previous_scale - 1.0) *
        evidence.baseline_m;
    const double committed_drift_m =
        std::abs(evidence.raw_scale / committed_scale - 1.0) *
        evidence.baseline_m;
    const double material_drift_m =
        0.5 * bootstrap_config_.ransac_threshold_m;
    return std::isfinite(previous_drift_m) &&
        std::isfinite(committed_drift_m) &&
        previous_drift_m < material_drift_m &&
        committed_drift_m >= material_drift_m &&
        previous_drift_m < committed_drift_m;
}

std::deque<Observation>
FusionBootstrapEstimator::recentObservableInlierSubset(
    const std::deque<Observation>& observations,
    const std::vector<size_t>& inlier_indices,
    double required_baseline_m,
    size_t minimum_unique_tiles_override) const
{
    std::deque<Observation> result;
    if (inlier_indices.empty()) return result;

    size_t newest_valid_start = inlier_indices.size();
    for (size_t start = 0; start < inlier_indices.size(); ++start)
    {
        std::vector<size_t> suffix;
        suffix.reserve(inlier_indices.size() - start);
        for (size_t index = start; index < inlier_indices.size(); ++index)
        {
            if (inlier_indices[index] >= observations.size()) return {};
            suffix.push_back(inlier_indices[index]);
        }
        if (suffix.size() < static_cast<size_t>(bootstrap_config_.min_samples) ||
            uniqueTileCount(observations, &suffix) <
                (minimum_unique_tiles_override > 0 ?
                    minimum_unique_tiles_override :
                    static_cast<size_t>(bootstrap_config_.min_unique_tiles)) ||
            baseline(observations, suffix) < required_baseline_m)
        {
            break;
        }
        newest_valid_start = start;
    }
    if (newest_valid_start == inlier_indices.size()) return result;

    for (size_t index = newest_valid_start; index < inlier_indices.size(); ++index)
        result.push_back(observations[inlier_indices[index]]);
    return result;
}

BootstrapSolution FusionBootstrapEstimator::solveRecentObservableProposal(
    std::deque<Observation>* observations,
    size_t minimum_unique_tiles_override) const
{
    if (!observations || observations->empty()) return {};
    const BootstrapSolution coarse = solve(
        *observations, true, minimum_unique_tiles_override);
    if (!coarse.valid ||
        std::find(coarse.inliers.begin(), coarse.inliers.end(),
                  observations->size() - 1) == coarse.inliers.end())
        return {};

    std::deque<Observation> recent = recentObservableInlierSubset(
        *observations, coarse.inliers, bootstrap_config_.min_baseline_m,
        minimum_unique_tiles_override);
    if (recent.empty()) return {};
    BootstrapSolution solution = solve(
        recent, true, minimum_unique_tiles_override);
    if (!solution.valid ||
        std::find(solution.inliers.begin(), solution.inliers.end(),
                  recent.size() - 1) == solution.inliers.end())
        return {};
    observations->swap(recent);
    return solution;
}

double FusionBootstrapEstimator::pathLength(
    const std::deque<Observation>& observations) const
{
    double path_length_m = 0.0;
    for (size_t index = 1; index < observations.size(); ++index)
    {
        path_length_m +=
            (observations[index].camera_position_v -
             observations[index - 1].camera_position_v).norm();
    }
    return path_length_m;
}

std::deque<Observation>
FusionBootstrapEstimator::recentPathLimitedSubset(
    const std::deque<Observation>& observations,
    double maximum_path_length_m) const
{
    std::deque<Observation> result;
    if (observations.empty() || !std::isfinite(maximum_path_length_m) ||
        maximum_path_length_m < 0.0)
    {
        return result;
    }

    result.push_front(observations.back());
    double path_length_m = 0.0;
    for (size_t offset = 1; offset < observations.size(); ++offset)
    {
        const size_t newer = observations.size() - offset;
        const size_t older = newer - 1;
        const double segment_length_m =
            (observations[newer].camera_position_v -
             observations[older].camera_position_v).norm();
        if (!std::isfinite(segment_length_m) ||
            path_length_m + segment_length_m > maximum_path_length_m)
        {
            break;
        }
        path_length_m += segment_length_m;
        result.push_front(observations[older]);
    }
    return result;
}

}  // namespace loose_vpr_fusion
