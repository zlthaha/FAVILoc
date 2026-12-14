#include "loose_vpr_fusion/fusion_recovery.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace loose_vpr_fusion
{
namespace
{

double meanMahalanobisSquared(
    const std::deque<LocalRecoveryObservation>& observations,
    const Alignment& correction,
    const std::vector<size_t>& indices)
{
    if (indices.empty()) return std::numeric_limits<double>::infinity();
    const Eigen::Matrix2d rotation =
        loose_vpr_common::rotationMatrix2d(correction.state(2));
    double chi2_sum = 0.0;
    for (const size_t index : indices)
    {
        const LocalRecoveryObservation& sample = observations[index];
        const Eigen::Vector2d residual =
            sample.observation.map_position_en -
            (rotation * sample.predicted_camera_position_en +
             correction.state.head<2>());
        const Eigen::LDLT<Eigen::Matrix2d> solver(
            sample.observation.covariance_en);
        if (solver.info() != Eigen::Success || !solver.isPositive())
            return std::numeric_limits<double>::infinity();
        chi2_sum += residual.dot(solver.solve(residual));
    }
    return chi2_sum / static_cast<double>(indices.size());
}

double meanMahalanobisSquared(
    const std::deque<LocalRecoveryObservation>& observations,
    const Eigen::Vector2d& translation,
    const std::vector<size_t>& indices)
{
    if (indices.empty()) return std::numeric_limits<double>::infinity();
    double chi2_sum = 0.0;
    for (const size_t index : indices)
    {
        const LocalRecoveryObservation& sample = observations[index];
        const Eigen::Vector2d residual =
            sample.observation.map_position_en -
            sample.predicted_camera_position_en - translation;
        const Eigen::LDLT<Eigen::Matrix2d> solver(
            sample.observation.covariance_en);
        if (solver.info() != Eigen::Success || !solver.isPositive())
            return std::numeric_limits<double>::infinity();
        chi2_sum += residual.dot(solver.solve(residual));
    }
    return chi2_sum / static_cast<double>(indices.size());
}

}  // namespace

FusionRecoveryEstimator::FusionRecoveryEstimator(const FusionConfig& config)
    : bootstrap_config_(config.bootstrap),
      measurement_config_(config.measurement),
      recovery_config_(config.recovery),
      pose_graph_config_(config.pose_graph)
{
}

bool FusionRecoveryEstimator::observationIsSeparated(
    const std::deque<Observation>& observations,
    const Observation& observation) const
{
    for (const Observation& existing : observations)
    {
        if ((existing.camera_position_v - observation.camera_position_v).norm() <
            recovery_config_.min_sample_separation_m)
        {
            return false;
        }
    }
    return true;
}

double FusionRecoveryEstimator::observationBaseline(
    const std::deque<Observation>& observations) const
{
    double baseline_m = 0.0;
    for (size_t first = 0; first < observations.size(); ++first)
    {
        for (size_t second = first + 1; second < observations.size(); ++second)
        {
            baseline_m = std::max(
                baseline_m,
                (observations[first].camera_position_v -
                 observations[second].camera_position_v).norm());
        }
    }
    return baseline_m;
}

bool FusionRecoveryEstimator::innovationRejectionEvidenceSufficient(
    const std::deque<LocalRecoveryObservation>& observations,
    LocalRecoverySolution* solution) const
{
    const LocalRecoverySolution candidate = solveLocal(observations);
    if (solution) *solution = candidate;
    return candidate.valid &&
        candidate.inliers.size() >=
            static_cast<size_t>(recovery_config_.min_samples) &&
        localBaseline(observations, candidate.inliers) >=
            recovery_config_.min_baseline_m;
}

bool FusionRecoveryEstimator::postRecoveryFailureEvidenceSufficient(
    const std::deque<LocalRecoveryObservation>& observations,
    LocalRecoverySolution* solution) const
{
    const LocalRecoverySolution candidate = solveLocal(observations);
    if (solution) *solution = candidate;
    // A recently committed fixed-scale recovery has already passed the
    // full recovery gates.  A new short-baseline consensus is therefore
    // sufficient to reject that model, but never to accept a new scale.
    return candidate.valid;
}

bool FusionRecoveryEstimator::shortValidationEvidenceSufficient(
    const std::deque<Observation>& observations) const
{
    return observations.size() >= localMinimumSamples() &&
        observationBaseline(observations) >= localMinimumBaseline();
}

bool FusionRecoveryEstimator::trackingScaleChangeIsMaterial(
    double current_scale, double proposal_scale,
    double proposal_baseline_m) const
{
    if (!std::isfinite(current_scale) || current_scale <= 0.0 ||
        !std::isfinite(proposal_scale) || proposal_scale <= 0.0 ||
        !std::isfinite(proposal_baseline_m) || proposal_baseline_m <= 0.0)
    {
        return false;
    }

    // A scale difference matters only when it already explains a geometric
    // drift comparable with the matcher noise budget over the proposal span.
    const double accumulated_scale_drift_m =
        std::abs(proposal_scale / current_scale - 1.0) *
        proposal_baseline_m;
    return accumulated_scale_drift_m >=
        0.5 * bootstrap_config_.ransac_threshold_m;
}

bool FusionRecoveryEstimator::trackingScaleChangeIsGloballyDiscriminable(
    double current_scale, double proposal_scale,
    double proposal_baseline_m,
    bool bounded_local_consensus_supported) const
{
    if (!std::isfinite(current_scale) || current_scale <= 0.0 ||
        !std::isfinite(proposal_scale) || proposal_scale <= 0.0 ||
        !std::isfinite(proposal_baseline_m) || proposal_baseline_m <= 0.0)
    {
        return false;
    }

    // Ordinarily wait for the full matcher inlier gate. An independently
    // validated long-baseline proposal that also agrees with a bounded local
    // multi-tile consensus may start the quarantined vote at the material
    // half-gate. Global voting and commit thresholds remain unchanged.
    const double hypothesis_separation_m =
        std::abs(proposal_scale / current_scale - 1.0) *
        proposal_baseline_m;
    const double required_separation_m =
        (bounded_local_consensus_supported ? 0.5 : 1.0) *
        bootstrap_config_.ransac_threshold_m;
    return hypothesis_separation_m >= required_separation_m;
}

ScaleConfirmationEvidence FusionRecoveryEstimator::scaleConfirmationEvidence(
    const Observation& observation,
    const Eigen::Vector2d& candidate_prediction,
    const Eigen::Vector2d& current_prediction,
    double covariance_inflation) const
{
    ScaleConfirmationEvidence evidence;
    if (!candidate_prediction.allFinite() || !current_prediction.allFinite() ||
        !observation.map_position_en.allFinite() ||
        !observation.covariance_en.allFinite() ||
        !std::isfinite(covariance_inflation) || covariance_inflation < 1.0)
    {
        return evidence;
    }

    Eigen::Matrix2d covariance =
        covariance_inflation * observation.covariance_en;
    covariance = 0.5 * (covariance + covariance.transpose());
    const Eigen::LDLT<Eigen::Matrix2d> solver(covariance);
    if (solver.info() != Eigen::Success || !solver.isPositive())
        return evidence;

    const Eigen::Vector2d candidate_residual =
        observation.map_position_en - candidate_prediction;
    const Eigen::Vector2d current_residual =
        observation.map_position_en - current_prediction;
    evidence.candidate_residual_m = candidate_residual.norm();
    evidence.current_residual_m = current_residual.norm();
    evidence.candidate_chi2 =
        candidate_residual.dot(solver.solve(candidate_residual));
    evidence.current_chi2 =
        current_residual.dot(solver.solve(current_residual));
    evidence.chi2_difference =
        evidence.current_chi2 - evidence.candidate_chi2;
    evidence.valid = std::isfinite(evidence.candidate_chi2) &&
        std::isfinite(evidence.current_chi2) &&
        std::isfinite(evidence.chi2_difference);
    if (evidence.valid)
    {
        evidence.vote = scaleConfirmationVote(
            evidence.candidate_chi2, evidence.current_chi2);
    }
    return evidence;
}

ScaleConfirmationVote FusionRecoveryEstimator::scaleConfirmationVote(
    double candidate_chi2, double current_chi2) const
{
    if (!std::isfinite(candidate_chi2) || !std::isfinite(current_chi2) ||
        candidate_chi2 < 0.0 || current_chi2 < 0.0)
    {
        return ScaleConfirmationVote::kNeither;
    }

    const bool candidate_consistent =
        candidate_chi2 <= measurement_config_.innovation_chi2_gate;
    const bool current_consistent =
        current_chi2 <= measurement_config_.innovation_chi2_gate;
    if (candidate_consistent && !current_consistent)
        return ScaleConfirmationVote::kCandidate;
    if (current_consistent && !candidate_consistent)
        return ScaleConfirmationVote::kCurrent;
    if (!candidate_consistent && !current_consistent)
        return ScaleConfirmationVote::kNeither;
    return ScaleConfirmationVote::kAmbiguous;
}

ScaleConfirmationVote
FusionRecoveryEstimator::accumulatedScaleConfirmationVote(
    double candidate_chi2_sum, double current_chi2_sum,
    bool spatial_support_sufficient) const
{
    if (!std::isfinite(candidate_chi2_sum) ||
        !std::isfinite(current_chi2_sum) || candidate_chi2_sum < 0.0 ||
        current_chi2_sum < 0.0)
    {
        return ScaleConfirmationVote::kNeither;
    }

    if (!spatial_support_sufficient)
        return ScaleConfirmationVote::kAmbiguous;

    const double chi2_difference =
        current_chi2_sum - candidate_chi2_sum;
    if (chi2_difference >= measurement_config_.innovation_chi2_gate)
    {
        return ScaleConfirmationVote::kCandidate;
    }
    if (chi2_difference <= -measurement_config_.innovation_chi2_gate)
    {
        return ScaleConfirmationVote::kCurrent;
    }
    return ScaleConfirmationVote::kAmbiguous;
}

void FusionRecoveryEstimator::appendObservation(
    std::deque<Observation>* observations,
    const Observation& observation) const
{
    if (!observations || !observationIsSeparated(*observations, observation))
        return;
    if (static_cast<int>(observations->size()) >= bootstrap_config_.max_samples)
        observations->pop_front();
    observations->push_back(observation);
}

size_t FusionRecoveryEstimator::localMinimumSamples() const
{
    return std::max<size_t>(
        3, static_cast<size_t>(recovery_config_.local_min_samples));
}

double FusionRecoveryEstimator::localMinimumBaseline() const
{
    // Local recovery may use a shorter window than a full global bootstrap,
    // but it must still span a meaningful fraction of the recovery baseline.
    return std::max(
        recovery_config_.min_pair_baseline_m,
        0.5 * recovery_config_.min_baseline_m);
}

double FusionRecoveryEstimator::localYawBaseline() const
{
    return std::max(
        4.0 * recovery_config_.min_pair_baseline_m,
        0.25 * recovery_config_.min_baseline_m);
}

bool FusionRecoveryEstimator::localObservationIsSeparated(
    const std::deque<LocalRecoveryObservation>& observations,
    const LocalRecoveryObservation& observation) const
{
    for (const LocalRecoveryObservation& existing : observations)
    {
        if ((existing.observation.camera_position_v -
             observation.observation.camera_position_v).norm() <
            recovery_config_.min_sample_separation_m)
        {
            return false;
        }
    }
    return true;
}

void FusionRecoveryEstimator::appendLocalObservation(
    std::deque<LocalRecoveryObservation>* observations,
    const LocalRecoveryObservation& observation) const
{
    // Keep a causal sequence and skip nearby observations that add no geometry.
    if (!observations ||
        (!observations->empty() &&
         observation.observation.stamp <=
             observations->back().observation.stamp) ||
        !localObservationIsSeparated(*observations, observation))
    {
        return;
    }
    // If the number of observations exceeds the maximum allowed, remove the oldest observation.
    if (static_cast<int>(observations->size()) >= bootstrap_config_.max_samples)
        observations->pop_front();
    observations->push_back(observation);
}

double FusionRecoveryEstimator::localBaseline(
    const std::deque<LocalRecoveryObservation>& observations,
    const std::vector<size_t>& indices) const
{
    double baseline_m = 0.0;
    for (size_t first = 0; first < indices.size(); ++first)
    {
        if (indices[first] >= observations.size()) continue;
        for (size_t second = first + 1; second < indices.size(); ++second)
        {
            if (indices[second] >= observations.size()) continue;
            baseline_m = std::max(
                baseline_m,
                (observations[indices[first]].predicted_camera_position_en -
                 observations[indices[second]].predicted_camera_position_en)
                    .norm());
        }
    }
    return baseline_m;
}

std::vector<size_t> FusionRecoveryEstimator::localInliers(
    const std::deque<LocalRecoveryObservation>& observations,
    const Alignment& correction, double* rmse_m) const
{
    std::vector<size_t> inliers;
    double squared_error_sum = 0.0;
    const Eigen::Matrix2d rotation = loose_vpr_common::rotationMatrix2d(correction.state(2));
    for (size_t index = 0; index < observations.size(); ++index)
    {
        const Eigen::Vector2d prediction =
            rotation * observations[index].predicted_camera_position_en +
            correction.state.head<2>();
        const double residual_m =
            (observations[index].observation.map_position_en - prediction).norm();
        // Juedge if the residual is within the RANSAC threshold to consider it an inlier.
        if (residual_m > bootstrap_config_.ransac_threshold_m) continue;
        inliers.push_back(index);
        squared_error_sum += residual_m * residual_m;
    }
    if (rmse_m)
    {
        *rmse_m = inliers.empty() ?
            std::numeric_limits<double>::quiet_NaN() :
            std::sqrt(squared_error_sum / static_cast<double>(inliers.size()));
    }
    return inliers;
}

LocalRecoverySolution FusionRecoveryEstimator::solveLocalTranslation(
    const std::deque<LocalRecoveryObservation>& observations) const
{
    LocalRecoverySolution solution;
    const size_t minimum_samples = localMinimumSamples();
    if (observations.size() < minimum_samples) return solution;

    size_t best_count = 0;
    double best_rmse_m = std::numeric_limits<double>::infinity();
    double best_mean_chi2 = std::numeric_limits<double>::infinity();
    Eigen::Vector2d best_translation = Eigen::Vector2d::Zero();
    for (const LocalRecoveryObservation& hypothesis : observations)
    {
        Alignment correction;
        correction.state.head<2>() =
            hypothesis.observation.map_position_en -
            hypothesis.predicted_camera_position_en;
        double rmse_m = std::numeric_limits<double>::quiet_NaN();
        const std::vector<size_t> inliers =
            localInliers(observations, correction, &rmse_m);
        const double mean_chi2 = meanMahalanobisSquared(
            observations, correction.state.head<2>(), inliers);
        if (inliers.size() > best_count ||
            (inliers.size() == best_count &&
             (mean_chi2 < best_mean_chi2 ||
              (mean_chi2 == best_mean_chi2 && rmse_m < best_rmse_m))))
        {
            best_count = inliers.size();
            best_rmse_m = rmse_m;
            best_mean_chi2 = mean_chi2;
            best_translation = correction.state.head<2>();
        }
    }
    if (best_count < minimum_samples) return solution;

    Alignment correction;
    correction.state.head<2>() = best_translation;
    double provisional_rmse_m = std::numeric_limits<double>::quiet_NaN();
    std::vector<size_t> inliers =
        localInliers(observations, correction, &provisional_rmse_m);
    Eigen::Matrix2d information = Eigen::Matrix2d::Zero();
    Eigen::Vector2d information_vector = Eigen::Vector2d::Zero();
    for (const size_t index : inliers)
    {
        const LocalRecoveryObservation& sample = observations[index];
        const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(
            sample.observation.covariance_en);
        if (covariance_solver.info() != Eigen::Success ||
            !covariance_solver.isPositive())
        {
            return solution;
        }
        const Eigen::Matrix2d sample_information =
            covariance_solver.solve(Eigen::Matrix2d::Identity());
        const Eigen::Vector2d offset =
            sample.observation.map_position_en -
            sample.predicted_camera_position_en;
        information += sample_information;
        information_vector += sample_information * offset;
    }
    const Eigen::LDLT<Eigen::Matrix2d> information_solver(information);
    if (information_solver.info() != Eigen::Success ||
        !information_solver.isPositive())
    {
        return solution;
    }
    correction.state.head<2>() = information_solver.solve(information_vector);
    correction.covariance.setZero();
    correction.covariance.topLeftCorner<2, 2>() =
        information_solver.solve(Eigen::Matrix2d::Identity());
    // Store a finite placeholder; estimates_yaw=false makes it non-authoritative.
    correction.covariance(2, 2) = std::pow(
        loose_vpr_common::degreesToRadians(bootstrap_config_.yaw_sigma_floor_deg), 2.0);
    // Recompute the inliers and rmse using the translation optimized via weighted least squares.
    inliers = localInliers(observations, correction, &solution.rmse_m);
    // Require spatially separated inliers for a reliable proposal.
    solution.baseline_m = localBaseline(observations, inliers);
    if (inliers.size() < minimum_samples ||
        solution.baseline_m < localMinimumBaseline() ||
        !std::isfinite(solution.rmse_m) ||
        solution.rmse_m > bootstrap_config_.max_rmse_m ||
        correction.state.head<2>().norm() >
            recovery_config_.max_distance_without_absolute_m)
    {
        return LocalRecoverySolution();
    }
    solution.valid = true;
    solution.estimates_yaw = false;
    solution.correction = correction;
    solution.inliers = inliers;
    return solution;
}

LocalRecoverySolution FusionRecoveryEstimator::solveLocalSe2(
    const std::deque<LocalRecoveryObservation>& observations) const
{
    LocalRecoverySolution solution;
    const size_t minimum_samples = localMinimumSamples();
    if (observations.size() < minimum_samples) return solution;

    size_t best_count = 0;
    double best_rmse_m = std::numeric_limits<double>::infinity();
    double best_mean_chi2 = std::numeric_limits<double>::infinity();
    Alignment best_correction;
    for (size_t first = 0; first < observations.size(); ++first)
    {
        for (size_t second = first + 1; second < observations.size(); ++second)
        {
            const Eigen::Vector2d delta_prediction =
                observations[second].predicted_camera_position_en -
                observations[first].predicted_camera_position_en;
            const Eigen::Vector2d delta_measurement =
                observations[second].observation.map_position_en -
                observations[first].observation.map_position_en;
            if (delta_prediction.norm() <
                    recovery_config_.min_pair_baseline_m ||
                delta_measurement.norm() < 1e-6)
            {
                continue;
            }
            Alignment correction;
            correction.state(2) = std::atan2(
                delta_prediction.x() * delta_measurement.y() -
                    delta_prediction.y() * delta_measurement.x(),
                delta_prediction.dot(delta_measurement));
            correction.state.head<2>() =
                observations[first].observation.map_position_en -
                loose_vpr_common::rotationMatrix2d(correction.state(2)) *
                    observations[first].predicted_camera_position_en;
            double rmse_m = std::numeric_limits<double>::quiet_NaN();
            const std::vector<size_t> inliers =
                localInliers(observations, correction, &rmse_m);
            const double mean_chi2 = meanMahalanobisSquared(
                observations, correction, inliers);
            if (inliers.size() > best_count ||
                (inliers.size() == best_count &&
                 (mean_chi2 < best_mean_chi2 ||
                  (mean_chi2 == best_mean_chi2 && rmse_m < best_rmse_m))))
            {
                best_count = inliers.size();
                best_rmse_m = rmse_m;
                best_mean_chi2 = mean_chi2;
                best_correction = correction;
            }
        }
    }
    if (best_count < minimum_samples) return solution;

    // Refine the RANSAC hypothesis with the full 2-D information matrix of
    // every inlier.  The previous centroid/angle shortcut divided by
    // trace(R), which is only equivalent to isotropic noise and loses the
    // orientation of anisotropic matcher uncertainty.
    Alignment correction = best_correction;
    std::vector<size_t> inliers = localInliers(observations, correction, nullptr);
    for (int iteration = 0; iteration < 5; ++iteration)
    {
        Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
        Eigen::Vector3d information_vector = Eigen::Vector3d::Zero();
        for (const size_t index : inliers)
        {
            const LocalRecoveryObservation& sample = observations[index];
            const Eigen::Matrix2d rotation =
                loose_vpr_common::rotationMatrix2d(correction.state(2));
            const Eigen::Vector2d rotated_position =
                rotation * sample.predicted_camera_position_en;
            const Eigen::Vector2d residual =
                sample.observation.map_position_en -
                (rotated_position + correction.state.head<2>());
            const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(
                sample.observation.covariance_en);
            if (covariance_solver.info() != Eigen::Success ||
                !covariance_solver.isPositive())
            {
                return solution;
            }
            Eigen::Matrix<double, 2, 3> jacobian;
            jacobian << 1.0, 0.0, -rotated_position.y(),
                        0.0, 1.0,  rotated_position.x();
            const Eigen::Matrix2d sample_information =
                covariance_solver.solve(Eigen::Matrix2d::Identity());
            information += jacobian.transpose() * sample_information * jacobian;
            information_vector += jacobian.transpose() * sample_information * residual;
        }
        const Eigen::LDLT<Eigen::Matrix3d> information_solver(information);
        if (information_solver.info() != Eigen::Success ||
            !information_solver.isPositive())
        {
            return solution;
        }
        const Eigen::Vector3d delta =
            information_solver.solve(information_vector);
        if (!delta.allFinite()) return solution;
        correction.state += delta;
        inliers = localInliers(observations, correction, nullptr);
        if (delta.norm() < 1e-8) break;
    }
    inliers = localInliers(observations, correction, &solution.rmse_m);
    solution.baseline_m = localBaseline(observations, inliers);
    if (inliers.size() < minimum_samples ||
        solution.baseline_m < localYawBaseline() ||
        !std::isfinite(solution.rmse_m) ||
        solution.rmse_m > bootstrap_config_.max_rmse_m)
    {
        return LocalRecoverySolution();
    }

    Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
    for (const size_t index : inliers)
    {
        const LocalRecoveryObservation& sample = observations[index];
        const Eigen::Vector2d rotated_position =
            loose_vpr_common::rotationMatrix2d(correction.state(2)) *
            sample.predicted_camera_position_en;
        Eigen::Matrix<double, 2, 3> jacobian;
        jacobian << 1.0, 0.0, -rotated_position.y(),
                    0.0, 1.0,  rotated_position.x();
        const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(
            sample.observation.covariance_en);
        if (covariance_solver.info() != Eigen::Success ||
            !covariance_solver.isPositive())
        {
            return LocalRecoverySolution();
        }
        information += jacobian.transpose() *
            covariance_solver.solve(jacobian);
    }
    const Eigen::LDLT<Eigen::Matrix3d> information_solver(information);
    if (information_solver.info() != Eigen::Success ||
        !information_solver.isPositive())
    {
        return LocalRecoverySolution();
    }
    correction.covariance =
        information_solver.solve(Eigen::Matrix3d::Identity());
    const double yaw_sigma_raw_rad = std::sqrt(std::max(
        0.0, correction.covariance(2, 2)));
    correction.covariance(0, 0) +=
        std::pow(bootstrap_config_.translation_sigma_floor_m, 2.0);
    correction.covariance(1, 1) +=
        std::pow(bootstrap_config_.translation_sigma_floor_m, 2.0);
    correction.covariance(2, 2) += std::pow(
        loose_vpr_common::degreesToRadians(bootstrap_config_.yaw_sigma_floor_deg), 2.0);
    correction.covariance = 0.5 *
        (correction.covariance + correction.covariance.transpose());

    const LocalRecoveryObservation& reference = observations[inliers.back()];
    const double reference_correction_m =
        (loose_vpr_common::rotationMatrix2d(correction.state(2)) *
             reference.predicted_camera_position_en +
         correction.state.head<2>() -
         reference.predicted_camera_position_en).norm();
    const double maximum_yaw_correction_deg = std::max(
        3.0 * bootstrap_config_.yaw_sigma_floor_deg,
        6.0 * pose_graph_config_.vio_relative_yaw_sigma_deg);
    if (reference_correction_m >
            recovery_config_.max_distance_without_absolute_m ||
        std::abs(correction.state(2)) * 180.0 / loose_vpr_common::kPi >
            maximum_yaw_correction_deg)
    {
        return LocalRecoverySolution();
    }
    solution.valid = true;
    solution.estimates_yaw = true;
    solution.correction = correction;
    solution.inliers = inliers;
    solution.yaw_sigma_raw_rad = yaw_sigma_raw_rad;
    return solution;
}

LocalRecoverySolution FusionRecoveryEstimator::solveLocal(
    const std::deque<LocalRecoveryObservation>& observations) const
{
    const LocalRecoverySolution translation =
        solveLocalTranslation(observations);
    const LocalRecoverySolution se2 = solveLocalSe2(observations);
    // Translation is the conservative provisional model.  SE(2) is only
    // allowed when its yaw correction is statistically distinguishable from
    // zero; held-out validation makes the final choice below.
    if (translation.valid) return translation;
    if (se2.valid && localYawEstimateIsSignificant(se2)) return se2;
    return LocalRecoverySolution();
}

bool FusionRecoveryEstimator::localYawEstimateIsSignificant(
    const LocalRecoverySolution& solution) const
{
    if (!solution.valid || !solution.estimates_yaw) return false;
    const double yaw_sigma = std::sqrt(std::max(
        0.0, solution.correction.covariance(2, 2)));
    if (!std::isfinite(yaw_sigma)) return false;
    return std::abs(solution.correction.state(2)) >= yaw_sigma;
}

std::vector<RecoveryPositionHypothesis>
FusionRecoveryEstimator::recoveryPositionHypotheses(
    const std::deque<LocalRecoveryObservation>& observations,
    size_t maximum_hypotheses) const
{
    std::vector<RecoveryPositionHypothesis> hypotheses;
    if (observations.empty() || maximum_hypotheses == 0) return hypotheses;

    struct Candidate
    {
        RecoveryPositionHypothesis hypothesis;
        std::vector<size_t> inliers;
    };
    std::vector<Candidate> candidates;
    candidates.reserve(observations.size());
    const double threshold_m = bootstrap_config_.ransac_threshold_m;
    const double prediction_variance =
        measurement_config_.innovation_minimum_sigma_m *
        measurement_config_.innovation_minimum_sigma_m;

    for (const LocalRecoveryObservation& seed : observations)
    {
        Eigen::Vector2d correction =
            seed.observation.map_position_en -
            seed.predicted_camera_position_en;
        Candidate candidate;
        Eigen::Matrix2d information = Eigen::Matrix2d::Zero();

        // Two robust weighted-mean iterations are sufficient for a 2D
        // translation cluster and keep the estimator deterministic.
        for (int iteration = 0; iteration < 2; ++iteration)
        {
            information.setZero();
            Eigen::Vector2d information_vector = Eigen::Vector2d::Zero();
            candidate.inliers.clear();
            for (size_t index = 0; index < observations.size(); ++index)
            {
                const LocalRecoveryObservation& sample = observations[index];
                const Eigen::Vector2d sample_correction =
                    sample.observation.map_position_en -
                    sample.predicted_camera_position_en;
                if ((sample_correction - correction).norm() > threshold_m)
                    continue;
                Eigen::Matrix2d covariance = sample.observation.covariance_en;
                covariance.diagonal().array() += prediction_variance;
                covariance = 0.5 * (covariance + covariance.transpose());
                const Eigen::LDLT<Eigen::Matrix2d> solver(covariance);
                if (solver.info() != Eigen::Success || !solver.isPositive())
                    continue;
                const Eigen::Matrix2d sample_information =
                    solver.solve(Eigen::Matrix2d::Identity());
                information += sample_information;
                information_vector += sample_information * sample_correction;
                candidate.inliers.push_back(index);
            }
            if (candidate.inliers.empty()) break;
            const Eigen::LDLT<Eigen::Matrix2d> information_solver(information);
            if (information_solver.info() != Eigen::Success ||
                !information_solver.isPositive())
            {
                candidate.inliers.clear();
                break;
            }
            correction = information_solver.solve(information_vector);
        }
        if (candidate.inliers.empty()) continue;

        double squared_error_sum = 0.0;
        rclcpp::Time latest_stamp{0, 0, RCL_ROS_TIME};
        for (const size_t index : candidate.inliers)
        {
            const LocalRecoveryObservation& sample = observations[index];
            const Eigen::Vector2d sample_correction =
                sample.observation.map_position_en -
                sample.predicted_camera_position_en;
            squared_error_sum += (sample_correction - correction).squaredNorm();
            if (latest_stamp.nanoseconds() == 0 || sample.observation.stamp > latest_stamp)
                latest_stamp = sample.observation.stamp;
        }
        const Eigen::LDLT<Eigen::Matrix2d> information_solver(information);
        if (information_solver.info() != Eigen::Success ||
            !information_solver.isPositive())
        {
            continue;
        }
        candidate.hypothesis.correction_en = correction;
        candidate.hypothesis.covariance_en =
            information_solver.solve(Eigen::Matrix2d::Identity());
        candidate.hypothesis.support_count = candidate.inliers.size();
        candidate.hypothesis.support_baseline_m =
            localBaseline(observations, candidate.inliers);
        candidate.hypothesis.rmse_m = std::sqrt(
            squared_error_sum / static_cast<double>(candidate.inliers.size()));
        candidate.hypothesis.latest_stamp = latest_stamp;
        candidates.push_back(candidate);
    }

    std::sort(candidates.begin(), candidates.end(),
        [](const Candidate& first, const Candidate& second) {
            if (first.hypothesis.support_count !=
                second.hypothesis.support_count)
            {
                return first.hypothesis.support_count >
                    second.hypothesis.support_count;
            }
            if (first.hypothesis.support_baseline_m !=
                second.hypothesis.support_baseline_m)
            {
                return first.hypothesis.support_baseline_m >
                    second.hypothesis.support_baseline_m;
            }
            if (first.hypothesis.rmse_m != second.hypothesis.rmse_m)
                return first.hypothesis.rmse_m < second.hypothesis.rmse_m;
            return first.hypothesis.latest_stamp > second.hypothesis.latest_stamp;
        });

    for (const Candidate& candidate : candidates)
    {
        const auto duplicate = std::find_if(
            hypotheses.begin(), hypotheses.end(),
            [&candidate, threshold_m](const RecoveryPositionHypothesis& existing) {
                return (existing.correction_en -
                        candidate.hypothesis.correction_en).norm() <=
                    0.5 * threshold_m;
            });
        if (duplicate != hypotheses.end()) continue;
        hypotheses.push_back(candidate.hypothesis);
        if (hypotheses.size() >= maximum_hypotheses) break;
    }
    return hypotheses;
}

bool FusionRecoveryEstimator::annotateValidation(
    const std::deque<LocalRecoveryObservation>& observations,
    LocalRecoverySolution* solution) const
{
    if (!solution || !solution->valid || observations.empty()) return false;

    std::vector<size_t> inliers;
    inliers.reserve(observations.size());
    double squared_error_sum = 0.0;
    double chi2_sum = 0.0;
    double nll_sum = 0.0;
    size_t statistic_count = 0;
    for (size_t index = 0; index < observations.size(); ++index)
    {
        double residual_m = std::numeric_limits<double>::quiet_NaN();
        double normalized_residual = std::numeric_limits<double>::quiet_NaN();
        double residual_log_determinant =
            std::numeric_limits<double>::quiet_NaN();
        const bool consistent = localProposalConsistent(
            solution->correction, solution->estimates_yaw,
            observations[index], &residual_m, &normalized_residual,
            &residual_log_determinant);
        if (std::isfinite(normalized_residual) &&
            std::isfinite(residual_log_determinant))
        {
            chi2_sum += normalized_residual;
            nll_sum += 0.5 * (normalized_residual + residual_log_determinant +
                2.0 * std::log(2.0 * loose_vpr_common::kPi));
            ++statistic_count;
        }
        if (!consistent)
        {
            continue;
        }
        inliers.push_back(index);
        squared_error_sum += residual_m * residual_m;
    }

    solution->validation_inlier_count = inliers.size();
    solution->validation_baseline_m = localBaseline(observations, inliers);
    solution->validation_rmse_m = inliers.empty() ?
        std::numeric_limits<double>::quiet_NaN() :
        std::sqrt(squared_error_sum / static_cast<double>(inliers.size()));
    solution->validation_statistic_count = statistic_count;
    solution->validation_chi2_sum = statistic_count == 0 ?
        std::numeric_limits<double>::quiet_NaN() : chi2_sum;
    solution->validation_mean_chi2 = statistic_count == 0 ?
        std::numeric_limits<double>::quiet_NaN() :
        chi2_sum / static_cast<double>(statistic_count);
    solution->validation_nll = statistic_count == 0 ?
        std::numeric_limits<double>::quiet_NaN() : nll_sum;
    return inliers.size() >= localMinimumSamples() &&
        solution->validation_baseline_m >= localMinimumBaseline() &&
        std::isfinite(solution->validation_rmse_m);
}

LocalRecoverySolution FusionRecoveryEstimator::solveLocalValidated(
    const std::deque<LocalRecoveryObservation>& proposal_observations,
    const std::deque<LocalRecoveryObservation>& validation_observations,
    LocalRecoverySolution* translation_candidate,
    LocalRecoverySolution* se2_candidate,
    LocalModelSelectionDiagnostic* diagnostic) const
{
    if (translation_candidate) *translation_candidate = LocalRecoverySolution();
    if (se2_candidate) *se2_candidate = LocalRecoverySolution();
    if (diagnostic)
    {
        *diagnostic = LocalModelSelectionDiagnostic();
        diagnostic->evaluated = true;
        diagnostic->validation_sample_count = validation_observations.size();
        diagnostic->required_rmse_improvement_m =
            measurement_config_.minimum_sigma_m;
        std::unordered_map<std::string, size_t> tile_counts;
        for (const LocalRecoveryObservation& observation : validation_observations)
            ++tile_counts[observation.observation.tile_id];
        diagnostic->validation_unique_tile_count = tile_counts.size();
        double squared_group_fraction_sum = 0.0;
        if (!validation_observations.empty())
        {
            const double sample_count =
                static_cast<double>(validation_observations.size());
            for (const auto& tile_count : tile_counts)
            {
                const double fraction =
                    static_cast<double>(tile_count.second) / sample_count;
                squared_group_fraction_sum += fraction * fraction;
            }
        }
        diagnostic->validation_effective_tile_count =
            squared_group_fraction_sum > 0.0 ?
                1.0 / squared_group_fraction_sum : 0.0;
    }
    if (proposal_observations.empty() || validation_observations.empty())
    {
        if (diagnostic) diagnostic->reason = "missing_proposal_or_validation";
        return LocalRecoverySolution();
    }

    // Keep the fitted parameters independent of every validation sample.
    LocalRecoverySolution translation =
        solveLocalTranslation(proposal_observations);
    LocalRecoverySolution se2 = solveLocalSe2(proposal_observations);
    const bool translation_valid = annotateValidation(
        validation_observations, &translation);
    const bool se2_valid = annotateValidation(validation_observations, &se2);
    if (translation_candidate) *translation_candidate = translation;
    if (se2_candidate) *se2_candidate = se2;

    const bool yaw_significant = localYawEstimateIsSignificant(se2);
    const bool rmse_margin_met = translation_valid && se2_valid &&
        std::isfinite(translation.validation_rmse_m) &&
        std::isfinite(se2.validation_rmse_m) &&
        se2.validation_rmse_m + measurement_config_.minimum_sigma_m <
            translation.validation_rmse_m;
    if (diagnostic)
    {
        diagnostic->translation = translation;
        diagnostic->se2 = se2;
        diagnostic->translation_valid = translation_valid;
        diagnostic->se2_valid = se2_valid;
        diagnostic->se2_yaw_significant = yaw_significant;
        diagnostic->se2_rmse_margin_met = rmse_margin_met;
        if (se2.valid)
        {
            diagnostic->se2_yaw_deg = loose_vpr_common::radiansToDegrees(
                se2.correction.state(2));
            diagnostic->se2_yaw_sigma_raw_deg =
                loose_vpr_common::radiansToDegrees(se2.yaw_sigma_raw_rad);
            diagnostic->se2_yaw_sigma_final_deg =
                loose_vpr_common::radiansToDegrees(std::sqrt(std::max(
                    0.0, se2.correction.covariance(2, 2))));
        }
        if (translation_valid && se2_valid)
            diagnostic->rmse_improvement_m =
                translation.validation_rmse_m - se2.validation_rmse_m;
    }

    const auto final_refit =
        [this, &proposal_observations, &validation_observations, diagnostic](
            const LocalRecoverySolution& validated) {
            std::deque<LocalRecoveryObservation> combined =
                proposal_observations;
            combined.insert(combined.end(), validation_observations.begin(),
                            validation_observations.end());
            const LocalRecoverySolution refitted = validated.estimates_yaw ?
                solveLocalSe2(combined) : solveLocalTranslation(combined);
            if (!refitted.valid)
            {
                if (diagnostic)
                {
                    diagnostic->selected_model = "rejected";
                    diagnostic->reason = "validated_model_final_refit_failed";
                }
                return LocalRecoverySolution();
            }

            // Submission uses combined-pool indices, but the validation
            // statistics must continue to describe the proposal-only fit.
            LocalRecoverySolution result = validated;
            result.correction = refitted.correction;
            result.inliers = refitted.inliers;
            result.baseline_m = refitted.baseline_m;
            result.rmse_m = refitted.rmse_m;
            result.yaw_sigma_raw_rad = refitted.yaw_sigma_raw_rad;
            return result;
        };

    if (!translation_valid &&
        (!se2_valid || !yaw_significant))
    {
        if (diagnostic)
        {
            diagnostic->selected_model = "rejected";
            diagnostic->reason = !se2_valid ?
                "translation_and_se2_validation_invalid" :
                "translation_invalid_and_se2_yaw_insignificant";
        }
        return LocalRecoverySolution();
    }
    if (!translation_valid)
    {
        if (diagnostic)
        {
            diagnostic->selected_model = "se2";
            diagnostic->reason = "translation_validation_invalid";
        }
        return final_refit(se2);
    }
    if (!se2_valid || !yaw_significant)
    {
        if (diagnostic)
        {
            diagnostic->selected_model = "translation";
            diagnostic->reason = !se2_valid ?
                "se2_validation_invalid" :
                (rmse_margin_met ? "se2_yaw_insignificant" :
                 "se2_yaw_insignificant_and_rmse_margin_not_met");
        }
        return final_refit(translation);
    }

    // Keep the lower-complexity translation model unless SE(2) predicts the
    // independent validation set materially better than its extra yaw state.
    if (rmse_margin_met)
    {
        if (diagnostic)
        {
            diagnostic->selected_model = "se2";
            diagnostic->reason = "se2_rmse_margin_met";
        }
        return final_refit(se2);
    }
    if (diagnostic)
    {
        diagnostic->selected_model = "translation";
        diagnostic->reason = "se2_rmse_margin_not_met";
    }
    return final_refit(translation);
}

bool FusionRecoveryEstimator::localValidationNeedsMoreEvidence(
    const LocalRecoverySolution& translation_candidate,
    const LocalRecoverySolution& se2_candidate,
    bool coherent_contradiction) const
{
    if (coherent_contradiction) return false;

    const size_t minimum_samples = localMinimumSamples();
    const double minimum_baseline_m = localMinimumBaseline();
    const auto one_sample_can_complete_validation =
        [this, minimum_samples, minimum_baseline_m](
            const LocalRecoverySolution& candidate) {
            if (!candidate.valid ||
                !std::isfinite(candidate.validation_rmse_m) ||
                candidate.validation_rmse_m > bootstrap_config_.max_rmse_m ||
                !std::isfinite(candidate.validation_baseline_m) ||
                candidate.validation_baseline_m < 0.0)
            {
                return false;
            }
            if (candidate.validation_inlier_count + 1 < minimum_samples)
                return false;
            return candidate.validation_baseline_m +
                    recovery_config_.min_sample_separation_m >=
                minimum_baseline_m;
        };

    if (one_sample_can_complete_validation(translation_candidate))
        return true;
    return localYawEstimateIsSignificant(se2_candidate) &&
        one_sample_can_complete_validation(se2_candidate);
}

bool FusionRecoveryEstimator::localProposalConsistent(
    const Alignment& proposal, bool proposal_estimates_yaw,
    const LocalRecoveryObservation& observation,
    double* residual_m, double* normalized_residual,
    double* residual_log_determinant) const
{
    if (residual_m) *residual_m = std::numeric_limits<double>::quiet_NaN();
    if (normalized_residual)
        *normalized_residual = std::numeric_limits<double>::quiet_NaN();
    if (residual_log_determinant)
        *residual_log_determinant = std::numeric_limits<double>::quiet_NaN();

    // Apply the proposal yaw correction to the predicted ENU camera position.
    const Eigen::Vector2d rotated_position =
        loose_vpr_common::rotationMatrix2d(proposal.state(2)) *
        observation.predicted_camera_position_en;
    // Compute the residual.
    const Eigen::Vector2d residual =
        observation.observation.map_position_en -
        (rotated_position + proposal.state.head<2>());
    // Jacobian of corrected position with respect to [tx, ty, yaw].
    Eigen::Matrix<double, 2, 3> jacobian;
    jacobian << 1.0, 0.0, -rotated_position.y(),
                0.0, 1.0,  rotated_position.x();
    // Start with VPR observation covariance.
    Eigen::Matrix2d residual_covariance =
        observation.observation.covariance_en;
    // Propagate full proposal covariance only when yaw was estimated.
    if (proposal_estimates_yaw)
        residual_covariance += jacobian * proposal.covariance * jacobian.transpose();
    else
        residual_covariance += proposal.covariance.topLeftCorner<2, 2>();
    // Add the configured innovation-variance floor.
    residual_covariance.diagonal().array() +=
        measurement_config_.innovation_minimum_sigma_m *
        measurement_config_.innovation_minimum_sigma_m;
    // Make sure the residual covariance is symmetric to avoid numerical issues.
    residual_covariance = 0.5 *
        (residual_covariance + residual_covariance.transpose());
    const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(residual_covariance);
    if (covariance_solver.info() != Eigen::Success ||
        !covariance_solver.isPositive())
    {
        return false;
    }
    // Compute the normalized residual (chi-squared) using the Mahalanobis distance.
    const double chi2 = residual.dot(covariance_solver.solve(residual));
    if (residual_m) *residual_m = residual.norm();
    if (normalized_residual) *normalized_residual = chi2;
    if (residual_log_determinant)
    {
        const double determinant = residual_covariance.determinant();
        if (std::isfinite(determinant) && determinant > 0.0)
            *residual_log_determinant = std::log(determinant);
    }
    return residual.norm() <= bootstrap_config_.ransac_threshold_m &&
        std::isfinite(chi2) &&
        chi2 <= measurement_config_.innovation_chi2_gate;
}

bool FusionRecoveryEstimator::globalProposalConsistent(
    const Alignment& proposal, double scale, double log_scale_variance,
    const rclcpp::Time& reference_stamp,
    const Eigen::Vector2d& reference_camera_position_v,
    const Observation& observation,
    double* residual_m, double* normalized_residual) const
{
    if (residual_m) *residual_m = std::numeric_limits<double>::quiet_NaN();
    if (normalized_residual)
        *normalized_residual = std::numeric_limits<double>::quiet_NaN();

    const Eigen::Vector2d rotated_position =
        scale * loose_vpr_common::rotationMatrix2d(proposal.state(2)) * observation.camera_position_v;
    const Eigen::Vector2d residual = observation.map_position_en -
        (rotated_position + proposal.state.head<2>());
    Eigen::Matrix<double, 2, 3> alignment_jacobian;
    alignment_jacobian << 1.0, 0.0, -rotated_position.y(),
                          0.0, 1.0,  rotated_position.x();
    Eigen::Matrix2d residual_covariance = observation.covariance_en +
        alignment_jacobian * proposal.covariance *
            alignment_jacobian.transpose();
    if (std::isfinite(log_scale_variance) && log_scale_variance > 0.0)
    {
        residual_covariance += log_scale_variance *
            rotated_position * rotated_position.transpose();
    }

    const double distance_from_proposal_m =
        (observation.camera_position_v - reference_camera_position_v).norm();
    const double elapsed_from_proposal_s = reference_stamp.nanoseconds() == 0 ? 0.0 :
        std::abs((observation.stamp - reference_stamp).seconds());
    const double process_variance =
        std::pow(measurement_config_.innovation_minimum_sigma_m, 2.0) +
        std::pow(measurement_config_.innovation_drift_sigma_per_sqrt_m, 2.0) *
            distance_from_proposal_m +
        std::pow(measurement_config_.innovation_random_walk_m_per_sqrt_s, 2.0) *
            elapsed_from_proposal_s;
    residual_covariance += process_variance * Eigen::Matrix2d::Identity();
    residual_covariance = 0.5 *
        (residual_covariance + residual_covariance.transpose());

    const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(residual_covariance);
    if (covariance_solver.info() != Eigen::Success ||
        !covariance_solver.isPositive())
    {
        return false;
    }
    const double chi2 = residual.dot(covariance_solver.solve(residual));
    if (residual_m) *residual_m = residual.norm();
    if (normalized_residual) *normalized_residual = chi2;
    return std::isfinite(chi2) &&
        chi2 <= measurement_config_.innovation_chi2_gate;
}

double FusionRecoveryEstimator::graphContinuityScore(
    const std::deque<GraphNode>& nodes, const GraphNode* frozen_boundary,
    double* maximum_translation_error_m,
    double* maximum_yaw_error_deg) const
{
    if (!maximum_translation_error_m || !maximum_yaw_error_deg)
        return std::numeric_limits<double>::infinity();
    // Set zero.
    *maximum_translation_error_m = 0.0;
    *maximum_yaw_error_deg = 0.0;
    double maximum_normalized_error = 0.0;
    // Define a lambda function to accumulate the maximum translation and yaw errors between two graph nodes.
    const auto accumulate_edge =
        [this, maximum_translation_error_m, maximum_yaw_error_deg,
         &maximum_normalized_error](const GraphNode& first,
                                    const GraphNode& second)
    {
        const double first_vio_yaw =
            loose_vpr_common::quaternionYawRadians(first.odometry.orientation_vb);
        const double second_vio_yaw =
            loose_vpr_common::quaternionYawRadians(second.odometry.orientation_vb);
        // The VIO translation difference between the two nodes in the first node's local VIO frame.
        const Eigen::Vector2d vio_translation = loose_vpr_common::rotationMatrix2d(-first_vio_yaw) *
            (second.odometry.position_v - first.odometry.position_v).head<2>();
        // The map translation difference between the two nodes in the first node's local map frame.
        const Eigen::Vector2d map_translation = loose_vpr_common::rotationMatrix2d(-first.global_pose[2]) *
            (Eigen::Vector2d(second.global_pose[0], second.global_pose[1]) -
             Eigen::Vector2d(first.global_pose[0], first.global_pose[1]));
        // Convert log-scale to linear scale.
        const double scale = std::exp(first.global_pose[3]);
        // Compute the translation error in meters between the map translation and the scaled VIO translation.
        const double translation_error_m =
            (map_translation - scale * vio_translation).norm();
        // Translation uncertainty grows with VIO distance.
        const double distance = vio_translation.norm();
        const double translation_sigma =
            pose_graph_config_.vio_relative_translation_sigma_m +
            pose_graph_config_.vio_relative_translation_sigma_per_meter * distance;
        const double translation_limit_m =
            std::max(1.5, 6.0 * translation_sigma);

        // Yaw uncertainty grows with VIO distance.
        const double vio_yaw_delta =
            loose_vpr_common::normalizeAngleRadians(second_vio_yaw - first_vio_yaw);
        const double map_yaw_delta = loose_vpr_common::normalizeAngleRadians(
            second.global_pose[2] - first.global_pose[2]);
        const double yaw_error_rad = std::abs(
            loose_vpr_common::normalizeAngleRadians(map_yaw_delta - vio_yaw_delta));
        const double yaw_sigma = loose_vpr_common::degreesToRadians(
            pose_graph_config_.vio_relative_yaw_sigma_deg +
            pose_graph_config_.vio_relative_yaw_sigma_per_meter_deg * distance);
        const double yaw_limit_rad =
            std::max(loose_vpr_common::degreesToRadians(2.0), 6.0 * yaw_sigma);

        *maximum_translation_error_m = std::max(
            *maximum_translation_error_m, translation_error_m);
        *maximum_yaw_error_deg = std::max(
            *maximum_yaw_error_deg, yaw_error_rad * 180.0 / loose_vpr_common::kPi);
        maximum_normalized_error = std::max(
            maximum_normalized_error,
            std::max(translation_error_m / translation_limit_m,
                     yaw_error_rad / yaw_limit_rad));
    };

    // The frozen/active edge is the critical fixed-lag boundary.
    if (frozen_boundary && !nodes.empty() &&
        frozen_boundary->odometry.stamp < nodes.front().odometry.stamp)
    {
        accumulate_edge(*frozen_boundary, nodes.front());
    }
    // Check the frozen boundary and all consecutive active-node edges.
    for (size_t index = 0; index + 1 < nodes.size(); ++index)
        accumulate_edge(nodes[index], nodes[index + 1]);
    return maximum_normalized_error;
}

}  // namespace loose_vpr_fusion
