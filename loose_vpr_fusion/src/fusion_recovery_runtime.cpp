#include "loose_vpr_fusion.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <geometry_msgs/TransformStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/NavSatStatus.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <sstream>
#include <unordered_set>
#include <stdexcept>

namespace loose_vpr_fusion
{

// Runtime recovery policy and proposal/commit state machines. Numerical
// recovery estimators remain isolated in fusion_recovery.cpp.
bool LooseVprFusion::requestGlobalRecoveryLocked(
    const ros::Time& stamp, const std::string& reason,
    uint64_t query_id, const std::string& tile_id,
    bool require_scale)
{
    // Basic Fusion is an ablation of the production recovery policy.  Keep
    // rejected/weak observations out of the graph, but never let them alter
    // the recovery state machine used by the production policy.
    if (config_.fusion_policy == "basic") return false;
    if (!initialized_ || global_recovery_required_) return false;
    std::deque<LocalRecoveryObservation> probe_local_observations;
    if (global_probe_active_ && global_probe_tracking_hypothesis_valid_)
        probe_local_observations = global_probe_confirming_observations_;
    else if (global_probe_active_)
        probe_local_observations = global_probe_local_observations_;
    global_probe_active_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearGlobalProbeHypothesisLocked();
    clearTrackingHealthMonitorLocked();
    tracking_health_monitor_armed_ = false;
    recovery_hint_observations_.clear();
    for (const LocalRecoveryObservation& probe : probe_local_observations)
        recovery_estimator_.appendLocalObservation(
            &recovery_hint_observations_, probe);
    global_recovery_required_ = true;
    // Retained only as diagnostic/evidence classification. Every recovery
    // transaction jointly estimates node scales regardless of this flag.
    recovery_scale_required_ = require_scale;
    pruneWindowRecoveryCandidatesLocked();
    window_recovery_first_stamp_ = stamp;
    recovery_output_convergence_active_ = false;
    // Invalidate an ordinary background solve immediately; it must not commit
    // while independent global support for recovery is still being collected.
    ++pose_graph_generation_;
    optimization_requested_ = false;
    optimization_request_nonlocal_commit_validated_ = false;
    publishStatusLocked(stamp,
        vpr_loose_msgs::LooseVprFusionStatus::EVENT_GLOBAL_RECOVERY_REQUESTED,
        reason, query_id, tile_id);
    ROS_WARN("[LooseVprFusion] request independent global VPR recovery: %s", reason.c_str());
    return true;
}

bool LooseVprFusion::startGlobalProbeLocked(
    const ros::Time& stamp,
    const LocalRecoverySolution* tracking_hypothesis)
{
    // A Basic Fusion run must remain a direct-fusion baseline; a probe would
    // otherwise leave a sticky recovery flag that contaminates later rows.
    if (config_.fusion_policy == "basic") return false;
    if (!initialized_ || global_recovery_required_ ||
        global_probe_active_)
    {
        return false;
    }
    global_probe_active_ = true;
    // A probe quarantines its absolute-position hypothesis just like formal
    // recovery. Invalidate queued/in-flight ordinary work now, including if
    // this probe is later cancelled before that background solve returns.
    ++pose_graph_generation_;
    optimization_requested_ = false;
    optimization_request_nonlocal_commit_validated_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearGlobalProbeHypothesisLocked();
    recovery_hint_observations_.clear();
    if (tracking_hypothesis && tracking_hypothesis->valid)
    {
        global_probe_tracking_hypothesis_valid_ = true;
        global_probe_tracking_hypothesis_ = *tracking_hypothesis;
    }
    clearTrackingHealthMonitorLocked();

    std::ostringstream detail;
    if (global_probe_tracking_hypothesis_valid_)
    {
        detail << "coherent tracking innovation detected: "
               << global_probe_tracking_hypothesis_.inliers.size()
               << " samples over " << std::fixed << std::setprecision(2)
               << global_probe_tracking_hypothesis_.baseline_m
               << "m; start quarantined global probe for independent confirmation";
    }
    else
    {
        detail << "absolute-position health is degrading; start quarantined "
               << "event-driven global probe at half budget";
    }
    publishStatusLocked(
        stamp,
        vpr_loose_msgs::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_STARTED,
        detail.str(), 0, "");
    ROS_WARN("[LooseVprFusion] %s", detail.str().c_str());
    return true;
}

void LooseVprFusion::cancelGlobalProbeLocked(
    const ros::Time& stamp, const std::string& reason,
    bool keep_tracking_health_armed)
{
    if (!global_probe_active_) return;
    global_probe_active_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearGlobalProbeHypothesisLocked();
    clearTrackingHealthMonitorLocked();
    tracking_health_monitor_armed_ = keep_tracking_health_armed;
    recovery_hint_observations_.clear();
    publishStatusLocked(
        stamp,
        vpr_loose_msgs::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_CANCELLED,
        reason, 0, "");
    ROS_INFO("[LooseVprFusion] cancel global probe: %s", reason.c_str());
}

void LooseVprFusion::clearTrackingHealthMonitorLocked()
{
    tracking_health_suspicious_observations_.clear();
    tracking_health_healthy_observations_.clear();
}

void LooseVprFusion::clearGlobalProbeHypothesisLocked()
{
    global_probe_tracking_hypothesis_valid_ = false;
    global_probe_tracking_hypothesis_ = LocalRecoverySolution();
    global_probe_confirming_observations_.clear();
    global_probe_contradicting_observations_.clear();
}

bool LooseVprFusion::updateTrackingHealthMonitorLocked(
    const Observation& observation,
    const Eigen::Vector2d& predicted_camera_position_en,
    double residual_m, std::string* event_detail)
{
    if (event_detail) event_detail->clear();
    if (global_recovery_required_ || !std::isfinite(residual_m))
        return false;

    // Tracking-health policy uses the prediction-only physical gate.  The
    // bootstrap RANSAC threshold remains reserved for geometric consensus.
    const double residual_gate_m = config_.measurement.physical_residual_gate_m;
    if (residual_m <= residual_gate_m)
    {
        recovery_estimator_.appendObservation(
            &tracking_health_healthy_observations_, observation);
        if (!recovery_estimator_.shortValidationEvidenceSufficient(
                tracking_health_healthy_observations_))
        {
            return false;
        }

        if (!tracking_health_monitor_armed_)
        {
            tracking_health_monitor_armed_ = true;
            tracking_health_suspicious_observations_.clear();
            if (event_detail)
            {
                std::ostringstream detail;
                detail << "tracking-health monitor armed after "
                       << tracking_health_healthy_observations_.size()
                       << " healthy observations over " << std::fixed
                       << std::setprecision(2)
                       << recovery_estimator_.observationBaseline(
                              tracking_health_healthy_observations_)
                       << "m";
                *event_detail = detail.str();
            }
            return false;
        }

        const size_t suspicious_count =
            tracking_health_suspicious_observations_.size();
        tracking_health_suspicious_observations_.clear();
        if (global_probe_active_ &&
            global_probe_tracking_hypothesis_valid_)
        {
            std::ostringstream detail;
            detail << "predicted-source health restored by "
                   << tracking_health_healthy_observations_.size()
                   << " spatially separated observations over "
                   << std::fixed << std::setprecision(2)
                   << recovery_estimator_.observationBaseline(
                          tracking_health_healthy_observations_)
                   << "m; cancel innovation-triggered global probe";
            if (event_detail) *event_detail = detail.str();
            cancelGlobalProbeLocked(
                observation.stamp, detail.str(), true);
        }
        else if (suspicious_count > 0 && event_detail)
        {
            std::ostringstream detail;
            detail << "tracking health restored; clear "
                   << suspicious_count << " isolated innovation samples after "
                   << tracking_health_healthy_observations_.size()
                   << " healthy observations over " << std::fixed
                   << std::setprecision(2)
                   << recovery_estimator_.observationBaseline(
                          tracking_health_healthy_observations_)
                   << "m";
            *event_detail = detail.str();
        }
        return false;
    }

    tracking_health_healthy_observations_.clear();
    if (!tracking_health_monitor_armed_)
    {
        tracking_health_suspicious_observations_.clear();
        if (event_detail)
        {
            std::ostringstream detail;
            detail << "tracking-health monitor remains unarmed: residual="
                   << std::fixed << std::setprecision(2) << residual_m
                   << "/" << residual_gate_m
                   << "m interrupted the required healthy "
                   << recovery_estimator_.localMinimumSamples()
                   << "-sample/"
                   << recovery_estimator_.localMinimumBaseline()
                   << "m baseline";
            *event_detail = detail.str();
        }
        return false;
    }

    LocalRecoveryObservation suspicious;
    suspicious.observation = observation;
    suspicious.predicted_camera_position_en =
        predicted_camera_position_en;
    recovery_estimator_.appendLocalObservation(
        &tracking_health_suspicious_observations_, suspicious);

    LocalRecoverySolution consensus;
    const bool coherent =
        recovery_estimator_.postRecoveryFailureEvidenceSufficient(
            tracking_health_suspicious_observations_, &consensus);
    std::vector<size_t> indices(
        tracking_health_suspicious_observations_.size());
    for (size_t index = 0; index < indices.size(); ++index)
        indices[index] = index;
    const double baseline_m = coherent ? consensus.baseline_m :
        recovery_estimator_.localBaseline(
            tracking_health_suspicious_observations_, indices);

    std::ostringstream detail;
    detail << "tracking-health innovation suspicion="
           << tracking_health_suspicious_observations_.size() << "/"
           << recovery_estimator_.localMinimumSamples()
           << ", baseline=" << std::fixed << std::setprecision(2)
           << baseline_m << "/"
           << recovery_estimator_.localMinimumBaseline()
           << "m, residual=" << residual_m << "/"
           << residual_gate_m << "m";

    if (coherent && !global_probe_active_ &&
        startGlobalProbeLocked(observation.stamp, &consensus))
    {
        detail << "; short coherent evidence starts an isolated global probe; "
               << "graph and scale remain unchanged";
        if (event_detail) *event_detail = detail.str();
        return true;
    }
    if (coherent && global_probe_active_)
        detail << "; global probe already active";
    if (event_detail) *event_detail = detail.str();
    return false;
}

void LooseVprFusion::updateRecoveryHealthLocked(const ros::Time& stamp)
{
    if (!initialized_ || graph_nodes_.empty()) return;

    // Recovery is deliberately sticky. Once prediction-based tracking is
    // declared unhealthy, only an independently validated global
    // relocalization (or a new VIO epoch) may restore it. Timing out into
    // the same prediction loop recreates a self-consistent wrong map lock.
    if (global_recovery_required_) return;

    if (last_absolute_constraint_stamp_.isZero()) return;
    const double elapsed = std::max(0.0, (stamp - last_absolute_constraint_stamp_).toSec());
    const double distance = std::max(
        0.0, graph_nodes_.back().cumulative_distance_m - last_absolute_constraint_distance_m_);
    if (!global_probe_active_ &&
        elapsed >= 0.5 * config_.recovery.max_seconds_without_absolute &&
        distance >=
            0.5 * config_.recovery.max_distance_without_absolute_m)
    {
        startGlobalProbeLocked(stamp);
    }
    if (elapsed >= config_.recovery.max_seconds_without_absolute &&
        distance >= config_.recovery.max_distance_without_absolute_m)
    {
        std::ostringstream detail;
        detail << "absolute-position health budget exhausted: " << std::fixed
               << std::setprecision(2) << elapsed << "s and " << distance << "m";
        requestGlobalRecoveryLocked(stamp, detail.str());
    }
}

bool LooseVprFusion::recordInnovationRejectionEvidenceLocked(
    const Observation& observation,
    const Eigen::Vector2d& predicted_camera_position_en,
    LocalRecoverySolution* consensus)
{
    LocalRecoveryObservation rejected_observation;
    rejected_observation.observation = observation;
    rejected_observation.predicted_camera_position_en =
        predicted_camera_position_en;
    recovery_estimator_.appendLocalObservation(
        &innovation_rejection_observations_, rejected_observation);
    consecutive_innovation_rejections_ = static_cast<uint32_t>(
        innovation_rejection_observations_.size());
    return recovery_estimator_.innovationRejectionEvidenceSufficient(
        innovation_rejection_observations_, consensus);
}

void LooseVprFusion::clearInnovationRejectionEvidenceLocked()
{
    innovation_rejection_observations_.clear();
    consecutive_innovation_rejections_ = 0;
}

BootstrapSolution LooseVprFusion::solveObservationSetLocked(
    std::deque<Observation>* observations, bool allow_scale,
    size_t minimum_unique_tiles_override)
{
    return runtime_scale_estimator_.solve(
        *observations, allow_scale, minimum_unique_tiles_override);
}

double LooseVprFusion::graphContinuityScoreLocked(
    const std::deque<GraphNode>& nodes,
    double* maximum_translation_error_m,
    double* maximum_yaw_error_deg) const
{
    // Include the frozen/active boundary in continuity checks.
    const GraphNode* frozen_boundary =
        frozen_boundary_node_valid_ ? &frozen_boundary_node_ : nullptr;
    return recovery_estimator_.graphContinuityScore(
        nodes, frozen_boundary, maximum_translation_error_m,
        maximum_yaw_error_deg);
}


void LooseVprFusion::pruneWindowRecoveryCandidatesLocked()
{
    window_recovery_candidates_.erase(
        std::remove_if(
            window_recovery_candidates_.begin(),
            window_recovery_candidates_.end(),
            [this](const WindowRecoveryCandidate& candidate) {
                size_t index = 0;
                return !findGraphNodeLocked(candidate.observation.stamp, &index);
            }),
        window_recovery_candidates_.end());
    while (window_recovery_candidates_.size() >
           static_cast<size_t>(config_.bootstrap.max_samples))
        window_recovery_candidates_.pop_front();
    if (window_recovery_candidates_.empty() && !global_recovery_required_ &&
        !global_probe_active_)
        window_recovery_first_stamp_ = ros::Time(0);
}

bool LooseVprFusion::retainWindowRecoveryCandidateLocked(
    const Observation& observation, uint8_t candidate_source,
    const Eigen::Matrix2d& factor_covariance)
{
    if (!observation.map_position_en.allFinite() ||
        !observation.camera_position_v.allFinite() ||
        !factor_covariance.allFinite())
        return false;
    size_t graph_index = 0;
    if (!findGraphNodeLocked(observation.stamp, &graph_index) ||
        graph_nodes_[graph_index].odometry.stamp != observation.stamp)
        return false;
    const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(factor_covariance);
    if (covariance_solver.info() != Eigen::Success ||
        !covariance_solver.isPositive())
        return false;

    pruneWindowRecoveryCandidatesLocked();
    const auto duplicate = std::find_if(
        window_recovery_candidates_.begin(), window_recovery_candidates_.end(),
        [&observation](const WindowRecoveryCandidate& candidate) {
            return candidate.observation.query_id == observation.query_id &&
                candidate.observation.stamp == observation.stamp;
        });
    if (duplicate != window_recovery_candidates_.end()) return true;
    if (!window_recovery_candidates_.empty() &&
        observation.stamp <=
            window_recovery_candidates_.back().observation.stamp)
        return false;
    // Separation is a metric map-frame criterion, not a raw VIO-distance
    // criterion. Resolve every camera on the same live graph snapshot while
    // holding the estimator lock; the VIO scale can differ across this pool.
    const auto camera_position = [this](size_t index, const Observation& sample) {
        const GraphNode& node = graph_nodes_[index];
        return Eigen::Vector2d(
            Eigen::Vector2d(node.global_pose[0], node.global_pose[1]) +
            loose_vpr_common::rotationMatrix2d(node.global_pose[2]) *
                sample.camera_offset_body_heading);
    };
    const Eigen::Vector2d current_camera = camera_position(graph_index, observation);
    if (!current_camera.allFinite()) return false;
    for (const WindowRecoveryCandidate& candidate :
         window_recovery_candidates_)
    {
        size_t candidate_node = 0;
        if (!findGraphNodeLocked(candidate.observation.stamp, &candidate_node))
            return false;
        const Eigen::Vector2d previous_camera =
            camera_position(candidate_node, candidate.observation);
        if (!previous_camera.allFinite() ||
            (previous_camera - current_camera).norm() <
            config_.recovery.min_sample_separation_m)
            return false;
    }
    WindowRecoveryCandidate candidate;
    candidate.observation = observation;
    candidate.observation.covariance_en = factor_covariance;
    candidate.candidate_source = candidate_source;
    window_recovery_candidates_.push_back(candidate);
    if (window_recovery_first_stamp_.isZero())
        window_recovery_first_stamp_ = observation.stamp;
    pruneWindowRecoveryCandidatesLocked();
    return true;
}

bool LooseVprFusion::tryWindowScaleRelocalizationLocked(
    const Observation& observation, Alignment* alignment_snapshot,
    std::string* event_detail)
{
    const auto reject = [event_detail](const std::string& reason) {
        if (event_detail) *event_detail = reason;
        return false;
    };
    if (graph_nodes_.empty())
        return false;
    pruneWindowRecoveryCandidatesLocked();

    const size_t minimum_samples = recovery_estimator_.localMinimumSamples();
    std::vector<WindowRecoveryCandidate> candidates(
        window_recovery_candidates_.begin(), window_recovery_candidates_.end());
    std::vector<size_t> global_indices;
    for (size_t index = 0; index < candidates.size(); ++index)
    {
        if (candidates[index].candidate_source ==
            vpr_loose_msgs::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
            global_indices.push_back(index);
    }
    const auto current = std::find_if(
        candidates.begin(), candidates.end(),
        [&observation](const WindowRecoveryCandidate& candidate) {
            return candidate.observation.query_id == observation.query_id &&
                candidate.observation.stamp == observation.stamp &&
                candidate.candidate_source ==
                    vpr_loose_msgs::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
        });
    if (current == candidates.end() || current != std::prev(candidates.end()))
        return reject("window-scale recovery waits for a new, separated global hold-out");
    const size_t current_index = static_cast<size_t>(
        std::distance(candidates.begin(), current));
    if (global_indices.size() < minimum_samples)
    {
        std::ostringstream detail;
        detail << "window-scale recovery quarantined "
               << candidates.size() << " candidates, global hold-outs="
               << global_indices.size() << "/" << minimum_samples;
        return reject(detail.str());
    }

    // Fix the temporal split before solving. Prediction-derived observations
    // can support training, but cannot authorize recovery as hold-out evidence.
    const size_t validation_count = minimum_samples;
    const size_t validation_first =
        global_indices[global_indices.size() - validation_count];
    std::vector<size_t> training_indices;
    std::vector<size_t> validation_indices;
    for (size_t index = 0; index < candidates.size(); ++index)
    {
        if (index >= validation_first &&
            candidates[index].candidate_source ==
                vpr_loose_msgs::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
            validation_indices.push_back(index);
        else if (index < validation_first)
            training_indices.push_back(index);
    }
    const ros::Time validation_first_stamp =
        candidates[validation_first].observation.stamp;
    for (const AbsoluteConstraint& constraint : absolute_constraints_)
    {
        if (constraint.node_index >= graph_nodes_.size()) continue;
        const GraphNode& node = graph_nodes_[constraint.node_index];
        if (node.odometry.stamp >= validation_first_stamp) continue;
        const auto duplicate = std::find_if(candidates.begin(), candidates.end(),
            [&constraint, &node](const WindowRecoveryCandidate& candidate) {
                return candidate.observation.query_id == constraint.query_id &&
                    candidate.observation.stamp == node.odometry.stamp;
            });
        if (duplicate != candidates.end()) continue;
        WindowRecoveryCandidate historical;
        historical.candidate_source = constraint.candidate_source;
        historical.observation.stamp = node.odometry.stamp;
        historical.observation.query_id = constraint.query_id;
        historical.observation.tile_id = constraint.tile_id;
        historical.observation.camera_offset_body_heading =
            constraint.camera_offset_body_heading;
        historical.observation.camera_position_v = node.odometry.position_v.head<2>() +
            loose_vpr_common::rotationMatrix2d(
                loose_vpr_common::quaternionYawRadians(node.odometry.orientation_vb)) *
                constraint.camera_offset_body_heading;
        historical.observation.map_position_en = constraint.map_position_en;
        historical.observation.covariance_en = constraint.covariance_en;
        training_indices.push_back(candidates.size());
        candidates.push_back(historical);
    }
    // Freeze support geometry before either graph solve. Use the same metric
    // camera positions for sampling, all inlier-baseline qualifications, and
    // the eventual correction budget. Optimizing a candidate must not create
    // the spatial support needed to authorize that candidate's own commit.
    std::vector<Eigen::Vector2d> support_camera_positions;
    support_camera_positions.reserve(candidates.size());
    for (const WindowRecoveryCandidate& candidate : candidates)
    {
        size_t graph_index = 0;
        if (!findGraphNodeLocked(candidate.observation.stamp, &graph_index))
            return reject("window-scale recovery support left the active graph");
        const GraphNode& node = graph_nodes_[graph_index];
        const Eigen::Vector2d camera =
            Eigen::Vector2d(node.global_pose[0], node.global_pose[1]) +
            loose_vpr_common::rotationMatrix2d(node.global_pose[2]) *
                candidate.observation.camera_offset_body_heading;
        if (!camera.allFinite())
            return reject("window-scale recovery has invalid metric camera support");
        support_camera_positions.push_back(camera);
    }
    std::sort(training_indices.begin(), training_indices.end(),
        [&candidates](size_t first, size_t second) {
            return candidates[first].observation.stamp <
                candidates[second].observation.stamp;
        });
    std::vector<size_t> separated_training_indices;
    for (size_t index : training_indices)
    {
        const bool separated = std::none_of(
            separated_training_indices.begin(), separated_training_indices.end(),
            [this, &support_camera_positions, index](size_t previous) {
                return (support_camera_positions[previous] -
                        support_camera_positions[index]).norm() <
                    config_.recovery.min_sample_separation_m;
            });
        if (separated) separated_training_indices.push_back(index);
    }
    training_indices.swap(separated_training_indices);
    if (training_indices.size() < minimum_samples)
        return reject("window-scale recovery waits for separated historical or candidate training support before global hold-outs");

    const auto support_baseline = [&support_camera_positions](
        const std::vector<size_t>& candidate_indices) {
        double baseline = 0.0;
        for (size_t first = 0; first < candidate_indices.size(); ++first)
        {
            for (size_t second = first + 1;
                 second < candidate_indices.size(); ++second)
            {
                baseline = std::max(baseline,
                    (support_camera_positions[candidate_indices[first]] -
                     support_camera_positions[candidate_indices[second]]).norm());
            }
        }
        return baseline;
    };
    const double minimum_baseline = recovery_estimator_.localMinimumBaseline();
    const double training_baseline = support_baseline(training_indices);
    const double validation_baseline = support_baseline(validation_indices);
    if (training_baseline < minimum_baseline ||
        validation_baseline < minimum_baseline)
    {
        std::ostringstream detail;
        detail << "window-scale recovery waits for the configured training and hold-out spatial baseline: training="
               << std::fixed << std::setprecision(2) << training_baseline
               << "m, hold-out=" << validation_baseline << "m, required="
               << minimum_baseline << "m";
        return reject(detail.str());
    }

    const auto matches = [this](
        const AbsoluteConstraint& constraint, const Observation& candidate) {
        return constraint.query_id == candidate.query_id &&
            constraint.node_index < graph_nodes_.size() &&
            graph_nodes_[constraint.node_index].odometry.stamp == candidate.stamp;
    };
    std::vector<AbsoluteConstraint> training_constraints = absolute_constraints_;
    training_constraints.erase(
        std::remove_if(training_constraints.begin(), training_constraints.end(),
            [this, &validation_first_stamp](const AbsoluteConstraint& constraint) {
                return constraint.node_index >= graph_nodes_.size() ||
                    graph_nodes_[constraint.node_index].odometry.stamp >=
                        validation_first_stamp;
            }), training_constraints.end());
    // Previously committed factors stay in every training refinement. Only
    // quarantined candidates may be removed by the training-only inlier test.
    const std::vector<AbsoluteConstraint> retained_training_history =
        training_constraints;
    const auto add_candidate = [this, &candidates, &matches](
        size_t index, std::vector<AbsoluteConstraint>* constraints) {
        const WindowRecoveryCandidate& candidate = candidates[index];
        const auto duplicate = std::find_if(constraints->begin(), constraints->end(),
            [&candidate, &matches](const AbsoluteConstraint& constraint) {
                return matches(constraint, candidate.observation);
            });
        if (duplicate != constraints->end()) return;
        size_t graph_index = 0;
        if (!findGraphNodeLocked(candidate.observation.stamp, &graph_index)) return;
        constraints->push_back({graph_index, candidate.observation.query_id,
            candidate.observation.tile_id, candidate.candidate_source,
            ObservationRole::kRecovery,
            candidate.observation.camera_offset_body_heading,
            candidate.observation.map_position_en,
            candidate.observation.covariance_en});
    };
    for (size_t index : training_indices)
        add_candidate(index, &training_constraints);

    const auto audit_factor_residuals = [&](const std::deque<GraphNode>& nodes,
                                            const std::vector<AbsoluteConstraint>& constraints,
                                            const char* stage) {
        if (config_.output.record_diagnostics)
            writeRecoveryFactors(observation.stamp, stage, nodes, constraints,
                                 candidates, validation_indices);
    };

    std::deque<GraphNode> proposal_nodes = graph_nodes_;
    if (!pose_graph_.solve(&proposal_nodes, training_constraints,
                          marginalization_prior_,
                          PoseGraphOptimizationMode::kLocalScale))
        return reject("window-scale recovery training graph solve failed; live graph unchanged");
    const size_t initial_training_factor_count = training_constraints.size();
    audit_factor_residuals(proposal_nodes, training_constraints, "training_seed");

    // Training support and untouched held-outs use the same residual test.
    // Held-outs are evaluated only after the training refinement below; no
    // common-scale fit or end-scale pseudo-measurement is added to the solve.
    const auto evaluate = [this, &candidates](
        const std::deque<GraphNode>& nodes,
        const std::vector<size_t>& indices,
        std::vector<size_t>* inliers, double* all_rmse,
        double* inlier_rmse, double* mean_chi2) {
        inliers->clear();
        double all_squared_error = 0.0;
        double inlier_squared_error = 0.0;
        double chi2_sum = 0.0;
        for (size_t index : indices)
        {
            const Observation& candidate =
                candidates[index].observation;
            size_t graph_index = 0;
            if (!findGraphNodeLocked(candidate.stamp, &graph_index)) return false;
            const GraphNode& node = nodes[graph_index];
            const Eigen::Vector2d residual = candidate.map_position_en -
                (Eigen::Vector2d(node.global_pose[0], node.global_pose[1]) +
                 loose_vpr_common::rotationMatrix2d(node.global_pose[2]) *
                     candidate.camera_offset_body_heading);
            Eigen::Matrix2d covariance = candidate.covariance_en;
            covariance.diagonal().array() += std::pow(
                config_.measurement.innovation_minimum_sigma_m, 2.0);
            const Eigen::LDLT<Eigen::Matrix2d> solver(covariance);
            if (!residual.allFinite() || solver.info() != Eigen::Success ||
                !solver.isPositive()) return false;
            const double chi2 = residual.dot(solver.solve(residual));
            if (!std::isfinite(chi2)) return false;
            all_squared_error += residual.squaredNorm();
            chi2_sum += chi2;
            if (residual.norm() <= config_.bootstrap.ransac_threshold_m &&
                chi2 <= config_.measurement.innovation_chi2_gate)
            {
                inliers->push_back(index);
                inlier_squared_error += residual.squaredNorm();
            }
        }
        *all_rmse = indices.empty() ? std::numeric_limits<double>::quiet_NaN() :
            std::sqrt(all_squared_error / indices.size());
        *inlier_rmse = inliers->empty() ? std::numeric_limits<double>::quiet_NaN() :
            std::sqrt(inlier_squared_error / inliers->size());
        *mean_chi2 = indices.empty() ? std::numeric_limits<double>::quiet_NaN() :
            chi2_sum / indices.size();
        return !indices.empty();
    };
    std::vector<size_t> training_inliers;
    double training_all_rmse = 0.0;
    double training_rmse = 0.0;
    double training_chi2 = 0.0;

    // A covariance-whitened Huber fit can leave a metric outlier effectively
    // unattenuated when its factor covariance is large. Do not let that seed
    // fit immediately predict the held-out observations. Refine using only
    // training support under the same metric/chi2 test used for validation.
    // Support can only shrink, never re-enter; held-outs are not evaluated or
    // used to choose support until the training set has stabilized. Retained
    // history remains robustly weighted rather than being silently deleted.
    constexpr size_t kMaximumTrainingRefits = 3;
    size_t training_refit_count = 0;
    std::vector<size_t> active_training_indices = training_indices;
    while (true)
    {
        if (!evaluate(proposal_nodes, active_training_indices,
                      &training_inliers, &training_all_rmse,
                      &training_rmse, &training_chi2) ||
            training_inliers.size() < minimum_samples ||
            support_baseline(training_inliers) < minimum_baseline)
        {
            std::ostringstream detail;
            detail << "window-scale training refinement lacks independent support: training="
                   << training_inliers.size() << "/" << training_indices.size()
                   << ", training factors initial/final="
                   << initial_training_factor_count << "/" << training_constraints.size()
                   << ", refits=" << training_refit_count
                   << "; held-outs unevaluated; live graph unchanged";
            return reject(detail.str());
        }
        if (training_inliers == active_training_indices) break;
        if (training_refit_count >= kMaximumTrainingRefits)
        {
            std::ostringstream detail;
            detail << "window-scale training refinement did not stabilize: training factors initial/final="
                   << initial_training_factor_count << "/" << training_constraints.size()
                   << ", refits=" << training_refit_count
                   << "; held-outs unevaluated; live graph unchanged";
            return reject(detail.str());
        }

        std::vector<AbsoluteConstraint> refined_constraints = retained_training_history;
        for (size_t index : training_inliers)
            add_candidate(index, &refined_constraints);
        active_training_indices = training_inliers;
        if (!pose_graph_.solve(&proposal_nodes, refined_constraints,
                              marginalization_prior_,
                              PoseGraphOptimizationMode::kLocalScale))
            return reject("window-scale training inlier refit failed; held-outs unevaluated; live graph unchanged");
        training_constraints.swap(refined_constraints);
        ++training_refit_count;
        const std::string stage = "training_refit_" +
            std::to_string(training_refit_count);
        audit_factor_residuals(proposal_nodes, training_constraints, stage.c_str());
    }
    if (training_rmse > config_.bootstrap.max_rmse_m)
    {
        std::ostringstream detail;
        detail << "window-scale training refinement exceeds fit limit: RMSE="
               << training_rmse << "m, training factors initial/final="
               << initial_training_factor_count << "/" << training_constraints.size()
               << ", refits=" << training_refit_count
               << "; held-outs unevaluated; live graph unchanged";
        return reject(detail.str());
    }
    audit_factor_residuals(proposal_nodes, training_constraints, "training");

    std::vector<size_t> validation_inliers;
    double validation_all_rmse = 0.0;
    double validation_rmse = 0.0;
    double validation_chi2 = 0.0;
    const bool evaluated = evaluate(proposal_nodes, validation_indices,
        &validation_inliers, &validation_all_rmse, &validation_rmse, &validation_chi2);
    const bool independent_support = evaluated &&
        training_inliers.size() >= minimum_samples &&
        validation_inliers.size() >= minimum_samples &&
        support_baseline(training_inliers) >= minimum_baseline &&
        support_baseline(validation_inliers) >= minimum_baseline &&
        training_rmse <= config_.bootstrap.max_rmse_m &&
        validation_rmse <= config_.bootstrap.max_rmse_m &&
        validation_all_rmse <= config_.bootstrap.max_rmse_m &&
        std::find(validation_inliers.begin(), validation_inliers.end(),
                  current_index) != validation_inliers.end();
    std::ostringstream validation_detail;
    validation_detail << "window-scale pre-refit held-out validation "
        << validation_inliers.size() << "/" << validation_indices.size()
        << ", RMSE all/inlier=" << std::fixed << std::setprecision(3)
        << validation_all_rmse << "/" << validation_rmse
        << "m, mean chi2=" << validation_chi2 << ", training="
        << training_inliers.size() << "/" << training_indices.size()
        << ", RMSE=" << training_rmse << "m"
        << ", training factors initial/final=" << initial_training_factor_count
        << "/" << training_constraints.size()
        << ", training refits=" << training_refit_count;
    if (!independent_support)
        return reject(validation_detail.str() +
                      "; not independently supported; live graph unchanged");

    std::vector<AbsoluteConstraint> final_constraints = absolute_constraints_;
    for (size_t index : training_inliers) add_candidate(index, &final_constraints);
    for (size_t index : validation_inliers) add_candidate(index, &final_constraints);
    std::deque<GraphNode> final_nodes = proposal_nodes;
    if (!pose_graph_.solve(&final_nodes, final_constraints,
                          marginalization_prior_,
                          PoseGraphOptimizationMode::kLocalScale))
        return reject(validation_detail.str() + "; final joint graph solve failed");
    audit_factor_residuals(final_nodes, final_constraints, "joint_refit");

    for (const GraphNode& node : final_nodes)
    {
        const double scale = std::exp(node.global_pose[3]);
        if (!std::all_of(node.global_pose.begin(), node.global_pose.end(),
                         [](double value) { return std::isfinite(value); }) ||
            !std::isfinite(scale) ||
            scale < config_.pose_graph.vio_translation_scale_min ||
            scale > config_.pose_graph.vio_translation_scale_max)
            return reject(validation_detail.str() + "; invalid optimized graph state");
    }
    double old_translation_error = 0.0;
    double old_yaw_error = 0.0;
    double new_translation_error = 0.0;
    double new_yaw_error = 0.0;
    const double old_continuity = graphContinuityScoreLocked(
        graph_nodes_, &old_translation_error, &old_yaw_error);
    const double new_continuity = graphContinuityScoreLocked(
        final_nodes, &new_translation_error, &new_yaw_error);
    if (!std::isfinite(new_continuity) ||
        new_continuity > std::max(1.0, old_continuity + 0.10))
        return reject(validation_detail.str() + "; local-motion continuity budget exceeded");
    std::vector<size_t> supported_indices = training_inliers;
    supported_indices.insert(supported_indices.end(),
                             validation_inliers.begin(), validation_inliers.end());
    std::vector<size_t> final_inliers;
    double final_all_rmse = 0.0;
    double final_rmse = 0.0;
    double final_chi2 = 0.0;
    if (!evaluate(final_nodes, supported_indices, &final_inliers,
                  &final_all_rmse, &final_rmse, &final_chi2) ||
        final_inliers.size() < 2 * minimum_samples ||
        std::find(final_inliers.begin(), final_inliers.end(),
                  current_index) == final_inliers.end())
        return reject(validation_detail.str() + "; final graph lost validated support");

    // Refitting restores retained history factors excluded from training.
    // They may move the solution away from otherwise valid held-out evidence;
    // plentiful training inliers must not hide that loss in a pooled count.
    std::vector<size_t> final_training_inliers;
    std::vector<size_t> final_validation_inliers;
    double final_training_all_rmse = 0.0;
    double final_training_rmse = 0.0;
    double final_training_chi2 = 0.0;
    double final_validation_all_rmse = 0.0;
    double final_validation_rmse = 0.0;
    double final_validation_chi2 = 0.0;
    const bool final_evaluated = evaluate(final_nodes, training_inliers,
        &final_training_inliers, &final_training_all_rmse,
        &final_training_rmse, &final_training_chi2) &&
        evaluate(final_nodes, validation_indices, &final_validation_inliers,
                 &final_validation_all_rmse, &final_validation_rmse,
                 &final_validation_chi2);
    const bool final_independent_support = final_evaluated &&
        final_training_inliers.size() >= minimum_samples &&
        final_validation_inliers.size() >= minimum_samples &&
        support_baseline(final_training_inliers) >= minimum_baseline &&
        support_baseline(final_validation_inliers) >= minimum_baseline &&
        final_training_rmse <= config_.bootstrap.max_rmse_m &&
        final_validation_rmse <= config_.bootstrap.max_rmse_m &&
        final_validation_all_rmse <= config_.bootstrap.max_rmse_m &&
        std::find(final_validation_inliers.begin(), final_validation_inliers.end(),
                  current_index) != final_validation_inliers.end();
    validation_detail << "; post-refit held-out validation "
        << final_validation_inliers.size() << "/" << validation_indices.size()
        << ", RMSE all/inlier=" << final_validation_all_rmse
        << "/" << final_validation_rmse << "m, training="
        << final_training_inliers.size() << "/" << training_inliers.size()
        << ", RMSE=" << final_training_rmse << "m";
    if (!final_independent_support)
        return reject(validation_detail.str() +
            "; final graph lost independently validated support; live graph unchanged");

    double maximum_history_correction = 0.0;
    double maximum_evidence_residual = 0.0;
    for (size_t index = 0; index < graph_nodes_.size(); ++index)
        maximum_history_correction = std::max(maximum_history_correction,
            (Eigen::Vector2d(final_nodes[index].global_pose[0],
                             final_nodes[index].global_pose[1]) -
             Eigen::Vector2d(graph_nodes_[index].global_pose[0],
                             graph_nodes_[index].global_pose[1])).norm());
    for (size_t index : supported_indices)
    {
        const Observation& candidate = candidates[index].observation;
        size_t graph_index = 0;
        findGraphNodeLocked(candidate.stamp, &graph_index);
        const GraphNode& node = graph_nodes_[graph_index];
        maximum_evidence_residual = std::max(maximum_evidence_residual,
            (candidate.map_position_en -
             (Eigen::Vector2d(node.global_pose[0], node.global_pose[1]) +
              loose_vpr_common::rotationMatrix2d(node.global_pose[2]) *
                  candidate.camera_offset_body_heading)).norm());
    }
    const double evidence_extent = support_baseline(supported_indices);
    const double maximum_allowed_correction = std::max(
        2.0 * config_.measurement.physical_residual_gate_m,
        maximum_evidence_residual + evidence_extent + 4.0 * final_rmse);
    if (!std::isfinite(maximum_history_correction) ||
        maximum_history_correction > maximum_allowed_correction)
        return reject(validation_detail.str() + "; evidence-scaled history correction budget exceeded");

    size_t history_outliers_before = 0;
    size_t history_outliers_after = 0;
    const auto history_outliers = [this](const std::deque<GraphNode>& nodes) {
        size_t count = 0;
        for (const AbsoluteConstraint& constraint : absolute_constraints_)
        {
            if (constraint.node_index >= nodes.size()) continue;
            const GraphNode& node = nodes[constraint.node_index];
            const Eigen::Vector2d camera =
                Eigen::Vector2d(node.global_pose[0], node.global_pose[1]) +
                loose_vpr_common::rotationMatrix2d(node.global_pose[2]) *
                    constraint.camera_offset_body_heading;
            if ((camera - constraint.map_position_en).norm() >
                config_.bootstrap.ransac_threshold_m) ++count;
        }
        return count;
    };
    history_outliers_before = history_outliers(graph_nodes_);
    history_outliers_after = history_outliers(final_nodes);

    // No live estimator state is written above this point. Commit once, after
    // independent validation, joint refitting, and all numerical checks.
    const size_t retained_history_factor_count = absolute_constraints_.size();
    graph_nodes_.swap(final_nodes);
    absolute_constraints_.swap(final_constraints);
    alignment_ = alignmentFromGlobalPoseLocked(
        graph_nodes_.back().odometry, graph_nodes_.back().global_pose);
    ++pose_graph_generation_;
    optimization_requested_ = false;
    optimization_request_nonlocal_commit_validated_ = false;
    last_measurement_stamp_ = observation.stamp;
    last_absolute_constraint_stamp_ = observation.stamp;
    size_t latest_node = 0;
    findGraphNodeLocked(observation.stamp, &latest_node);
    last_absolute_constraint_distance_m_ = graph_nodes_[latest_node].cumulative_distance_m;
    for (size_t index : final_inliers)
    {
        const Observation& accepted = candidates[index].observation;
        last_tile_constraint_stamp_[accepted.tile_id] = accepted.stamp;
        last_tile_constraint_camera_position_v_[accepted.tile_id] = accepted.camera_position_v;
    }
    recovery_hint_observations_.clear();
    window_recovery_candidates_.clear();
    window_recovery_first_stamp_ = ros::Time(0);
    global_probe_active_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearGlobalProbeHypothesisLocked();
    clearTrackingHealthMonitorLocked();
    tracking_health_monitor_armed_ = true;
    global_recovery_required_ = false;
    recovery_scale_required_ = false;
    recovery_output_convergence_active_ = true;
    initialization_window_scale_active_ = false;
    routine_pose_graph_optimization_mode_ = routinePoseGraphMode(config_.pose_graph);
    consecutive_matcher_failures_ = 0;
    clearInnovationRejectionEvidenceLocked();
    updateRecoverySearchReferenceLocked(
        observation, graph_nodes_[latest_node], true);
    rebuildInternalPathLocked();
    if (alignment_snapshot) *alignment_snapshot = alignment_;
    std::ostringstream detail;
    detail << validation_detail.str()
           << "; accepted unified per-node-scale recovery: final graph-fit RMSE="
           << final_all_rmse << "m, factors=" << final_inliers.size()
           << ", history factors retained=" << retained_history_factor_count
           << ", history residual outliers before/after="
           << history_outliers_before << "/" << history_outliers_after
           << ", max history correction=" << maximum_history_correction
           << "m, continuity=" << old_continuity << "->" << new_continuity
           << ", terminal scale=" << std::exp(graph_nodes_.back().global_pose[3])
           << "; no common-scale terminal prior";
    if (event_detail) *event_detail = detail.str();
    ROS_WARN("[LooseVprFusion] %s", detail.str().c_str());
    return true;
}

bool LooseVprFusion::tryConsistentRelocalizationLocked(
    const Observation& observation, Alignment* alignment_snapshot,
    std::string* event_detail)
{
    // Recovery always uses the same node-scale graph, including the normal
    // tracking ablation that freezes scales only during routine solves.
    return tryWindowScaleRelocalizationLocked(
        observation, alignment_snapshot, event_detail);
}

}  // namespace loose_vpr_fusion
