#include "loose_vpr_fusion.h"
#include "loose_vpr_fusion/fusion_pair_scale.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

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
    const rclcpp::Time& stamp, const std::string& reason,
    uint64_t query_id, const std::string& tile_id,
    bool require_scale)
{
    if (!initialized_ || global_recovery_required_) return false;
    std::deque<LocalRecoveryObservation> probe_local_observations;
    if (global_probe_active_ && global_probe_tracking_hypothesis_valid_)
        probe_local_observations = global_probe_confirming_observations_;
    else if (global_probe_active_)
        probe_local_observations = global_probe_local_observations_;
    global_probe_active_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearTrackingScaleGlobalConfirmationLocked();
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
    resetTrackingScaleProposalLocked("", false);
    clearTrackingScaleCommitLocked();
    publishStatusLocked(stamp,
        vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_RECOVERY_REQUESTED,
        reason, query_id, tile_id);
    FUSION_WARN("[LooseVprFusion] request independent global VPR recovery: %s", reason.c_str());
    return true;
}

bool LooseVprFusion::startGlobalProbeLocked(
    const rclcpp::Time& stamp,
    const LocalRecoverySolution* tracking_hypothesis)
{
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
    clearTrackingScaleGlobalConfirmationLocked();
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
        vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_STARTED,
        detail.str(), 0, "");
    FUSION_WARN("[LooseVprFusion] %s", detail.str().c_str());
    return true;
}

void LooseVprFusion::cancelGlobalProbeLocked(
    const rclcpp::Time& stamp, const std::string& reason,
    bool keep_tracking_health_armed)
{
    if (!global_probe_active_) return;
    global_probe_active_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearTrackingScaleGlobalConfirmationLocked();
    clearGlobalProbeHypothesisLocked();
    clearTrackingHealthMonitorLocked();
    tracking_health_monitor_armed_ = keep_tracking_health_armed;
    recovery_hint_observations_.clear();
    publishStatusLocked(
        stamp,
        vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_CANCELLED,
        reason, 0, "");
    FUSION_INFO("[LooseVprFusion] cancel global probe: %s", reason.c_str());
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

void LooseVprFusion::updateRecoveryHealthLocked(const rclcpp::Time& stamp)
{
    if (!initialized_ || graph_nodes_.empty()) return;

    // Recovery is deliberately sticky. Once prediction-based tracking is
    // declared unhealthy, only an independently validated global
    // relocalization (or a new VIO epoch) may restore it. Timing out into
    // the same prediction loop recreates a self-consistent wrong map lock.
    if (global_recovery_required_) return;

    if (last_absolute_constraint_stamp_.nanoseconds() == 0) return;
    const double elapsed = std::max(0.0, (stamp - last_absolute_constraint_stamp_).seconds());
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

double LooseVprFusion::propagatedScaleBeliefVarianceLocked(const rclcpp::Time& stamp) const
{
    const double initial_variance =
        config_.pose_graph.vio_initial_log_scale_sigma * config_.pose_graph.vio_initial_log_scale_sigma;
    if (!scale_belief_valid_ || !std::isfinite(scale_belief_log_variance_) ||
        scale_belief_log_variance_ <= 0.0 || scale_belief_stamp_.nanoseconds() == 0)
    {
        return initial_variance;
    }
    const double elapsed = std::max(0.0, (stamp - scale_belief_stamp_).seconds());
    return scale_belief_log_variance_ +
        std::pow(config_.pose_graph.vio_log_scale_random_walk_per_sqrt_s, 2.0) * elapsed;
}

double LooseVprFusion::globalScaleReferenceLocked() const
{
    if (config_.pose_graph.window_scale_optimization_enabled &&
        !graph_nodes_.empty())
        return std::exp(graph_nodes_.back().global_pose[3]);
    if (scale_belief_valid_ && std::isfinite(scale_belief_log_mean_))
    {
        const double scale = std::exp(scale_belief_log_mean_);
        if (std::isfinite(scale) &&
            scale >= config_.pose_graph.vio_translation_scale_min &&
            scale <= config_.pose_graph.vio_translation_scale_max)
        {
            return scale;
        }
    }
    if (tracking_scale_global_anchor_valid_ &&
        std::isfinite(tracking_scale_global_anchor_scale_) &&
        tracking_scale_global_anchor_scale_ >=
            config_.pose_graph.vio_translation_scale_min &&
        tracking_scale_global_anchor_scale_ <=
            config_.pose_graph.vio_translation_scale_max)
    {
        return tracking_scale_global_anchor_scale_;
    }
    if (!graph_nodes_.empty())
        return std::exp(graph_nodes_.back().global_pose[3]);
    return 1.0;
}

void LooseVprFusion::updateLocalPropagationScaleLocked(
    const TrackingScaleLocalShadowDiagnostic& diagnostic,
    const Observation& observation)
{
    if (!config_.pose_graph.local_scale_propagation_enabled ||
        config_.pose_graph.window_scale_optimization_enabled ||
        !diagnostic.valid || diagnostic.query_id != observation.query_id ||
        diagnostic.stamp != observation.stamp ||
        !std::isfinite(diagnostic.scale) ||
        diagnostic.scale < config_.pose_graph.vio_translation_scale_min ||
        diagnostic.scale > config_.pose_graph.vio_translation_scale_max ||
        !std::isfinite(diagnostic.posterior_sigma) ||
        diagnostic.posterior_sigma <= 0.0 || observation.stamp.nanoseconds() == 0)
    {
        return;
    }

    const double log_scale = std::log(diagnostic.scale);
    const double log_sigma = diagnostic.posterior_sigma / diagnostic.scale;
    if (!std::isfinite(log_scale) || !std::isfinite(log_sigma) ||
        log_sigma <= 0.0)
    {
        return;
    }

    // During normal tracking the shadow is a causal predictor, not a reason
    // to rewrite the already published fixed-lag graph.  Follow a changing
    // VIO scale with a bounded log-scale slew.  A large jump is therefore
    // spread over several future VIO edges instead of causing a disruptive
    // retrospective rebuild.  Recovery retains the stronger reset path,
    // because it has an independently validated change point and is allowed
    // to repair the active window.
    const bool recovery_scale_transition =
        global_recovery_required_ || recovery_scale_required_;
    const double latest_residual_gate = std::max(
        8.0, 3.0 * diagnostic.rmse_m + 5.0);
    const bool latest_observation_usable =
        diagnostic.latest_observation_inlier ||
        (recovery_scale_transition &&
         std::isfinite(diagnostic.baseline_m) &&
         diagnostic.latest_observation_residual_m <=
             std::max(20.0, 0.5 * diagnostic.baseline_m));
    if (diagnostic.sample_count <
            static_cast<size_t>(config_.bootstrap.min_samples) ||
        diagnostic.unique_tile_count <
            static_cast<size_t>(config_.bootstrap.min_unique_tiles) ||
        !std::isfinite(diagnostic.rmse_m) ||
        diagnostic.rmse_m > config_.bootstrap.max_rmse_m ||
        !latest_observation_usable ||
        !std::isfinite(diagnostic.latest_observation_residual_m) ||
        (!recovery_scale_transition &&
         diagnostic.latest_observation_residual_m > latest_residual_gate))
    {
        return;
    }

    if (config_.pose_graph.se2_only_graph_enabled &&
        local_propagation_scale_valid_ && recovery_scale_transition &&
        std::abs(log_scale - local_propagation_log_scale_) >
            config_.pose_graph.se2_only_max_propagation_log_scale_step)
    {
        if (resetPropagationScaleFromValidatedShadowLocked(
                diagnostic, observation))
        {
            return;
        }
        FUSION_WARN_THROTTLE(
            5.0,
            "[LooseVprFusion] retain propagation scale %.4f after validated shadow reset failed",
            std::exp(local_propagation_log_scale_));
        return;
    }

    double applied_log_scale = log_scale;
    if (local_propagation_scale_valid_ &&
        config_.pose_graph.se2_only_graph_enabled &&
        !recovery_scale_transition)
    {
        const double max_step =
            config_.pose_graph.se2_only_max_propagation_log_scale_step;
        const double delta = log_scale - local_propagation_log_scale_;
        if (std::isfinite(delta) && std::abs(delta) > max_step)
        {
            applied_log_scale = local_propagation_log_scale_ +
                std::copysign(max_step, delta);
            FUSION_INFO_THROTTLE(
                5.0,
                "[LooseVprFusion] slew local propagation scale %.4f -> %.4f (shadow %.4f)",
                std::exp(local_propagation_log_scale_),
                std::exp(applied_log_scale), diagnostic.scale);
        }
    }

    // The rolling solution has passed multi-sample, multi-tile, baseline and
    // RMSE checks. Store the bounded result as a causal scale for future
    // edges; do not rewrite past states or update the long-baseline belief.
    local_propagation_scale_valid_ = true;
    local_propagation_log_scale_ = applied_log_scale;
    local_propagation_log_scale_variance_ = log_sigma * log_sigma;
    local_propagation_scale_stamp_ = observation.stamp;
    local_propagation_scale_query_id_ = observation.query_id;
}

bool LooseVprFusion::resetPropagationScaleFromValidatedShadowLocked(
    const TrackingScaleLocalShadowDiagnostic& diagnostic,
    const Observation& observation)
{
    if (!diagnostic.valid || diagnostic.query_id != observation.query_id ||
        diagnostic.stamp != observation.stamp || graph_nodes_.size() < 2 ||
        diagnostic.sample_count <
            static_cast<size_t>(config_.bootstrap.min_samples) ||
        diagnostic.unique_tile_count <
            static_cast<size_t>(config_.bootstrap.min_unique_tiles) ||
        !std::isfinite(diagnostic.scale) || diagnostic.scale <= 0.0 ||
        !std::isfinite(diagnostic.posterior_sigma) ||
        diagnostic.posterior_sigma <= 0.0 ||
        !std::isfinite(diagnostic.baseline_m) ||
        diagnostic.baseline_m < runtimeScaleBaselineM(config_) ||
        !std::isfinite(diagnostic.rmse_m) ||
        diagnostic.rmse_m > config_.bootstrap.max_rmse_m ||
        !std::isfinite(diagnostic.latest_observation_residual_m) ||
        diagnostic.latest_observation_residual_m >
            std::max(8.0, 3.0 * diagnostic.rmse_m + 5.0))
    {
        return false;
    }

    // During recovery the active propagation scale is precisely the model
    // being disproved.  Requiring the newest observation to be an inlier under
    // that stale model makes a valid shadow scale impossible to install: the
    // measurement is rejected because of the old scale, then the scale reset
    // is rejected because the measurement was rejected.  The shadow fit is
    // already an independent multi-sample/multi-tile estimate, so in recovery
    // accept a newest sample that is physically plausible relative to the
    // fitted baseline.  Outside recovery retain the stricter newest-inlier
    // requirement.
    if (!diagnostic.latest_observation_inlier)
    {
        const bool recovery_scale_transition =
            global_recovery_required_ || recovery_scale_required_;
        const double recovery_residual_gate = std::max(
            20.0, 0.5 * diagnostic.baseline_m);
        if (!recovery_scale_transition ||
            diagnostic.latest_observation_residual_m >
                recovery_residual_gate)
        {
            return false;
        }
    }

    const double old_scale = local_propagation_scale_valid_ ?
        std::exp(local_propagation_log_scale_) :
        std::exp(graph_nodes_.back().global_pose[3]);
    const double new_scale = diagnostic.scale;
    if (!std::isfinite(old_scale) || old_scale <= 0.0 ||
        !std::isfinite(new_scale) || new_scale <= 0.0)
        return false;

    const std::deque<GraphNode> backup = graph_nodes_;
    const Alignment alignment_backup = alignment_;
    graph_nodes_.front().global_pose[3] = std::log(new_scale);
    graph_nodes_.front().incoming_translation_m.setZero();
    graph_nodes_.front().incoming_edge_valid = false;
    graph_nodes_.front().cumulative_distance_m = 0.0;

    for (size_t index = 1; index < graph_nodes_.size(); ++index)
    {
        GraphNode& previous = graph_nodes_[index - 1];
        GraphNode& current = graph_nodes_[index];
        const double previous_vio_yaw =
            loose_vpr_common::quaternionYawRadians(
                previous.odometry.orientation_vb);
        const double current_vio_yaw =
            loose_vpr_common::quaternionYawRadians(
                current.odometry.orientation_vb);
        const Eigen::Vector2d relative_translation_vio =
            loose_vpr_common::rotationMatrix2d(-previous_vio_yaw) *
            (current.odometry.position_v -
             previous.odometry.position_v).head<2>();
        const Eigen::Vector2d metric_delta_en = new_scale *
            loose_vpr_common::rotationMatrix2d(previous.global_pose[2]) *
            relative_translation_vio;
        if (!metric_delta_en.allFinite())
        {
            graph_nodes_ = backup;
            alignment_ = alignment_backup;
            return false;
        }
        current.global_pose[0] = previous.global_pose[0] + metric_delta_en.x();
        current.global_pose[1] = previous.global_pose[1] + metric_delta_en.y();
        current.global_pose[2] = loose_vpr_common::normalizeAngleRadians(
            previous.global_pose[2] +
            loose_vpr_common::normalizeAngleRadians(
                current_vio_yaw - previous_vio_yaw));
        current.global_pose[3] = std::log(new_scale);
        current.incoming_translation_m =
            loose_vpr_common::rotationMatrix2d(-previous.global_pose[2]) *
            metric_delta_en;
        current.incoming_edge_valid = true;
        current.cumulative_distance_m =
            previous.cumulative_distance_m + metric_delta_en.norm();
    }

    if (!Eigen::Vector2d(graph_nodes_.back().global_pose[0],
                        graph_nodes_.back().global_pose[1]).allFinite())
    {
        graph_nodes_ = backup;
        alignment_ = alignment_backup;
        return false;
    }

    local_propagation_scale_valid_ = true;
    local_propagation_log_scale_ = std::log(new_scale);
    local_propagation_log_scale_variance_ = std::pow(
        diagnostic.posterior_sigma / new_scale, 2.0);
    local_propagation_scale_stamp_ = observation.stamp;
    local_propagation_scale_query_id_ = observation.query_id;
    updateScaleBeliefLocked(
        std::log(new_scale), local_propagation_log_scale_variance_,
        observation.stamp);
    tracking_scale_global_anchor_valid_ = true;
    tracking_scale_global_anchor_scale_ = new_scale;
    alignment_ = alignmentFromGlobalPoseLocked(
        graph_nodes_.back().odometry, graph_nodes_.back().global_pose);
    rebuildInternalPathLocked();
    ++pose_graph_generation_;
    optimization_requested_ = !absolute_constraints_.empty();
    optimization_request_nonlocal_commit_validated_ = false;
    if (optimization_requested_)
        optimization_condition_.notify_one();

    FUSION_WARN(
        "[LooseVprFusion] reset validated SE(2)-only propagation scale %.4f->%.4f using %zu samples, %zu tiles, baseline %.2fm, RMSE %.2fm; rebuilt %zu nodes",
        old_scale, new_scale, diagnostic.sample_count,
        diagnostic.unique_tile_count, diagnostic.baseline_m,
        diagnostic.rmse_m, graph_nodes_.size());
    return true;
}

void LooseVprFusion::updateScaleBeliefLocked(double log_scale, double log_scale_variance,
                             const rclcpp::Time& stamp)
{
    if (!std::isfinite(log_scale) || !std::isfinite(log_scale_variance) ||
        log_scale_variance <= 0.0 || stamp.nanoseconds() == 0)
    {
        return;
    }
    scale_belief_valid_ = true;
    scale_belief_log_mean_ = log_scale;
    scale_belief_log_variance_ = log_scale_variance;
    scale_belief_stamp_ = stamp;
    tracking_scale_change_evidence_.clear();
    local_scale_jump_evidence_.clear();
}

void LooseVprFusion::clearTrackingScaleCommitLocked()
{
    tracking_scale_commit_ = TrackingScaleCommit();
}

void LooseVprFusion::clearTrackingScaleGlobalConfirmationLocked()
{
    tracking_scale_global_confirmation_active_ = false;
    pending_tracking_scale_confirmation_ =
        PendingTrackingScaleConfirmation();
    tracking_scale_global_support_observations_.clear();
    tracking_scale_current_support_observations_.clear();
}

bool LooseVprFusion::stageTrackingScaleGlobalConfirmationLocked(
    const BootstrapSolution& solution,
    const std::deque<Observation>& evidence_observations,
    double proposal_raw_scale, double validation_raw_scale,
    const Observation& trigger_observation,
    std::string* event_detail)
{
    if (!solution.valid || solution.inliers.empty() ||
        !tracking_scale_global_anchor_valid_ ||
        global_recovery_required_ || global_probe_active_)
    {
        return false;
    }

    // A scale confirmation transaction must still be observable in the
    // active fixed-lag graph. Otherwise its evidence can only produce a
    // stale proposal and cannot safely modify the graph.
    std::deque<Observation> active_evidence;
    for (const size_t inlier_index : solution.inliers)
    {
        if (inlier_index >= evidence_observations.size()) continue;
        size_t graph_index = 0;
        if (findGraphNodeLocked(evidence_observations[inlier_index].stamp,
                                &graph_index))
        {
            active_evidence.push_back(evidence_observations[inlier_index]);
        }
    }
    const double active_baseline_m =
        recovery_estimator_.observationBaseline(active_evidence);
    const double required_runtime_scale_baseline_m =
        runtimeScaleBaselineM(config_);
    if (active_evidence.size() <
            static_cast<size_t>(config_.bootstrap.min_samples) ||
        active_baseline_m < required_runtime_scale_baseline_m)
    {
        if (event_detail)
        {
            std::ostringstream detail;
            detail << "discard stale tracking-scale proposal before global "
                   << "confirmation: active support=" << active_evidence.size()
                   << "/" << config_.bootstrap.min_samples
                   << ", baseline=" << std::fixed << std::setprecision(2)
                   << active_baseline_m << "/"
                   << required_runtime_scale_baseline_m << "m";
            *event_detail = detail.str();
        }
        resetTrackingScaleProposalLocked(
            "tracking-scale proposal no longer overlaps the active fixed-lag graph",
            false);
        return false;
    }

    pending_tracking_scale_confirmation_.valid = true;
    pending_tracking_scale_confirmation_.solution = solution;
    pending_tracking_scale_confirmation_.evidence_observations =
        evidence_observations;
    pending_tracking_scale_confirmation_.proposal_raw_scale =
        proposal_raw_scale;
    pending_tracking_scale_confirmation_.validation_raw_scale =
        validation_raw_scale;
    pending_tracking_scale_confirmation_.anchor_scale =
        tracking_scale_global_anchor_scale_;
    pending_tracking_scale_confirmation_.trigger_observation =
        trigger_observation;
    tracking_scale_global_support_observations_.clear();
    tracking_scale_current_support_observations_.clear();
    tracking_scale_global_confirmation_active_ = true;

    global_probe_active_ = true;
    // This dedicated probe entry preserves its prepared scale hypothesis,
    // but must invalidate ordinary work just like startGlobalProbeLocked().
    ++pose_graph_generation_;
    optimization_requested_ = false;
    optimization_request_nonlocal_commit_validated_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearGlobalProbeHypothesisLocked();
    recovery_hint_observations_.clear();
    clearTrackingHealthMonitorLocked();
    resetTrackingScaleProposalLocked("", false);

    const double implied_drift_m =
        std::abs(solution.scale / tracking_scale_global_anchor_scale_ - 1.0) *
        solution.baseline_m;
    std::ostringstream detail;
    detail << "validated predicted-source scale " << std::fixed
           << std::setprecision(4) << tracking_scale_global_anchor_scale_
           << "->" << solution.scale << " implies "
           << std::setprecision(2) << implied_drift_m
           << "m cumulative drift over " << solution.baseline_m
           << "m; freeze the active scale and start a quarantined "
           << "probabilistic global confirmation probe";
    if (event_detail) *event_detail = detail.str();
    publishStatusLocked(
        trigger_observation.stamp,
        vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_STARTED,
        detail.str(), trigger_observation.query_id,
        trigger_observation.tile_id);
    FUSION_WARN("[LooseVprFusion] %s", detail.str().c_str());
    return true;
}

TrackingScaleConfirmationResult
LooseVprFusion::updateTrackingScaleGlobalConfirmationLocked(
    const Observation& observation,
    const Eigen::Vector2d& current_prediction,
    size_t graph_node_index,
    std::string* event_detail)
{
    if (event_detail) event_detail->clear();
    if (!tracking_scale_global_confirmation_active_ ||
        !pending_tracking_scale_confirmation_.valid ||
        graph_node_index >= graph_nodes_.size())
    {
        return TrackingScaleConfirmationResult::kCommitRejected;
    }

    const BootstrapSolution& candidate =
        pending_tracking_scale_confirmation_.solution;
    const Eigen::Vector2d candidate_prediction =
        candidate.scale * loose_vpr_common::rotationMatrix2d(
            candidate.alignment.state(2)) * observation.camera_position_v +
        candidate.alignment.state.head<2>();
    bool correlated_same_tile = false;
    const auto graph_tile = last_tile_constraint_stamp_.find(
        observation.tile_id);
    if (graph_tile != last_tile_constraint_stamp_.end())
    {
        correlated_same_tile =
            std::abs((observation.stamp - graph_tile->second).seconds()) <
            config_.measurement.same_tile_min_interval_sec;
    }
    if (!correlated_same_tile)
    {
        for (auto existing = global_probe_observations_.rbegin();
             existing != global_probe_observations_.rend(); ++existing)
        {
            if (existing->tile_id != observation.tile_id) continue;
            correlated_same_tile =
                std::abs((observation.stamp - existing->stamp).seconds()) <
                config_.measurement.same_tile_min_interval_sec;
            break;
        }
    }
    double covariance_inflation = 1.0;
    if (correlated_same_tile)
    {
        covariance_inflation = sameTileCovarianceInflationLocked(observation);
    }
    const ScaleConfirmationEvidence evidence =
        recovery_estimator_.scaleConfirmationEvidence(
            observation, candidate_prediction, current_prediction,
            covariance_inflation);
    const bool independent_sample = evidence.valid &&
        recovery_estimator_.observationIsSeparated(
            global_probe_observations_, observation);
    if (independent_sample &&
        evidence.vote != ScaleConfirmationVote::kNeither)
    {
        recovery_estimator_.appendObservation(
            &global_probe_observations_, observation);
        pending_tracking_scale_confirmation_.candidate_chi2_sum +=
            evidence.candidate_chi2;
        pending_tracking_scale_confirmation_.current_chi2_sum +=
            evidence.current_chi2;
        ++pending_tracking_scale_confirmation_.likelihood_sample_count;
        if (evidence.vote == ScaleConfirmationVote::kCandidate)
        {
            recovery_estimator_.appendObservation(
                &tracking_scale_global_support_observations_, observation);
        }
        else if (evidence.vote == ScaleConfirmationVote::kCurrent)
        {
            recovery_estimator_.appendObservation(
                &tracking_scale_current_support_observations_, observation);
        }
    }

    if (evidence.valid &&
        evidence.vote == ScaleConfirmationVote::kNeither)
    {
        LocalRecoveryObservation rejected;
        rejected.observation = observation;
        rejected.predicted_camera_position_en = current_prediction;
        recovery_estimator_.appendLocalObservation(
            &global_probe_local_observations_, rejected);
    }

    const bool likelihood_support_sufficient =
        recovery_estimator_.shortValidationEvidenceSufficient(
            global_probe_observations_);
    const ScaleConfirmationVote accumulated_vote =
        recovery_estimator_.accumulatedScaleConfirmationVote(
            pending_tracking_scale_confirmation_.candidate_chi2_sum,
            pending_tracking_scale_confirmation_.current_chi2_sum,
            likelihood_support_sufficient);

    // A global sample can be unable to distinguish the candidate scale from
    // the current scale while still being an excellent absolute-position
    // constraint.  Quarantining those samples starves the graph exactly when
    // the VIO prediction is beginning to drift.  Accept only the conservative
    // case where both hypotheses explain the observation inside the normal
    // physical gate; retain the current scale and add the independent global
    // factor.  Large or contradictory residuals continue through the normal
    // recovery path below.
    const double ambiguous_absolute_residual_m = std::min(
        evidence.candidate_residual_m, evidence.current_residual_m);
    const bool ambiguous_absolute_sample = evidence.valid &&
        evidence.vote == ScaleConfirmationVote::kAmbiguous &&
        std::isfinite(ambiguous_absolute_residual_m) &&
        ambiguous_absolute_residual_m <=
            config_.measurement.physical_residual_gate_m &&
        evidence.candidate_chi2 <=
            config_.measurement.innovation_chi2_gate &&
        evidence.current_chi2 <=
            config_.measurement.innovation_chi2_gate;
    std::ostringstream detail;
    if (ambiguous_absolute_sample)
    {
        absolute_constraints_.push_back({
            graph_node_index, observation.query_id, observation.tile_id,
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
            ObservationRole::kInstantVpr, observation.camera_offset_body_heading,
            observation.map_position_en, observation.covariance_en});
        last_tile_constraint_stamp_[observation.tile_id] = observation.stamp;
        last_tile_constraint_camera_position_v_[observation.tile_id] =
            observation.camera_position_v;
        last_measurement_stamp_ = observation.stamp;
        last_absolute_constraint_stamp_ = observation.stamp;
        last_absolute_constraint_distance_m_ =
            graph_nodes_[graph_node_index].cumulative_distance_m;
        clearInnovationRejectionEvidenceLocked();
        consecutive_matcher_failures_ = 0;
        global_probe_active_ = false;
        global_probe_observations_.clear();
        global_probe_local_observations_.clear();
        clearTrackingScaleGlobalConfirmationLocked();
        clearGlobalProbeHypothesisLocked();
        recovery_hint_observations_.clear();
        clearTrackingHealthMonitorLocked();
        // Independent evidence has resolved this probe. Queue ordinary work
        // only after leaving quarantine, so the phase guard cannot discard it.
        requestPoseGraphOptimizationLocked(
            observation.stamp, observation.query_id, observation.tile_id, true);
        detail << "; ambiguous global sample accepted as an absolute health "
                  "constraint; current scale retained";
        if (event_detail) *event_detail = detail.str();
        return TrackingScaleConfirmationResult::kCurrentRetained;
    }
    LocalRecoverySolution alternative;
    const bool neither_hypothesis_valid =
        evidence.valid &&
        evidence.vote == ScaleConfirmationVote::kNeither &&
        recovery_estimator_.innovationRejectionEvidenceSufficient(
            global_probe_local_observations_, &alternative);

    const auto vote_name = [](ScaleConfirmationVote value) {
        switch (value)
        {
            case ScaleConfirmationVote::kCandidate: return "candidate";
            case ScaleConfirmationVote::kCurrent: return "current";
            case ScaleConfirmationVote::kNeither: return "neither";
            case ScaleConfirmationVote::kAmbiguous: return "ambiguous";
        }
        return "unknown";
    };
    detail << "quarantine scale-confirmation global sample: vote="
           << (evidence.valid ? vote_name(evidence.vote) : "invalid")
           << ", candidate/current residual="
           << std::fixed << std::setprecision(2)
           << evidence.candidate_residual_m << "/"
           << evidence.current_residual_m
           << "m, chi2=" << evidence.candidate_chi2 << "/"
           << evidence.current_chi2
           << ", cumulative current-candidate chi2="
           << pending_tracking_scale_confirmation_.current_chi2_sum -
                  pending_tracking_scale_confirmation_.candidate_chi2_sum
           << "/" << config_.measurement.innovation_chi2_gate
           << " from "
           << pending_tracking_scale_confirmation_.likelihood_sample_count
           << " independent samples"
           << (correlated_same_tile ? " (same-tile covariance inflated)" : "")
           << ", likelihood support="
           << global_probe_observations_.size() << "/"
           << recovery_estimator_.localMinimumSamples() << " over "
           << recovery_estimator_.observationBaseline(
                  global_probe_observations_) << "/"
           << recovery_estimator_.localMinimumBaseline()
           << "m, exclusive candidate votes="
           << tracking_scale_global_support_observations_.size()
           << ", exclusive current votes="
           << tracking_scale_current_support_observations_.size()
           << "; graph and active scale remain unchanged";
    if (accumulated_vote == ScaleConfirmationVote::kCandidate)
    {
        std::string commit_detail;
        const PendingTrackingScaleConfirmation pending =
            pending_tracking_scale_confirmation_;

        // Avoid entering the transactional solver when every candidate
        // inlier has already been marginalized from the fixed-lag graph.
        std::deque<Observation> active_candidate_evidence;
        for (const size_t inlier_index : pending.solution.inliers)
        {
            if (inlier_index >= pending.evidence_observations.size()) continue;
            size_t graph_index = 0;
            if (findGraphNodeLocked(
                    pending.evidence_observations[inlier_index].stamp,
                    &graph_index))
            {
                active_candidate_evidence.push_back(
                    pending.evidence_observations[inlier_index]);
            }
        }
        const double active_candidate_baseline_m =
            recovery_estimator_.observationBaseline(active_candidate_evidence);
        const double required_runtime_scale_baseline_m =
            runtimeScaleBaselineM(config_);
        if (active_candidate_evidence.size() <
                static_cast<size_t>(config_.bootstrap.min_samples) ||
            active_candidate_baseline_m < required_runtime_scale_baseline_m)
        {
            detail << "; candidate discarded as stale: active support="
                   << active_candidate_evidence.size() << "/"
                   << config_.bootstrap.min_samples << ", baseline="
                   << std::fixed << std::setprecision(2)
                   << active_candidate_baseline_m << "/"
                   << required_runtime_scale_baseline_m << "m";
            if (event_detail) *event_detail = detail.str();
            global_probe_active_ = true;
            global_probe_observations_.clear();
            global_probe_local_observations_.clear();
            clearTrackingScaleGlobalConfirmationLocked();
            clearGlobalProbeHypothesisLocked();
            clearTrackingHealthMonitorLocked();
            tracking_health_monitor_armed_ = false;
            recovery_hint_observations_.clear();
            return TrackingScaleConfirmationResult::kCommitRejected;
        }
        if (!commitTrackingScaleSolutionLocked(
                pending.solution, pending.evidence_observations,
                pending.proposal_raw_scale,
                pending.validation_raw_scale,
                pending.trigger_observation, &commit_detail))
        {
            detail << "; independent global evidence supported the candidate, "
                   << "but its fixed-lag transaction was rejected: "
                   << commit_detail;
            if (event_detail) *event_detail = detail.str();
            // The candidate transaction may be stale because its evidence has
            // left the fixed-lag graph. Keep the independent probe alive and
            // discard only this candidate; do not turn an undecided probe into
            // formal recovery through the ordinary health budget.
            global_probe_active_ = true;
            global_probe_observations_.clear();
            global_probe_local_observations_.clear();
            clearTrackingScaleGlobalConfirmationLocked();
            clearGlobalProbeHypothesisLocked();
            clearTrackingHealthMonitorLocked();
            tracking_health_monitor_armed_ = false;
            recovery_hint_observations_.clear();
            detail << "; candidate discarded; independent global probe remains active"
                   << " with the current scale unchanged";
            return TrackingScaleConfirmationResult::kCommitRejected;
        }

        tracking_scale_global_anchor_valid_ = true;
        tracking_scale_global_anchor_scale_ =
            std::exp(graph_nodes_.back().global_pose[3]);
        // A globally confirmed scale supersedes the predicted-only rollback
        // snapshot. Future cumulative changes are measured from this anchor.
        clearTrackingScaleCommitLocked();
        global_probe_active_ = false;
        global_probe_observations_.clear();
        global_probe_local_observations_.clear();
        clearTrackingScaleGlobalConfirmationLocked();
        recovery_hint_observations_.clear();
        clearTrackingHealthMonitorLocked();
        detail << "; independent global evidence confirms and commits the "
               << "candidate scale; " << commit_detail;
        if (event_detail) *event_detail = detail.str();
        return TrackingScaleConfirmationResult::kCandidateCommitted;
    }
    if (accumulated_vote == ScaleConfirmationVote::kCurrent)
    {
        const double rejected_scale = candidate.scale;
        const double retained_scale =
            std::exp(graph_nodes_.back().global_pose[3]);
        global_probe_active_ = false;
        global_probe_observations_.clear();
        global_probe_local_observations_.clear();
        clearTrackingScaleGlobalConfirmationLocked();
        recovery_hint_observations_.clear();
        clearTrackingHealthMonitorLocked();
        detail << "; independent global evidence retains current scale "
               << std::fixed << std::setprecision(4) << retained_scale
               << " and rejects candidate " << rejected_scale;
        if (event_detail) *event_detail = detail.str();
        return TrackingScaleConfirmationResult::kCurrentRetained;
    }
    if (neither_hypothesis_valid)
    {
        detail << "; coherent global evidence contradicts both mappings over "
               << alternative.baseline_m
               << "m and requests formal recovery";
        if (event_detail) *event_detail = detail.str();
        requestGlobalRecoveryLocked(
            observation.stamp, detail.str(), observation.query_id,
            observation.tile_id, false);
        return TrackingScaleConfirmationResult::kRecoveryRequested;
    }

    if (event_detail) *event_detail = detail.str();
    return TrackingScaleConfirmationResult::kCollecting;
}

bool LooseVprFusion::solveTrackingScaleIntervalLocked(
    const std::deque<GraphNode>& graph_backup,
    const std::deque<Observation>& evidence_observations,
    const std::vector<size_t>& evidence_inliers,
    const Observation& latest_observation,
    double* maximum_history_translation_change_m,
    std::string* failure_reason,
    bool optimize_scale_transition,
    double terminal_log_scale,
    double terminal_log_scale_sigma,
    const rclcpp::Time& scale_transition_first_stamp)
{
    const auto reject = [failure_reason](const std::string& reason) {
        if (failure_reason) *failure_reason = reason;
        return false;
    };
    if (graph_nodes_.empty() || graph_nodes_.size() != graph_backup.size() ||
        evidence_inliers.empty() || !maximum_history_translation_change_m)
    {
        return reject("invalid tracking-scale interval transaction input");
    }

    const std::deque<GraphNode> patched_graph = graph_nodes_;
    double old_maximum_translation_error_m = 0.0;
    double old_maximum_yaw_error_deg = 0.0;
    const double old_continuity_score = graphContinuityScoreLocked(
        graph_backup, &old_maximum_translation_error_m,
        &old_maximum_yaw_error_deg);

    double transition_boundary_log_scale =
        std::numeric_limits<double>::quiet_NaN();
    double transition_random_walk_rate =
        std::numeric_limits<double>::quiet_NaN();
    if (optimize_scale_transition)
    {
        if (scale_transition_first_stamp.nanoseconds() == 0 ||
            !std::isfinite(terminal_log_scale) ||
            !std::isfinite(terminal_log_scale_sigma) ||
            terminal_log_scale_sigma <= 0.0)
        {
            return reject("invalid scale-transition prior");
        }
        const auto first_transition_node = std::lower_bound(
            graph_nodes_.begin(), graph_nodes_.end(),
            scale_transition_first_stamp,
            [](const GraphNode& node, const rclcpp::Time& stamp) {
                return node.odometry.stamp < stamp;
            });
        if (first_transition_node == graph_nodes_.begin() ||
            first_transition_node == graph_nodes_.end())
        {
            return reject("scale-transition boundary is outside the active graph");
        }
        const auto boundary = std::prev(first_transition_node);
        transition_boundary_log_scale = boundary->global_pose[3];
        const double duration_sec = std::max(
            1e-3, (graph_nodes_.back().odometry.stamp -
                   boundary->odometry.stamp).seconds());
        // The validated endpoint change should be statistically reachable
        // over this interval without weakening the normal tracking model.
        transition_random_walk_rate = std::max(
            config_.pose_graph.vio_log_scale_random_walk_per_sqrt_s,
            std::abs(terminal_log_scale - transition_boundary_log_scale) /
                std::sqrt(duration_sec));
    }

    const PoseGraphOptimizationMode transaction_mode =
        optimize_scale_transition ?
            PoseGraphOptimizationMode::kScaleTransition :
            PoseGraphOptimizationMode::kTranslationOnly;
    if (!pose_graph_.solve(
            &graph_nodes_, absolute_constraints_, marginalization_prior_,
            transaction_mode, terminal_log_scale,
            terminal_log_scale_sigma, scale_transition_first_stamp,
            transition_random_walk_rate))
    {
        return reject("tracking-scale interval pose graph solve failed");
    }

    double maximum_yaw_change_deg = 0.0;
    double maximum_log_scale_change = 0.0;
    *maximum_history_translation_change_m = 0.0;
    for (size_t index = 0; index < graph_nodes_.size(); ++index)
    {
        if (graph_nodes_[index].odometry.stamp !=
                patched_graph[index].odometry.stamp ||
            graph_nodes_[index].odometry.stamp !=
                graph_backup[index].odometry.stamp)
        {
            return reject("tracking-scale interval graph timestamps changed");
        }
        maximum_yaw_change_deg = std::max(
            maximum_yaw_change_deg,
            std::abs(loose_vpr_common::normalizeAngleRadians(
                graph_nodes_[index].global_pose[2] -
                graph_backup[index].global_pose[2])) *
                180.0 / loose_vpr_common::kPi);
        const double log_scale_change = std::abs(
            graph_nodes_[index].global_pose[3] -
            patched_graph[index].global_pose[3]);
        maximum_log_scale_change = std::max(
            maximum_log_scale_change, log_scale_change);
        if (optimize_scale_transition &&
            graph_nodes_[index].odometry.stamp <
                scale_transition_first_stamp &&
            log_scale_change > 1e-12)
        {
            return reject("scale-transition solve changed pre-transition scale");
        }
        const Eigen::Vector2d old_position(
            graph_backup[index].global_pose[0],
            graph_backup[index].global_pose[1]);
        const Eigen::Vector2d new_position(
            graph_nodes_[index].global_pose[0],
            graph_nodes_[index].global_pose[1]);
        *maximum_history_translation_change_m = std::max(
            *maximum_history_translation_change_m,
            (new_position - old_position).norm());
    }
    if (maximum_yaw_change_deg > 1e-6 ||
        (!optimize_scale_transition && maximum_log_scale_change > 1e-12))
    {
        return reject(
            "translation-only tracking-scale transaction changed frozen yaw or scale");
    }
    if (optimize_scale_transition)
    {
        const double terminal_error = std::abs(
            graph_nodes_.back().global_pose[3] - terminal_log_scale);
        if (!std::isfinite(graph_nodes_.back().global_pose[3]) ||
            terminal_error > 3.0 * terminal_log_scale_sigma)
        {
            return reject("scale-transition endpoint departed from validated prior");
        }
        const double lower_scale = std::min(
            transition_boundary_log_scale, terminal_log_scale) -
            3.0 * terminal_log_scale_sigma;
        const double upper_scale = std::max(
            transition_boundary_log_scale, terminal_log_scale) +
            3.0 * terminal_log_scale_sigma;
        for (const GraphNode& node : graph_nodes_)
        {
            if (node.odometry.stamp < scale_transition_first_stamp) continue;
            if (!std::isfinite(node.global_pose[3]) ||
                node.global_pose[3] < lower_scale ||
                node.global_pose[3] > upper_scale)
            {
                return reject("scale-transition interval overshot validated endpoints");
            }
        }
    }

    double new_maximum_translation_error_m = 0.0;
    double new_maximum_yaw_error_deg = 0.0;
    const double new_continuity_score = graphContinuityScoreLocked(
        graph_nodes_, &new_maximum_translation_error_m,
        &new_maximum_yaw_error_deg);
    if (new_continuity_score > std::max(1.0, old_continuity_score + 0.10))
    {
        return reject("tracking-scale interval transaction exceeded continuity budget");
    }

    size_t active_evidence_count = 0;
    size_t consistent_evidence_count = 0;
    bool latest_observation_consistent = false;
    for (const size_t inlier_index : evidence_inliers)
    {
        if (inlier_index >= evidence_observations.size()) continue;
        const Observation& evidence = evidence_observations[inlier_index];
        size_t graph_index = 0;
        if (!findGraphNodeLocked(evidence.stamp, &graph_index)) continue;
        ++active_evidence_count;
        const GraphNode& node = graph_nodes_[graph_index];
        const Eigen::Vector2d optimized_camera_position =
            Eigen::Vector2d(node.global_pose[0], node.global_pose[1]) +
            loose_vpr_common::rotationMatrix2d(node.global_pose[2]) *
                evidence.camera_offset_body_heading;
        if ((optimized_camera_position - evidence.map_position_en).norm() >
            config_.bootstrap.ransac_threshold_m)
        {
            continue;
        }
        ++consistent_evidence_count;
        if (evidence.query_id == latest_observation.query_id &&
            evidence.stamp == latest_observation.stamp)
        {
            latest_observation_consistent = true;
        }
    }
    if (active_evidence_count <
            static_cast<size_t>(config_.bootstrap.min_samples) ||
        consistent_evidence_count <
            static_cast<size_t>(config_.bootstrap.min_samples) ||
        !latest_observation_consistent)
    {
        std::ostringstream reason;
        reason << "tracking-scale interval post-graph validation kept "
               << consistent_evidence_count << "/" << active_evidence_count
               << " active inliers";
        return reject(reason.str());
    }

    alignment_ = alignmentFromGlobalPoseLocked(
        graph_nodes_.back().odometry, graph_nodes_.back().global_pose);
    rebuildInternalPathLocked();
    if (failure_reason) failure_reason->clear();
    return true;
}

bool LooseVprFusion::tryRollbackTrackingScaleCommitLocked(
    const std::deque<Observation>& observations,
    const BootstrapSolution& evidence,
    std::string* event_detail)
{
    if (!tracking_scale_commit_.valid || graph_nodes_.empty() ||
        evidence.inliers.empty())
    {
        return false;
    }

    // A newer scale commit supersedes this one. Never let an old audit
    // overwrite a later, independently validated state transition.
    const double current_log_scale = graph_nodes_.back().global_pose[3];
    if (!std::isfinite(current_log_scale) ||
        std::abs(current_log_scale -
                 tracking_scale_commit_.committed_log_scale) > 1e-9)
    {
        clearTrackingScaleCommitLocked();
        return false;
    }

    rclcpp::Time latest_stamp{0, 0, RCL_ROS_TIME};
    const Observation* latest_observation = nullptr;
    for (const size_t index : evidence.inliers)
    {
        if (index >= observations.size() ||
            observations[index].stamp <= tracking_scale_commit_.stamp)
        {
            return false;
        }
        for (const Eigen::Vector2d& committed_position :
             tracking_scale_commit_.evidence_camera_positions_v)
        {
            if ((observations[index].camera_position_v -
                 committed_position).norm() <
                config_.bootstrap.min_sample_separation_m)
            {
                return false;
            }
        }
        if (!latest_observation ||
            observations[index].stamp > latest_observation->stamp)
        {
            latest_observation = &observations[index];
        }
        latest_stamp = std::max(latest_stamp, observations[index].stamp);
    }
    if (latest_stamp.nanoseconds() == 0 || !latest_observation ||
        evidence.baseline_m < config_.recovery.max_distance_without_absolute_m ||
        bootstrap_estimator_.uniqueTileCount(observations, &evidence.inliers) <
            static_cast<size_t>(config_.bootstrap.min_unique_tiles))
    {
        return false;
    }

    const double previous_scale =
        std::exp(tracking_scale_commit_.previous_log_scale);
    const double committed_scale =
        std::exp(tracking_scale_commit_.committed_log_scale);
    if (!bootstrap_estimator_.independentScaleEvidenceSupportsRollback(
            evidence, previous_scale, committed_scale))
    {
        return false;
    }

    const double previous_drift_m =
        std::abs(evidence.raw_scale / previous_scale - 1.0) *
        evidence.baseline_m;
    const double committed_drift_m =
        std::abs(evidence.raw_scale / committed_scale - 1.0) *
        evidence.baseline_m;
    const uint64_t committed_query_id = tracking_scale_commit_.query_id;

    double restored_log_scale = tracking_scale_commit_.previous_log_scale;
    double restored_variance =
        config_.pose_graph.vio_initial_log_scale_sigma *
        config_.pose_graph.vio_initial_log_scale_sigma;
    if (tracking_scale_commit_.previous_belief_valid &&
        std::isfinite(tracking_scale_commit_.previous_belief_log_mean) &&
        std::isfinite(tracking_scale_commit_.previous_belief_log_variance) &&
        tracking_scale_commit_.previous_belief_log_variance > 0.0)
    {
        restored_log_scale =
            tracking_scale_commit_.previous_belief_log_mean;
        const double elapsed =
            tracking_scale_commit_.previous_belief_stamp.nanoseconds() == 0 ? 0.0 :
            std::max(0.0,
                (latest_stamp -
                 tracking_scale_commit_.previous_belief_stamp).seconds());
        restored_variance =
            tracking_scale_commit_.previous_belief_log_variance +
            std::pow(
                config_.pose_graph.vio_log_scale_random_walk_per_sqrt_s,
                2.0) * elapsed;
    }

    const std::deque<GraphNode> graph_backup = graph_nodes_;
    const Alignment alignment_backup = alignment_;
    size_t restored_snapshot_count = 0;
    size_t restored_future_count = 0;
    double maximum_history_translation_change_m = 0.0;
    std::string transaction_failure;
    bool interval_rollback_committed = false;
    if (pose_graph_.restoreScaleInterval(
            &graph_nodes_, tracking_scale_commit_.previous_node_scales,
            tracking_scale_commit_.active_first_stamp,
            tracking_scale_commit_.installed_through_stamp,
            restored_log_scale, &restored_snapshot_count,
            &restored_future_count))
    {
        interval_rollback_committed = solveTrackingScaleIntervalLocked(
            graph_backup, observations, evidence.inliers,
            *latest_observation,
            &maximum_history_translation_change_m,
            &transaction_failure);
    }
    else
    {
        transaction_failure =
            "committed scale interval no longer overlaps the active graph";
    }

    if (!interval_rollback_committed)
    {
        // The fixed-lag interval can be partly or fully marginalized before
        // decisive audit evidence arrives. Preserve causal history in that
        // case, but stop propagating the contradicted scale immediately.
        graph_nodes_ = graph_backup;
        alignment_ = alignment_backup;
        graph_nodes_.back().global_pose[3] = restored_log_scale;
        rebuildInternalPathLocked();
        restored_snapshot_count = 0;
        restored_future_count = 0;
    }
    else
    {
        recovery_output_convergence_active_ = true;
    }
    updateScaleBeliefLocked(restored_log_scale,
                            restored_variance, latest_stamp);
    ++pose_graph_generation_;
    optimization_requested_ = false;
    optimization_request_nonlocal_commit_validated_ = false;
    resetTrackingScaleProposalLocked("", false);
    clearTrackingScaleCommitLocked();

    std::ostringstream detail;
    detail << "rolled back tracking scale " << std::fixed
           << std::setprecision(4) << committed_scale << "->"
           << previous_scale
           << " after independent long-baseline contradiction: raw scale="
           << evidence.raw_scale << ", baseline=" << std::setprecision(2)
           << evidence.baseline_m << "m, RMSE=" << evidence.rmse_m
           << "m, committed/previous implied drift="
           << committed_drift_m << "/" << previous_drift_m
           << "m, reverted query=" << committed_query_id;
    if (interval_rollback_committed)
    {
        detail << "; restored active fixed-lag interval nodes="
               << restored_snapshot_count << "+" << restored_future_count
               << ", max internal correction="
               << maximum_history_translation_change_m << "m";
    }
    else
    {
        detail << "; active interval rollback unavailable ("
               << transaction_failure
               << "), restored future scale only";
    }
    if (event_detail) *event_detail = detail.str();
    FUSION_WARN("[LooseVprFusion] %s", detail.str().c_str());
    return true;
}

bool LooseVprFusion::applyTrackingScalePriorLocked(
    const std::deque<Observation>& observations,
    BootstrapSolution* solution,
    bool allow_change_point_prior)
{
    if (!solution || !solution->valid || !scale_belief_valid_ ||
        scale_belief_stamp_.nanoseconds() == 0 || graph_nodes_.empty())
    {
        return false;
    }

    rclcpp::Time latest_stamp{0, 0, RCL_ROS_TIME};
    for (const size_t index : solution->inliers)
    {
        if (index >= observations.size()) return false;
        latest_stamp = std::max(latest_stamp, observations[index].stamp);
    }
    if (latest_stamp.nanoseconds() == 0) return false;

    double prior_variance =
        propagatedScaleBeliefVarianceLocked(latest_stamp);
    if (!std::isfinite(prior_variance) || prior_variance <= 0.0) return false;
    if (allow_change_point_prior &&
        trackingScaleChangePointPriorSupportedLocked(
            *solution, latest_stamp))
    {
        // This is a temporary change-point prior, not a permanent increase of
        // the scale random walk.  The proposal still needs independent
        // validation before it can modify the fixed-lag graph.
        prior_variance = std::max(
            prior_variance,
            config_.pose_graph.vio_initial_log_scale_sigma *
                config_.pose_graph.vio_initial_log_scale_sigma);
    }
    return runtime_scale_estimator_.applyLogScalePrior(
        observations, scale_belief_log_mean_, prior_variance, solution);
}

bool LooseVprFusion::maybeOverrideTrackingScalePriorLocked(
    BootstrapSolution* solution, std::string* reason) const
{
    if (!solution || !solution->valid || !std::isfinite(solution->raw_scale) ||
        solution->raw_scale <= 0.0 || !std::isfinite(solution->scale) ||
        solution->scale <= 0.0 || !std::isfinite(solution->prior_scale) ||
        solution->prior_scale <= 0.0)
        return false;

    const double prior_pull = std::abs(std::log(
        solution->raw_scale / solution->scale));
    const double change_point = std::abs(std::log(
        solution->raw_scale / solution->prior_scale));
    if (!std::isfinite(prior_pull) || !std::isfinite(change_point) ||
        prior_pull < config_.pose_graph.tracking_scale_prior_override_min_log_pull ||
        change_point < config_.pose_graph.local_scale_jump_min_log_change)
        return false;

    const double consistency_limit =
        config_.pose_graph.local_scale_jump_max_raw_posterior_log_gap;
    bool local_evidence_consistent = false;
    if (local_pair_scale_diagnostic_.valid &&
        std::isfinite(local_pair_scale_diagnostic_.median_scale) &&
        local_pair_scale_diagnostic_.median_scale > 0.0)
    {
        local_evidence_consistent = std::abs(std::log(
            solution->raw_scale /
            local_pair_scale_diagnostic_.median_scale)) <= consistency_limit;
    }
    if (tracking_scale_local_shadow_diagnostic_.valid &&
        std::isfinite(tracking_scale_local_shadow_diagnostic_.raw_scale) &&
        tracking_scale_local_shadow_diagnostic_.raw_scale > 0.0)
    {
        local_evidence_consistent = local_evidence_consistent ||
            std::abs(std::log(
                solution->raw_scale /
                tracking_scale_local_shadow_diagnostic_.raw_scale)) <=
                consistency_limit;
    }
    if (!local_evidence_consistent) return false;

    solution->scale = solution->raw_scale;
    solution->log_scale_variance = std::max(
        1e-9, solution->raw_log_scale_variance);
    if (reason)
    {
        std::ostringstream detail;
        detail << "raw tracking scale retained over stale prior: raw="
               << std::fixed << std::setprecision(4) << solution->raw_scale
               << ", posterior pull=" << prior_pull
               << ", prior=" << solution->prior_scale;
        *reason = detail.str();
    }
    return true;
}

bool LooseVprFusion::trackingScaleChangePointPriorSupportedLocked(
    const BootstrapSolution& solution, const rclcpp::Time& latest_stamp,
    std::string* reason) const
{
    constexpr size_t kMinimumPersistentWitnesses = 3;
    constexpr double kSignificanceSigma = 3.0;
    if (graph_nodes_.empty() || tracking_scale_change_evidence_.size() <
            kMinimumPersistentWitnesses ||
        !std::isfinite(solution.raw_scale) || solution.raw_scale <= 0.0 ||
        !std::isfinite(solution.raw_log_scale_variance) ||
        solution.raw_log_scale_variance <= 0.0)
    {
        return false;
    }

    const double active_scale = globalScaleReferenceLocked();
    const double prior_variance = propagatedScaleBeliefVarianceLocked(latest_stamp);
    if (!std::isfinite(active_scale) || active_scale <= 0.0 ||
        !std::isfinite(prior_variance) || prior_variance <= 0.0)
    {
        return false;
    }
    const double candidate_delta = std::log(solution.raw_scale / active_scale);
    const double candidate_sigma = std::sqrt(
        solution.raw_log_scale_variance + prior_variance);
    if (!std::isfinite(candidate_delta) || !std::isfinite(candidate_sigma) ||
        candidate_sigma <= 0.0 ||
        std::abs(candidate_delta) < kSignificanceSigma * candidate_sigma)
    {
        return false;
    }

    const TrackingScaleChangeEvidence& first =
        tracking_scale_change_evidence_.front();
    const TrackingScaleChangeEvidence& last =
        tracking_scale_change_evidence_.back();
    const double direction = candidate_delta > 0.0 ? 1.0 : -1.0;
    std::unordered_set<std::string> tiles;
    double evidence_baseline_m = 0.0;
    for (const TrackingScaleChangeEvidence& evidence :
         tracking_scale_change_evidence_)
    {
        if (evidence.stamp.nanoseconds() == 0 ||
            (latest_stamp - evidence.stamp).seconds() >=
                config_.recovery.max_seconds_without_absolute ||
            !std::isfinite(evidence.raw_scale) || evidence.raw_scale <= 0.0 ||
            !std::isfinite(evidence.raw_log_scale_variance) ||
            evidence.raw_log_scale_variance <= 0.0 ||
            (evidence.raw_scale > active_scale ? 1.0 : -1.0) != direction)
        {
            return false;
        }
        const double pair_delta = std::abs(std::log(
            evidence.raw_scale / solution.raw_scale));
        const double pair_sigma = std::sqrt(
            evidence.raw_log_scale_variance +
            solution.raw_log_scale_variance);
        const double pair_baseline = std::min(
            evidence.baseline_m, solution.baseline_m);
        if (!std::isfinite(pair_delta) || !std::isfinite(pair_sigma) ||
            pair_sigma <= 0.0 || !std::isfinite(pair_baseline) ||
            pair_baseline <= 0.0 || pair_delta > 2.0 * pair_sigma ||
            !bootstrap_estimator_.scaleDifferenceFitsGeometryBudget(
                evidence.raw_scale, solution.raw_scale, pair_baseline))
        {
            return false;
        }
        if (!evidence.tile_id.empty()) tiles.insert(evidence.tile_id);
    }
    evidence_baseline_m = (last.camera_position_v -
                           first.camera_position_v).norm();
    for (const TrackingScaleChangeEvidence& evidence :
         tracking_scale_change_evidence_)
    {
        evidence_baseline_m = std::max(
            evidence_baseline_m,
            (evidence.camera_position_v - first.camera_position_v).norm());
    }
    const double required_witness_baseline_m = std::max(
        config_.bootstrap.min_pair_baseline_m,
        2.0 * config_.bootstrap.min_sample_separation_m);
    if (evidence_baseline_m < required_witness_baseline_m ||
        tiles.size() < 2 ||
        !std::isfinite(solution.baseline_m) ||
        solution.baseline_m < runtimeScaleBaselineM(config_))
    {
        return false;
    }
    if (reason)
    {
        std::ostringstream detail;
        detail << "persistent local scale change-point: witnesses="
               << tracking_scale_change_evidence_.size()
               << ", tiles=" << tiles.size()
               << ", baseline=" << std::fixed << std::setprecision(2)
               << evidence_baseline_m << "m";
        *reason = detail.str();
    }
    return true;
}

bool LooseVprFusion::maybeActivateAdaptiveSim2TrackingLocked(
    const TrackingScaleLocalShadowDiagnostic& diagnostic,
    const Observation& trigger_observation)
{
    if (!config_.pose_graph.adaptive_sim2_tracking_enabled ||
        global_recovery_required_ || global_probe_active_ ||
        graph_nodes_.empty() || !diagnostic.valid ||
        !std::isfinite(diagnostic.scale) || diagnostic.scale <= 0.0 ||
        !std::isfinite(diagnostic.posterior_sigma) ||
        diagnostic.posterior_sigma <= 0.0)
    {
        return false;
    }

    BootstrapSolution candidate;
    candidate.valid = true;
    candidate.raw_scale = diagnostic.raw_scale;
    candidate.raw_log_scale_variance =
        diagnostic.raw_log_scale_sigma * diagnostic.raw_log_scale_sigma;
    candidate.baseline_m = diagnostic.baseline_m;
    if (!std::isfinite(candidate.raw_scale) || candidate.raw_scale <= 0.0 ||
        !std::isfinite(candidate.raw_log_scale_variance) ||
        candidate.raw_log_scale_variance <= 0.0)
    {
        return false;
    }

    std::string reason;
    if (!adaptiveSim2EvidenceSupportedLocked(
            diagnostic, trigger_observation, &reason))
    {
        return false;
    }

    const double log_scale_sigma = diagnostic.posterior_sigma /
        std::max(1e-9, diagnostic.scale);
    if (!std::isfinite(log_scale_sigma) || log_scale_sigma <= 0.0)
        return false;

    const rclcpp::Time evidence_stamp =
        tracking_scale_change_evidence_.empty() ? trigger_observation.stamp :
        tracking_scale_change_evidence_.front().stamp;
    adaptive_sim2_scale_transition_first_stamp_ = std::max(
        graph_nodes_.front().odometry.stamp, evidence_stamp);
    adaptive_sim2_latest_log_scale_prior_ = std::log(diagnostic.scale);
    adaptive_sim2_latest_log_scale_sigma_ = std::max(
        0.03, log_scale_sigma);
    if (adaptive_sim2_tracking_active_)
    {
        return false;
    }
    if (routine_pose_graph_optimization_mode_ !=
            PoseGraphOptimizationMode::kSe2 &&
        routine_pose_graph_optimization_mode_ !=
            PoseGraphOptimizationMode::kSe2FixedEdges)
    {
        return false;
    }
    // In SE(2)-only mode scale evidence remains diagnostic/propagation-only;
    // never promote it to a graph scale-transition state.
    if (config_.pose_graph.se2_only_graph_enabled)
        return false;
    adaptive_sim2_tracking_active_ = true;
    routine_pose_graph_optimization_mode_ =
        PoseGraphOptimizationMode::kScaleTransition;

    std::ostringstream detail;
    detail << "adaptive Sim(2) scale transition activated: " << reason
           << ", transition_first="
           << adaptive_sim2_scale_transition_first_stamp_.seconds()
           << ", terminal_scale=" << std::fixed << std::setprecision(4)
           << diagnostic.scale << ", log_sigma="
           << adaptive_sim2_latest_log_scale_sigma_;
    FUSION_WARN("[LooseVprFusion] %s", detail.str().c_str());
    publishStatusLocked(
        trigger_observation.stamp,
        vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_UPDATE_ACCEPTED,
        detail.str(), trigger_observation.query_id,
        trigger_observation.tile_id);
    requestPoseGraphOptimizationLocked(
        trigger_observation.stamp, trigger_observation.query_id,
        trigger_observation.tile_id, true);
    return true;
}

bool LooseVprFusion::adaptiveSim2EvidenceSupportedLocked(
    const TrackingScaleLocalShadowDiagnostic& diagnostic,
    const Observation& trigger_observation, std::string* reason) const
{
    const size_t minimum_witnesses = static_cast<size_t>(std::max(
        3, config_.pose_graph.adaptive_sim2_min_witnesses));
    if (tracking_scale_change_evidence_.size() < minimum_witnesses ||
        !diagnostic.valid || !std::isfinite(diagnostic.raw_scale) ||
        diagnostic.raw_scale <= 0.0 ||
        !std::isfinite(diagnostic.raw_log_scale_sigma) ||
        diagnostic.raw_log_scale_sigma <= 0.0 ||
        !std::isfinite(diagnostic.baseline_m) ||
        diagnostic.baseline_m < config_.pose_graph.adaptive_sim2_min_baseline_m ||
        !std::isfinite(diagnostic.rmse_m) ||
        diagnostic.rmse_m > config_.bootstrap.max_rmse_m)
    {
        return false;
    }

    const double active_scale = globalScaleReferenceLocked();
    if (!std::isfinite(active_scale) || active_scale <= 0.0)
        return false;
    const double candidate_delta =
        std::log(diagnostic.raw_scale / active_scale);
    const double minimum_delta =
        config_.pose_graph.adaptive_sim2_min_log_scale_change;
    if (!std::isfinite(candidate_delta) ||
        std::abs(candidate_delta) < minimum_delta)
    {
        return false;
    }

    const double direction = candidate_delta > 0.0 ? 1.0 : -1.0;
    std::unordered_set<std::string> tiles;
    const Eigen::Vector2d origin =
        tracking_scale_change_evidence_.front().camera_position_v;
    double evidence_baseline_m = 0.0;
    for (const TrackingScaleChangeEvidence& evidence :
         tracking_scale_change_evidence_)
    {
        if (!std::isfinite(evidence.raw_scale) || evidence.raw_scale <= 0.0 ||
            !std::isfinite(evidence.baseline_m) ||
            evidence.baseline_m < config_.pose_graph.adaptive_sim2_min_baseline_m ||
            !std::isfinite(evidence.rmse_m) ||
            evidence.rmse_m > config_.bootstrap.max_rmse_m ||
            (evidence.raw_scale > active_scale ? 1.0 : -1.0) != direction)
        {
            return false;
        }
        if (!evidence.tile_id.empty()) tiles.insert(evidence.tile_id);
        // camera_position_v is expressed in the unscaled VIO frame, while
        // adaptive_sim2_min_baseline_m is a metric threshold. Convert the
        // witness separation with the witness scale before comparing units.
        // Also retain the local shadow's metric baseline as an independent
        // lower bound when the witness positions are nearly coincident.
        const double witness_separation_m =
            evidence.raw_scale *
            (evidence.camera_position_v - origin).norm();
        evidence_baseline_m = std::max(
            evidence_baseline_m,
            std::max(evidence.baseline_m, witness_separation_m));
    }
    if (tiles.size() < 2 || evidence_baseline_m <
            config_.pose_graph.adaptive_sim2_min_baseline_m)
    {
        return false;
    }

    if (reason)
    {
        std::ostringstream detail;
        detail << "persistent local scale trend: witnesses="
               << tracking_scale_change_evidence_.size()
               << ", tiles=" << tiles.size() << ", baseline="
               << std::fixed << std::setprecision(2) << evidence_baseline_m
               << "m, active/candidate=" << std::setprecision(4)
               << active_scale << "/" << diagnostic.raw_scale
               << ", |dlog|=" << std::setprecision(4)
               << std::abs(candidate_delta);
        *reason = detail.str();
    }
    (void)trigger_observation;
    return true;
}

bool LooseVprFusion::boundedLocalScaleConsensusSupportsGlobalProbeLocked(
    const BootstrapSolution& solution,
    const Observation& trigger_observation,
    double current_scale,
    std::string* reason) const
{
    const TrackingScaleLocalShadowDiagnostic& local =
        tracking_scale_local_shadow_diagnostic_;
    if (!local.valid || local.query_id != trigger_observation.query_id ||
        local.stamp != trigger_observation.stamp ||
        local.sample_count <
            static_cast<size_t>(config_.bootstrap.min_samples) ||
        local.unique_tile_count <
            static_cast<size_t>(config_.bootstrap.min_unique_tiles) ||
        !std::isfinite(local.raw_scale) || local.raw_scale <= 0.0 ||
        !std::isfinite(local.raw_log_scale_sigma) ||
        local.raw_log_scale_sigma <= 0.0 ||
        !std::isfinite(local.baseline_m) ||
        local.baseline_m < runtimeScaleBaselineM(config_) ||
        !std::isfinite(local.rmse_m) ||
        local.rmse_m > config_.bootstrap.max_rmse_m ||
        !std::isfinite(solution.raw_scale) || solution.raw_scale <= 0.0 ||
        !std::isfinite(solution.raw_log_scale_variance) ||
        solution.raw_log_scale_variance <= 0.0 ||
        !std::isfinite(solution.baseline_m) || solution.baseline_m <= 0.0 ||
        !std::isfinite(current_scale) || current_scale <= 0.0)
    {
        return false;
    }

    const double solution_direction =
        std::log(solution.raw_scale / current_scale);
    const double local_direction =
        std::log(local.raw_scale / current_scale);
    if (!std::isfinite(solution_direction) ||
        !std::isfinite(local_direction) ||
        solution_direction == 0.0 || local_direction == 0.0 ||
        (solution_direction > 0.0) != (local_direction > 0.0))
    {
        return false;
    }

    const double pair_delta = std::abs(
        std::log(local.raw_scale / solution.raw_scale));
    const double pair_sigma = std::sqrt(
        local.raw_log_scale_sigma * local.raw_log_scale_sigma +
        solution.raw_log_scale_variance);
    const double common_baseline_m = std::min(
        local.baseline_m, solution.baseline_m);
    if (!std::isfinite(pair_delta) || !std::isfinite(pair_sigma) ||
        pair_sigma <= 0.0 || pair_delta > 2.0 * pair_sigma ||
        !bootstrap_estimator_.scaleDifferenceFitsGeometryBudget(
            local.raw_scale, solution.raw_scale, common_baseline_m))
    {
        return false;
    }

    if (reason)
    {
        std::ostringstream detail;
        detail << "bounded local scale consensus: samples="
               << local.sample_count << ", tiles="
               << local.unique_tile_count << ", baseline="
               << std::fixed << std::setprecision(2) << local.baseline_m
               << "m, RMSE=" << local.rmse_m << "m, raw scale="
               << std::setprecision(4) << local.raw_scale;
        *reason = detail.str();
    }
    return true;
}

void LooseVprFusion::updateTrackingScaleChangeEvidenceLocked(
    const TrackingScaleLocalShadowDiagnostic& diagnostic,
    const Observation& trigger_observation)
{
    if (!diagnostic.valid || !std::isfinite(diagnostic.raw_scale) ||
        diagnostic.raw_scale <= 0.0 ||
        !std::isfinite(diagnostic.raw_log_scale_sigma) ||
        diagnostic.raw_log_scale_sigma <= 0.0 || graph_nodes_.empty())
    {
        return;
    }
    const double active_scale = globalScaleReferenceLocked();
    const double prior_variance = propagatedScaleBeliefVarianceLocked(
        trigger_observation.stamp);
    if (!std::isfinite(active_scale) || active_scale <= 0.0 ||
        !std::isfinite(prior_variance) || prior_variance <= 0.0)
    {
        return;
    }
    const double log_delta = std::log(diagnostic.raw_scale / active_scale);
    const double joint_sigma = std::sqrt(
        diagnostic.raw_log_scale_sigma * diagnostic.raw_log_scale_sigma +
        prior_variance);
    constexpr double kSignificanceSigma = 3.0;
    const bool adaptive_candidate =
        config_.pose_graph.adaptive_sim2_tracking_enabled &&
        std::isfinite(diagnostic.baseline_m) &&
        diagnostic.baseline_m >=
            config_.pose_graph.adaptive_sim2_min_baseline_m &&
        std::isfinite(diagnostic.rmse_m) &&
        diagnostic.rmse_m <= config_.bootstrap.max_rmse_m &&
        diagnostic.unique_tile_count >= 2;
    const double required_delta = adaptive_candidate ?
        config_.pose_graph.adaptive_sim2_min_log_scale_change :
        kSignificanceSigma * joint_sigma;
    if (!std::isfinite(log_delta) || !std::isfinite(joint_sigma) ||
        joint_sigma <= 0.0 || !std::isfinite(required_delta) ||
        std::abs(log_delta) < required_delta)
    {
        if (!tracking_scale_change_evidence_.empty() &&
            (trigger_observation.stamp -
             tracking_scale_change_evidence_.back().stamp).seconds() >=
                config_.recovery.max_seconds_without_absolute)
        {
            tracking_scale_change_evidence_.clear();
        }
        return;
    }

    const double direction = log_delta > 0.0 ? 1.0 : -1.0;
    if (!tracking_scale_change_evidence_.empty())
    {
        TrackingScaleChangeEvidence& previous =
            tracking_scale_change_evidence_.back();
        if ((trigger_observation.stamp - previous.stamp).seconds() >=
                config_.recovery.max_seconds_without_absolute ||
            (previous.raw_scale > active_scale ? 1.0 : -1.0) != direction ||
            !std::isfinite(previous.raw_scale) ||
            !std::isfinite(previous.raw_log_scale_variance) ||
            !bootstrap_estimator_.scaleDifferenceFitsGeometryBudget(
                previous.raw_scale, diagnostic.raw_scale,
                std::min(previous.baseline_m, diagnostic.baseline_m)))
        {
            tracking_scale_change_evidence_.clear();
        }
        else if ((trigger_observation.camera_position_v -
                  previous.camera_position_v).norm() <
                 config_.bootstrap.min_sample_separation_m)
        {
            return;
        }
    }

    TrackingScaleChangeEvidence evidence;
    evidence.stamp = trigger_observation.stamp;
    evidence.camera_position_v = trigger_observation.camera_position_v;
    evidence.tile_id = trigger_observation.tile_id;
    evidence.raw_scale = diagnostic.raw_scale;
    evidence.raw_log_scale_variance =
        diagnostic.raw_log_scale_sigma * diagnostic.raw_log_scale_sigma;
    evidence.baseline_m = diagnostic.baseline_m;
    evidence.rmse_m = diagnostic.rmse_m;
    evidence.unique_tile_count = diagnostic.unique_tile_count;
    tracking_scale_change_evidence_.push_back(evidence);
    constexpr size_t kMaximumChangeEvidence = 8;
    while (tracking_scale_change_evidence_.size() > kMaximumChangeEvidence)
        tracking_scale_change_evidence_.pop_front();
}

void LooseVprFusion::evaluateBoundedTrackingScaleShadowLocked(
    const std::deque<Observation>& observations,
    const BootstrapSolution& source_solution,
    const Observation& trigger_observation)
{
    TrackingScaleLocalShadowDiagnostic diagnostic;
    diagnostic.evaluated = true;
    diagnostic.query_id = trigger_observation.query_id;
    diagnostic.stamp = trigger_observation.stamp;

    std::deque<Observation> ordered_observations = observations;
    std::sort(ordered_observations.begin(), ordered_observations.end(),
              [](const Observation& first, const Observation& second) {
                  if (first.stamp == second.stamp)
                      return first.query_id < second.query_id;
                  return first.stamp < second.stamp;
              });
    ordered_observations.erase(
        std::unique(ordered_observations.begin(), ordered_observations.end(),
                    [](const Observation& first, const Observation& second) {
                        return first.query_id == second.query_id &&
                               first.stamp == second.stamp;
                    }),
        ordered_observations.end());

    const double configured_shadow_baseline_m =
        config_.pose_graph.local_scale_shadow_min_baseline_m;
    const double short_geometry_floor_m = std::max(
        config_.bootstrap.min_pair_baseline_m,
        4.0 * config_.bootstrap.min_sample_separation_m);
    // The local predictor must become observable before the long-baseline
    // bootstrap/recovery budget is reached.  A zero override therefore means
    // the short geometry floor, not the global bootstrap baseline.
    const double required_baseline_m = configured_shadow_baseline_m > 0.0 ?
        std::max(configured_shadow_baseline_m, short_geometry_floor_m) :
        short_geometry_floor_m;
    const double configured_shadow_horizon_m =
        config_.pose_graph.local_scale_shadow_max_path_length_m;
    diagnostic.maximum_path_length_m = configured_shadow_horizon_m > 0.0 ?
        configured_shadow_horizon_m :
        std::max(config_.recovery.max_distance_without_absolute_m,
                 2.0 * required_baseline_m);
    diagnostic.source_baseline_m = source_solution.baseline_m;
    diagnostic.source_path_length_m =
        bootstrap_estimator_.pathLength(ordered_observations);

    std::deque<Observation> local_observations =
        bootstrap_estimator_.recentPathLimitedSubset(
            ordered_observations, diagnostic.maximum_path_length_m);
    diagnostic.sample_count = local_observations.size();
    diagnostic.unique_tile_count =
        bootstrap_estimator_.uniqueTileCount(local_observations);
    diagnostic.path_length_m =
        bootstrap_estimator_.pathLength(local_observations);
    if (local_observations.size() >= 2)
    {
        diagnostic.time_span_sec = std::max(
            0.0, (local_observations.back().stamp -
                  local_observations.front().stamp).seconds());
    }

    BootstrapSolution local_solution =
        runtime_scale_estimator_.solve(local_observations, true);
    if (!local_solution.valid ||
        local_solution.baseline_m < required_baseline_m ||
        !applyTrackingScalePriorLocked(
            local_observations, &local_solution, false) ||
        local_solution.baseline_m < required_baseline_m)
    {
        tracking_scale_local_shadow_diagnostic_ = diagnostic;
        return;
    }
    maybeOverrideTrackingScalePriorLocked(&local_solution);

    diagnostic.valid = true;
    diagnostic.sample_count = local_solution.inliers.size();
    diagnostic.unique_tile_count =
        bootstrap_estimator_.uniqueTileCount(
            local_observations, &local_solution.inliers);
    diagnostic.scale = local_solution.scale;
    diagnostic.raw_scale = local_solution.raw_scale;
    diagnostic.raw_log_scale_sigma =
        std::sqrt(local_solution.raw_log_scale_variance);
    diagnostic.posterior_sigma = local_solution.scale *
        std::sqrt(local_solution.log_scale_variance);
    diagnostic.baseline_m = local_solution.baseline_m;
    diagnostic.rmse_m = local_solution.rmse_m;
    {
        const Eigen::Vector2d fitted_camera_position =
            local_solution.alignment.state.head<2>() +
            local_solution.scale *
                loose_vpr_common::rotationMatrix2d(
                    local_solution.alignment.state(2)) *
                trigger_observation.camera_position_v;
        diagnostic.latest_observation_residual_m =
            (trigger_observation.map_position_en -
             fitted_camera_position).norm();
        diagnostic.latest_observation_inlier =
            std::find(local_solution.inliers.begin(),
                      local_solution.inliers.end(),
                      local_observations.size() - 1) !=
            local_solution.inliers.end();
    }
    if (source_solution.valid && source_solution.raw_scale > 0.0 &&
        local_solution.raw_scale > 0.0)
    {
        const double common_baseline_m = std::min(
            source_solution.baseline_m, local_solution.baseline_m);
        diagnostic.local_vs_source_drift_m = std::abs(std::log(
            local_solution.raw_scale / source_solution.raw_scale)) *
            common_baseline_m;
    }
    tracking_scale_local_shadow_diagnostic_ = diagnostic;
    updateTrackingScaleChangeEvidenceLocked(
        diagnostic, trigger_observation);
    maybeActivateAdaptiveSim2TrackingLocked(
        diagnostic, trigger_observation);
    updateLocalScaleJumpEvidenceLocked(diagnostic, trigger_observation);
    updateLocalPropagationScaleLocked(diagnostic, trigger_observation);
}

bool LooseVprFusion::updateLocalScaleJumpEvidenceLocked(
    const TrackingScaleLocalShadowDiagnostic& diagnostic,
    const Observation& observation)
{
    if (!config_.pose_graph.local_scale_jump_detection_enabled ||
        !diagnostic.valid || graph_nodes_.empty() ||
        !std::isfinite(diagnostic.raw_scale) || diagnostic.raw_scale <= 0.0 ||
        !std::isfinite(diagnostic.scale) || diagnostic.scale <= 0.0 ||
        !std::isfinite(diagnostic.raw_log_scale_sigma) ||
        diagnostic.raw_log_scale_sigma <= 0.0 ||
        !std::isfinite(diagnostic.baseline_m) ||
        diagnostic.baseline_m < config_.pose_graph.local_scale_jump_min_baseline_m ||
        diagnostic.unique_tile_count < 2 ||
        !std::isfinite(diagnostic.rmse_m) ||
        diagnostic.rmse_m > config_.bootstrap.max_rmse_m ||
        // A stale propagation scale can make the current absolute observation
        // look like a 100 m outlier even when the local Sim(2) fit is good.
        // Keep that candidate as scale-jump evidence; the independent tile,
        // RMSE, sigma, witness-count and MAD gates below still protect it
        // from accepting an arbitrary bad map match.
        (!diagnostic.latest_observation_inlier &&
         (!std::isfinite(diagnostic.latest_observation_residual_m) ||
          diagnostic.latest_observation_residual_m >
              std::max(20.0, 0.5 * diagnostic.baseline_m)) &&
         (!std::isfinite(diagnostic.raw_scale) ||
          !std::isfinite(diagnostic.scale) ||
          !std::isfinite(diagnostic.rmse_m) ||
          diagnostic.rmse_m > config_.bootstrap.max_rmse_m ||
          !std::isfinite(diagnostic.raw_log_scale_sigma) ||
          diagnostic.raw_log_scale_sigma > 0.10)) ||
        !observation.camera_position_v.allFinite())
    {
        return false;
    }

    // Compare the shadow candidate with the last globally validated scale,
    // rather than the adjacent-pair predictor. This keeps the diagnostic
    // independent of a single noisy VIO increment.
    const double active_scale = globalScaleReferenceLocked();
    if (!std::isfinite(active_scale) || active_scale <= 0.0)
        return false;

    const double raw_log_delta =
        std::log(diagnostic.raw_scale / active_scale);
    const double posterior_log_delta =
        std::log(diagnostic.scale / active_scale);
    const double raw_posterior_gap =
        std::abs(std::log(diagnostic.raw_scale / diagnostic.scale));
    if (!std::isfinite(raw_log_delta) ||
        !std::isfinite(posterior_log_delta) ||
        !std::isfinite(raw_posterior_gap) ||
        raw_posterior_gap >
            config_.pose_graph.local_scale_jump_max_raw_posterior_log_gap ||
        (std::abs(raw_log_delta) >=
             config_.pose_graph.local_scale_jump_min_log_change &&
         std::abs(posterior_log_delta) >=
             config_.pose_graph.local_scale_jump_min_log_change &&
         (raw_log_delta > 0.0) != (posterior_log_delta > 0.0)))
    {
        local_scale_jump_evidence_.clear();
        return false;
    }
    // The posterior is the only scale that may be propagated.  The raw
    // solve remains a consistency witness and must not independently change
    // the future VIO metric edges.
    const double log_delta = posterior_log_delta;
    if (!std::isfinite(log_delta) ||
        std::abs(log_delta) < config_.pose_graph.local_scale_jump_min_log_change)
    {
        if (!local_scale_jump_evidence_.empty() &&
            (observation.stamp - local_scale_jump_evidence_.back().stamp).seconds() >=
                config_.recovery.max_seconds_without_absolute)
        {
            local_scale_jump_evidence_.clear();
        }
        return false;
    }

    const double direction = log_delta > 0.0 ? 1.0 : -1.0;
    if (!local_scale_jump_evidence_.empty())
    {
        const TrackingScaleChangeEvidence& previous =
            local_scale_jump_evidence_.back();
        if ((observation.stamp - previous.stamp).seconds() >=
                config_.recovery.max_seconds_without_absolute ||
            (previous.raw_scale > active_scale ? 1.0 : -1.0) != direction ||
            (observation.camera_position_v - previous.camera_position_v).norm() <
                config_.recovery.min_sample_separation_m)
        {
            local_scale_jump_evidence_.clear();
        }
    }

    TrackingScaleChangeEvidence evidence;
    evidence.stamp = observation.stamp;
    evidence.camera_position_v = observation.camera_position_v;
    evidence.tile_id = observation.tile_id;
    evidence.raw_scale = diagnostic.scale;
    evidence.raw_log_scale_variance =
        diagnostic.raw_log_scale_sigma * diagnostic.raw_log_scale_sigma;
    evidence.baseline_m = diagnostic.baseline_m;
    evidence.rmse_m = diagnostic.rmse_m;
    evidence.unique_tile_count = diagnostic.unique_tile_count;
    local_scale_jump_evidence_.push_back(evidence);
    while (local_scale_jump_evidence_.size() > 8)
        local_scale_jump_evidence_.pop_front();

    const size_t minimum_witnesses = static_cast<size_t>(std::max(
        3, config_.pose_graph.local_scale_jump_min_witnesses));
    if (local_scale_jump_evidence_.size() < minimum_witnesses)
        return false;

    const Eigen::Vector2d first_camera_position =
        local_scale_jump_evidence_.front().camera_position_v;
    double witness_baseline_m = 0.0;
    for (const TrackingScaleChangeEvidence& item : local_scale_jump_evidence_)
    {
        witness_baseline_m = std::max(
            witness_baseline_m,
            item.raw_scale *
                (item.camera_position_v - first_camera_position).norm());
    }
    if (witness_baseline_m < config_.pose_graph.local_scale_jump_min_baseline_m)
        return false;

    std::vector<double> log_scales;
    log_scales.reserve(local_scale_jump_evidence_.size());
    for (const TrackingScaleChangeEvidence& item : local_scale_jump_evidence_)
        log_scales.push_back(std::log(item.raw_scale));
    std::sort(log_scales.begin(), log_scales.end());
    const double median = log_scales[log_scales.size() / 2];
    std::vector<double> deviations;
    deviations.reserve(log_scales.size());
    for (const double value : log_scales)
        deviations.push_back(std::abs(value - median));
    std::sort(deviations.begin(), deviations.end());
    const double log_mad = deviations[deviations.size() / 2];
    const double candidate_scale = std::exp(median);
    if (!std::isfinite(candidate_scale) ||
        log_mad > config_.pose_graph.local_scale_jump_max_log_mad ||
        std::abs(median - std::log(active_scale)) <
            config_.pose_graph.local_scale_jump_min_log_change)
    {
        return false;
    }

    // A validated jump is a change-point witness, not a request to retrigger
    // the guard on every subsequent sample from the same persistent scale
    // regime. The active graph scale intentionally remains independent, so
    // compare repeated candidates against the last accepted jump hypothesis.
    // A materially different candidate is still allowed to start a new jump.
    if (scale_jump_last_candidate_valid_ &&
        std::isfinite(scale_jump_last_candidate_scale_) &&
        scale_jump_last_candidate_scale_ > 0.0 &&
        std::abs(std::log(candidate_scale /
                          scale_jump_last_candidate_scale_)) <
            config_.pose_graph.local_scale_jump_repeat_log_tolerance)
    {
        local_scale_jump_evidence_.clear();
        return false;
    }

    // This detector is diagnostic evidence only. Normal propagation remains
    // the causal VIO increment scaled by the validated local propagation
    // scale; normal propagation remains the only causal motion path.
    scale_jump_last_candidate_valid_ = true;
    scale_jump_last_candidate_scale_ = candidate_scale;
    local_scale_jump_evidence_.clear();
    FUSION_WARN(
        "[LooseVprFusion] applied validated local scale jump %.4f->%.4f from %zu witnesses (baseline %.2fm, log-MAD %.4f)",
        active_scale, candidate_scale, minimum_witnesses,
        diagnostic.baseline_m, log_mad);
    return true;
}

void LooseVprFusion::updateTrackingScaleLocalShadowLocked(
    const Observation& observation)
{
    if (config_.pose_graph.window_scale_optimization_enabled ||
        !initialized_ ||
        (quality_evidence_diagnostic_.evaluated &&
         !quality_evidence_diagnostic_.geometry_pass))
    {
        return;
    }

    // The joint evidence score contains temporal and prediction context that
    // depends on the currently active scale.  Hard-rejecting a geometrically
    // valid candidate because that context disagrees would create a circular
    // failure mode: stale scale -> weak evidence -> no scale correction.
    // Preserve the candidate for robust local RANSAC and express the weaker
    // confidence only through the same bounded soft inflation used online.
    Observation shadow_observation = observation;
    if (quality_evidence_diagnostic_.evaluated &&
        !quality_evidence_diagnostic_.pass)
    {
        shadow_observation.covariance_en *=
            qualityEvidenceCovarianceInflation(
                quality_evidence_diagnostic_);
    }

    if (!tracking_scale_local_shadow_observations_.empty() &&
        (observation.stamp -
         tracking_scale_local_shadow_observations_.back().stamp).seconds() >=
            config_.recovery.max_seconds_without_absolute)
    {
        tracking_scale_local_shadow_observations_.clear();
    }

    const double configured_shadow_horizon_m =
        config_.pose_graph.local_scale_shadow_max_path_length_m;
    const double maximum_path_length_m = configured_shadow_horizon_m > 0.0 ?
        configured_shadow_horizon_m :
        std::max(config_.recovery.max_distance_without_absolute_m,
                 2.0 * runtimeScaleBaselineM(config_));
    const std::deque<Observation> recent_observations =
        bootstrap_estimator_.recentPathLimitedSubset(
            tracking_scale_local_shadow_observations_,
            maximum_path_length_m);
    if (!recovery_estimator_.observationIsSeparated(
            recent_observations, shadow_observation))
    {
        return;
    }

    if (static_cast<int>(tracking_scale_local_shadow_observations_.size()) >=
        config_.bootstrap.max_samples)
    {
        tracking_scale_local_shadow_observations_.pop_front();
    }
    tracking_scale_local_shadow_observations_.push_back(
        shadow_observation);

    // The full rolling history is diagnostic context only. Solving it on
    // every frame would reintroduce the very long-baseline average being
    // audited and could perturb replay timing. Its geometric baseline is
    // sufficient for comparison with the bounded local solution.
    BootstrapSolution source_diagnostic;
    std::vector<size_t> source_indices(
        tracking_scale_local_shadow_observations_.size());
    for (size_t index = 0; index < source_indices.size(); ++index)
        source_indices[index] = index;
    source_diagnostic.baseline_m = bootstrap_estimator_.baseline(
        tracking_scale_local_shadow_observations_, source_indices);
    evaluateBoundedTrackingScaleShadowLocked(
        tracking_scale_local_shadow_observations_, source_diagnostic,
        shadow_observation);
}

void LooseVprFusion::updateLocalPairScalePredictorLocked(
    const Observation& observation)
{
    const FusionPoseGraphConfig& config = config_.pose_graph;
    local_pair_scale_diagnostic_ = LocalPairScaleDiagnostic();
    local_pair_scale_diagnostic_.evaluated = true;
    local_pair_scale_diagnostic_.query_id = observation.query_id;
    local_pair_scale_diagnostic_.stamp = observation.stamp;
    if (!config.local_pair_scale_prediction_enabled ||
        !config.local_scale_propagation_enabled || !initialized_ ||
        observation.stamp.nanoseconds() == 0 || !observation.camera_position_v.allFinite() ||
        !observation.map_position_en.allFinite())
    {
        return;
    }

    while (!local_pair_scale_observations_.empty() &&
           (observation.stamp - local_pair_scale_observations_.front().stamp).seconds() >=
               config_.recovery.max_seconds_without_absolute)
    {
        local_pair_scale_observations_.pop_front();
    }

    const LocalPairScaleEstimate estimate = estimateLocalPairScale(
        observation, local_pair_scale_observations_, config,
        config_.bootstrap.scale_min, config_.bootstrap.scale_max);

    local_pair_scale_observations_.push_back(observation);
    while (local_pair_scale_observations_.size() >
           static_cast<size_t>(config.local_pair_scale_history_size + 1))
    {
        local_pair_scale_observations_.pop_front();
    }

    local_pair_scale_diagnostic_.sample_count = estimate.sample_count;
    local_pair_scale_diagnostic_.geometric_pair_count =
        estimate.geometric_pair_count;
    local_pair_scale_diagnostic_.covariance_rejected_count =
        estimate.covariance_rejected_count;
    local_pair_scale_diagnostic_.minimum_baseline_sigma =
        estimate.minimum_baseline_sigma;
    local_pair_scale_diagnostic_.median_scale = estimate.weighted_median_scale;
    local_pair_scale_diagnostic_.log_mad = estimate.log_mad;
    if (config.window_scale_optimization_enabled)
    {
        // These pairs reuse the graph's VPR observations. Record a witness,
        // but neither add an independent scale prior nor write graph scales.
        local_pair_scale_diagnostic_.valid = estimate.valid;
        local_pair_scale_diagnostic_.propagated_scale =
            std::exp(graph_nodes_.back().global_pose[3]);
        return;
    }
    if (!estimate.valid)
    {
        return;
    }

    const double median = std::log(estimate.weighted_median_scale);
    const double log_mad = estimate.log_mad;
    const double current_log_scale = local_propagation_scale_valid_ &&
        std::isfinite(local_propagation_log_scale_) ?
        local_propagation_log_scale_ : median;
    double delta = median - current_log_scale;
    if (!std::isfinite(delta)) return;
    const double max_step = config.local_pair_scale_max_step_log;
    delta = std::max(-max_step, std::min(max_step, delta));
    const double updated_log_scale = current_log_scale + delta;
    const double bounded_log_scale = std::max(
        std::log(config_.bootstrap.scale_min),
        std::min(std::log(config_.bootstrap.scale_max),
                 updated_log_scale));
    if (!std::isfinite(bounded_log_scale)) return;

    const bool changed = !local_propagation_scale_valid_ ||
        std::abs(bounded_log_scale - local_propagation_log_scale_) > 1e-6;
    local_propagation_scale_valid_ = true;
    local_propagation_log_scale_ = bounded_log_scale;
    local_propagation_log_scale_variance_ = std::max(1e-6, log_mad * log_mad);
    local_propagation_scale_stamp_ = observation.stamp;
    local_propagation_scale_query_id_ = observation.query_id;
    local_pair_scale_diagnostic_.valid = true;
    local_pair_scale_diagnostic_.propagated_scale =
        std::exp(bounded_log_scale);
    if (changed)
    {
        FUSION_INFO_THROTTLE(
            2.0,
            "[LooseVprFusion] adjacent pair scale weighted_median=%.4f mad=%.4f min_baseline_sigma=%.2f propagated=%.4f samples=%zu",
            estimate.weighted_median_scale, log_mad,
            estimate.minimum_baseline_sigma, std::exp(bounded_log_scale),
            estimate.sample_count);
    }
}


BootstrapSolution LooseVprFusion::solveObservationSetLocked(
    std::deque<Observation>* observations, bool allow_scale,
    size_t minimum_unique_tiles_override)
{
    return runtime_scale_estimator_.solve(
        *observations, allow_scale, minimum_unique_tiles_override);
}

void LooseVprFusion::resetTrackingScaleProposalLocked(const std::string& reason, bool retain_evidence)
{
    if (retain_evidence)
    {
        for (const Observation& observation : tracking_scale_validation_observations_)
            recovery_estimator_.appendObservation(&tracking_scale_observations_, observation);
        for (const Observation& observation : tracking_scale_contradiction_observations_)
            recovery_estimator_.appendObservation(&tracking_scale_observations_, observation);
    }
    else
    {
        tracking_scale_observations_.clear();
    }
    tracking_scale_validation_observations_.clear();
    tracking_scale_contradiction_observations_.clear();
    tracking_scale_proposal_inliers_.clear();
    tracking_scale_proposal_valid_ = false;
    tracking_scale_proposal_scale_ = 1.0;
    tracking_scale_proposal_raw_scale_ = std::numeric_limits<double>::quiet_NaN();
    tracking_scale_proposal_raw_sigma_ = std::numeric_limits<double>::quiet_NaN();
    tracking_scale_proposal_prior_scale_ = std::numeric_limits<double>::quiet_NaN();
    tracking_scale_proposal_prior_sigma_ = std::numeric_limits<double>::quiet_NaN();
    tracking_scale_proposal_posterior_sigma_ = std::numeric_limits<double>::quiet_NaN();
    tracking_scale_proposal_baseline_m_ = std::numeric_limits<double>::quiet_NaN();
    tracking_scale_proposal_rmse_m_ = std::numeric_limits<double>::quiet_NaN();
    tracking_scale_proposal_first_stamp_ = fusionTimeFromSeconds(0);
    tracking_scale_proposal_last_stamp_ = fusionTimeFromSeconds(0);
    if (!reason.empty())
    {
        FUSION_INFO("[LooseVprFusion] reset tracking-scale proposal: %s; retain %zu rolling observations",
                 reason.c_str(), tracking_scale_observations_.size());
    }
}

bool LooseVprFusion::tryFormTrackingScaleProposalLocked(
    const Observation& observation, std::string* event_detail)
{
    if (tracking_scale_proposal_valid_ || graph_nodes_.empty() ||
        !recovery_estimator_.observationIsSeparated(
            tracking_scale_observations_, observation))
    {
        return false;
    }

    /* Use a recent scale horizon derived from the absolute-position health
    budget, bounded by the existing geometry requirements. A
    physically rejected observation may complete this RANSAC pool, but it
    must itself survive the fit before it can influence recovery policy. */
    const double required_baseline_m = runtimeScaleBaselineM(config_);
    recovery_estimator_.appendObservation(
        &tracking_scale_observations_, observation);
    const BootstrapSolution raw_pool =
        solveObservationSetLocked(&tracking_scale_observations_, true);
    if (!raw_pool.valid || raw_pool.baseline_m < required_baseline_m)
        return false;
    const size_t current_index = tracking_scale_observations_.size() - 1;
    if (std::find(raw_pool.inliers.begin(), raw_pool.inliers.end(),
                  current_index) == raw_pool.inliers.end())
    {
        return false;
    }

    std::deque<Observation> recent_observations =
        bootstrap_estimator_.recentObservableInlierSubset(
            tracking_scale_observations_, raw_pool.inliers,
            required_baseline_m);
    if (recent_observations.empty()) return false;
    BootstrapSolution proposal =
        solveObservationSetLocked(&recent_observations, true);
    if (!proposal.valid || proposal.baseline_m < required_baseline_m ||
        !applyTrackingScalePriorLocked(recent_observations, &proposal) ||
        proposal.baseline_m < required_baseline_m)
    {
        return false;
    }
    std::string prior_override_detail;
    const bool prior_overridden = maybeOverrideTrackingScalePriorLocked(
        &proposal, &prior_override_detail);
    const auto current_inlier = std::find_if(
        proposal.inliers.begin(), proposal.inliers.end(),
        [&recent_observations, &observation](size_t index) {
            return recent_observations[index].query_id == observation.query_id &&
                   recent_observations[index].stamp == observation.stamp;
        });
    if (current_inlier == proposal.inliers.end()) return false;

    // The first fully observable evidence after a scale commit also audits
    // that commit. It may cancel the last knot before becoming another
    // proposal, but only under the strict rollback policy above.
    if (tryRollbackTrackingScaleCommitLocked(
            recent_observations, proposal, event_detail))
    {
        return false;
    }

    tracking_scale_proposal_ = proposal.alignment;
    tracking_scale_proposal_scale_ = proposal.scale;
    tracking_scale_proposal_inliers_.clear();
    for (const size_t inlier_index : proposal.inliers)
        tracking_scale_proposal_inliers_.push_back(
            recent_observations[inlier_index]);
    tracking_scale_proposal_raw_scale_ = proposal.raw_scale;
    tracking_scale_proposal_raw_sigma_ =
        proposal.raw_scale * std::sqrt(proposal.raw_log_scale_variance);
    tracking_scale_proposal_prior_scale_ = proposal.prior_scale;
    tracking_scale_proposal_prior_sigma_ =
        proposal.prior_scale * std::sqrt(proposal.prior_log_scale_variance);
    tracking_scale_proposal_posterior_sigma_ =
        proposal.scale * std::sqrt(proposal.log_scale_variance);
    tracking_scale_proposal_baseline_m_ = proposal.baseline_m;
    tracking_scale_proposal_rmse_m_ = proposal.rmse_m;
    for (const Observation& inlier : tracking_scale_proposal_inliers_)
    {
        if (tracking_scale_proposal_first_stamp_.nanoseconds() == 0 ||
            inlier.stamp < tracking_scale_proposal_first_stamp_)
            tracking_scale_proposal_first_stamp_ = inlier.stamp;
        tracking_scale_proposal_last_stamp_ =
            std::max(tracking_scale_proposal_last_stamp_, inlier.stamp);
    }
    tracking_scale_validation_observations_.clear();
    tracking_scale_contradiction_observations_.clear();
    tracking_scale_proposal_valid_ = true;
    if (event_detail)
    {
        std::ostringstream detail;
        detail << "long-baseline tracking-scale proposal formed: scale="
               << std::fixed << std::setprecision(4) << proposal.scale
               << " baseline=" << std::setprecision(2) << proposal.baseline_m
               << "m RMSE=" << proposal.rmse_m
               << "m; waiting for independent validation";
        if (prior_overridden)
            detail << "; " << prior_override_detail;
        *event_detail = detail.str();
    }
    FUSION_INFO("[LooseVprFusion] formed tracking-scale proposal from %zu constraints: scale %.4f, baseline %.2fm, RMSE %.2fm",
             tracking_scale_proposal_inliers_.size(), proposal.scale,
             proposal.baseline_m, proposal.rmse_m);
    return true;
}

bool LooseVprFusion::tryEarlyScaleRecoveryEvidenceLocked(
    const Observation& observation, std::string* event_detail)
{
    if (config_.pose_graph.window_scale_optimization_enabled ||
        global_recovery_required_ || graph_nodes_.empty()) return false;

    // Preserve healthy observations across isolated matcher outliers. A
    // rejected observation may only complete the proposal when RANSAC keeps
    // it inside a full long-baseline, multi-tile Sim(2) consensus.
    if (!tracking_scale_proposal_valid_)
    {
        tryFormTrackingScaleProposalLocked(observation, event_detail);
        return false;
    }

    const double current_scale = globalScaleReferenceLocked();
    if (!recovery_estimator_.trackingScaleChangeIsMaterial(
            current_scale, tracking_scale_proposal_scale_,
            tracking_scale_proposal_baseline_m_))
    {
        return false;
    }

    const auto overlaps_proposal = std::find_if(
        tracking_scale_proposal_inliers_.begin(),
        tracking_scale_proposal_inliers_.end(),
        [&observation, this](const Observation& inlier) {
            return (inlier.camera_position_v -
                    observation.camera_position_v).norm() <
                config_.bootstrap.min_sample_separation_m;
        });
    if (overlaps_proposal != tracking_scale_proposal_inliers_.end() ||
        !recovery_estimator_.observationIsSeparated(
            tracking_scale_validation_observations_, observation))
    {
        return false;
    }

    const Eigen::Vector2d proposal_prediction =
        tracking_scale_proposal_scale_ *
            loose_vpr_common::rotationMatrix2d(
                tracking_scale_proposal_.state(2)) *
            observation.camera_position_v +
        tracking_scale_proposal_.state.head<2>();
    const double proposal_residual_m =
        (observation.map_position_en - proposal_prediction).norm();
    if (proposal_residual_m > config_.bootstrap.ransac_threshold_m)
    {
        recovery_estimator_.appendObservation(
            &tracking_scale_contradiction_observations_, observation);
        const size_t contradiction_count =
            tracking_scale_contradiction_observations_.size();
        if (tracking_scale_contradiction_observations_.size() >=
                static_cast<size_t>(config_.bootstrap.min_samples) &&
            recovery_estimator_.observationBaseline(
                tracking_scale_contradiction_observations_) >=
                runtimeScaleBaselineM(config_))
        {
            const std::deque<Observation> fresh_contradictions =
                tracking_scale_contradiction_observations_;
            resetTrackingScaleProposalLocked(
                "long-baseline rejected observations contradicted the pending scale hypothesis",
                false);
            for (const Observation& contradiction : fresh_contradictions)
            {
                recovery_estimator_.appendObservation(
                    &tracking_scale_observations_, contradiction);
            }
        }
        if (event_detail)
        {
            std::ostringstream detail;
            detail << "physically rejected observation contradicts pending scale "
                   << "proposal: residual=" << std::fixed
                   << std::setprecision(2) << proposal_residual_m
                   << "m, contradictions="
                   << contradiction_count;
            *event_detail = detail.str();
        }
        return false;
    }

    tracking_scale_contradiction_observations_.clear();
    recovery_estimator_.appendObservation(
        &tracking_scale_validation_observations_, observation);
    const size_t validation_count =
        tracking_scale_validation_observations_.size();
    const double validation_baseline_m =
        recovery_estimator_.observationBaseline(
            tracking_scale_validation_observations_);
    if (!recovery_estimator_.shortValidationEvidenceSufficient(
            tracking_scale_validation_observations_))
    {
        if (event_detail)
        {
            std::ostringstream detail;
            detail << "physically rejected observations support pending scale "
                   << "proposal: validation=" << validation_count << "/"
                   << recovery_estimator_.localMinimumSamples()
                   << ", baseline=" << std::fixed << std::setprecision(2)
                   << validation_baseline_m << "/"
                   << recovery_estimator_.localMinimumBaseline() << "m";
            *event_detail = detail.str();
        }
        return false;
    }

    if (event_detail)
    {
        const double accumulated_scale_drift_m =
            std::abs(tracking_scale_proposal_scale_ / current_scale - 1.0) *
            tracking_scale_proposal_baseline_m_;
        std::ostringstream detail;
        detail << "long-baseline tracking-scale proposal " << std::fixed
               << std::setprecision(4) << current_scale << "->"
               << tracking_scale_proposal_scale_
               << " independently confirmed by " << validation_count
               << " physically rejected observations over "
               << std::setprecision(2) << validation_baseline_m
               << "m; implied drift=" << accumulated_scale_drift_m
               << "m, require scale-aware global recovery";
        *event_detail = detail.str();
    }
    return true;
}

bool LooseVprFusion::commitTrackingScaleSolutionLocked(
    const BootstrapSolution& solution,
    const std::deque<Observation>& confirmed_observations,
    double proposal_raw_scale, double validation_raw_scale,
    const Observation& observation,
    std::string* event_detail)
{
    if (!solution.valid || solution.inliers.empty() || graph_nodes_.empty())
    {
        if (event_detail)
            *event_detail = "invalid tracking-scale transaction input";
        return false;
    }

    const double old_scale = std::exp(graph_nodes_.back().global_pose[3]);
    TrackingScaleCommit scale_commit;
    scale_commit.valid = true;
    scale_commit.previous_log_scale = std::log(old_scale);
    scale_commit.committed_log_scale = std::log(solution.scale);
    scale_commit.previous_belief_valid = scale_belief_valid_;
    scale_commit.previous_belief_log_mean = scale_belief_log_mean_;
    scale_commit.previous_belief_log_variance = scale_belief_log_variance_;
    scale_commit.previous_belief_stamp = scale_belief_stamp_;
    for (const size_t index : solution.inliers)
    {
        if (index < confirmed_observations.size())
        {
            const Observation& evidence = confirmed_observations[index];
            scale_commit.evidence_camera_positions_v.push_back(
                evidence.camera_position_v);
            if (scale_commit.evidence_first_stamp.nanoseconds() == 0 ||
                evidence.stamp < scale_commit.evidence_first_stamp)
            {
                scale_commit.evidence_first_stamp = evidence.stamp;
            }
            scale_commit.evidence_last_stamp = std::max(
                scale_commit.evidence_last_stamp, evidence.stamp);
        }
    }
    scale_commit.stamp = observation.stamp;
    scale_commit.query_id = observation.query_id;

    const std::deque<GraphNode> graph_backup = graph_nodes_;
    const Alignment alignment_backup = alignment_;
    if (scale_commit.evidence_first_stamp.nanoseconds() == 0 ||
        scale_commit.evidence_last_stamp.nanoseconds() == 0 ||
        !pose_graph_.installScaleTransitionInterval(
            &graph_nodes_, scale_commit.evidence_first_stamp,
            std::log(solution.scale), &scale_commit.previous_node_scales,
            &scale_commit.active_first_stamp,
            &scale_commit.installed_through_stamp,
            &scale_commit.evidence_start_truncated))
    {
        graph_nodes_ = graph_backup;
        alignment_ = alignment_backup;
        rebuildInternalPathLocked();
        if (event_detail)
            *event_detail =
                "validated tracking scale could not overlap the active fixed-lag graph";
        resetTrackingScaleProposalLocked(
            "validated scale support is outside the active fixed-lag graph", false);
        return false;
    }

    double maximum_history_translation_change_m = 0.0;
    std::string transaction_failure;
    const double terminal_log_scale_sigma = std::max(
        config_.pose_graph.vio_log_scale_random_walk_per_sqrt_s,
        std::sqrt(solution.log_scale_variance));
    if (!solveTrackingScaleIntervalLocked(
            graph_backup, confirmed_observations, solution.inliers,
            observation, &maximum_history_translation_change_m,
            &transaction_failure, true, std::log(solution.scale),
            terminal_log_scale_sigma, scale_commit.active_first_stamp))
    {
        const std::deque<Observation> independent_validation =
            tracking_scale_validation_observations_;
        graph_nodes_ = graph_backup;
        alignment_ = alignment_backup;
        rebuildInternalPathLocked();
        resetTrackingScaleProposalLocked(
            "validated fixed-lag scale transaction failed", false);
        for (const Observation& validation_observation :
             independent_validation)
        {
            recovery_estimator_.appendObservation(
                &tracking_scale_observations_, validation_observation);
        }
        if (event_detail)
        {
            *event_detail =
                "validated tracking-scale interval rejected: " +
                transaction_failure + "; restart from newer evidence";
        }
        FUSION_WARN("[LooseVprFusion] reject validated tracking-scale interval %.4f->%.4f: %s",
                 old_scale, solution.scale, transaction_failure.c_str());
        return false;
    }

    scale_commit.committed_log_scale = graph_nodes_.back().global_pose[3];
    const double committed_scale = std::exp(scale_commit.committed_log_scale);
    updateScaleBeliefLocked(scale_commit.committed_log_scale,
                            solution.log_scale_variance,
                            observation.stamp);
    tracking_scale_commit_ = scale_commit;
    recovery_output_convergence_active_ = true;
    ++pose_graph_generation_;
    optimization_requested_ = false;
    optimization_request_nonlocal_commit_validated_ = false;
    resetTrackingScaleProposalLocked("", false);
    if (event_detail)
    {
        std::ostringstream detail;
        detail << "independently validated tracking scale transitioned "
               << std::fixed << std::setprecision(4) << old_scale << "->"
               << committed_scale << " (validated endpoint="
               << solution.scale << ") using " << solution.inliers.size()
               << " inliers over " << std::setprecision(2)
               << solution.baseline_m << "m, RMSE=" << solution.rmse_m
               << "m; proposal/validation raw scales="
               << std::setprecision(4) << proposal_raw_scale
               << "/" << validation_raw_scale
               << "; fixed-lag interval=" << std::setprecision(3)
               << (scale_commit.active_first_stamp -
                   scale_commit.evidence_first_stamp).seconds()
               << "s start truncation, nodes="
               << scale_commit.previous_node_scales.size()
               << ", max internal correction=" << std::setprecision(2)
               << maximum_history_translation_change_m << "m";
        *event_detail = detail.str();
    }
    FUSION_INFO("[LooseVprFusion] accepted tracking-scale transition %.4f->%.4f (validated endpoint %.4f) from %zu inliers, baseline %.2fm, RMSE %.2fm",
             old_scale, committed_scale, solution.scale, solution.inliers.size(),
             solution.baseline_m, solution.rmse_m);
    return true;
}

bool LooseVprFusion::tryValidatedTrackingScaleUpdateLocked(const Observation& observation,
                                           std::string* event_detail)
{
    if (config_.pose_graph.window_scale_optimization_enabled ||
        global_recovery_required_ || global_probe_active_ ||
        graph_nodes_.empty() ||
        !innovation_rejection_observations_.empty())
    {
        return false;
    }

    /* Runtime scale should react before the full absolute-position health
    budget is exhausted. Use a shorter recent horizon derived from that
    budget, while retaining independent proposal/validation evidence and
    the existing geometry floor. */
    const double required_baseline_m = runtimeScaleBaselineM(config_);

    if (!tracking_scale_proposal_valid_)
    {
        tryFormTrackingScaleProposalLocked(observation, event_detail);
        return false;
    }

    const auto overlaps_proposal = std::find_if(
        tracking_scale_proposal_inliers_.begin(),
        tracking_scale_proposal_inliers_.end(),
        [&observation, this](const Observation& inlier) {
            return (inlier.camera_position_v - observation.camera_position_v).norm() <
                config_.bootstrap.min_sample_separation_m;
        });
    if (overlaps_proposal != tracking_scale_proposal_inliers_.end() ||
        !recovery_estimator_.observationIsSeparated(
            tracking_scale_validation_observations_, observation))
    {
        return false;
    }
    const Eigen::Vector2d proposal_prediction =
        tracking_scale_proposal_scale_ *
            loose_vpr_common::rotationMatrix2d(tracking_scale_proposal_.state(2)) *
            observation.camera_position_v +
        tracking_scale_proposal_.state.head<2>();
    if ((observation.map_position_en - proposal_prediction).norm() >
        config_.bootstrap.ransac_threshold_m)
    {
        recovery_estimator_.appendObservation(
            &tracking_scale_contradiction_observations_, observation);
        if (tracking_scale_contradiction_observations_.size() >=
                static_cast<size_t>(config_.bootstrap.min_samples) &&
            recovery_estimator_.observationBaseline(
                tracking_scale_contradiction_observations_) >=
                runtimeScaleBaselineM(config_))
        {
            const std::deque<Observation> fresh_contradictions =
                tracking_scale_contradiction_observations_;
            resetTrackingScaleProposalLocked(
                "spatially separated validation observations contradicted it", false);
            for (const Observation& contradiction : fresh_contradictions)
                recovery_estimator_.appendObservation(
                    &tracking_scale_observations_, contradiction);
            if (event_detail)
                *event_detail = "tracking-scale proposal reset after independent contradictions";
        }
        return false;
    }

    tracking_scale_contradiction_observations_.clear();
    recovery_estimator_.appendObservation(
        &tracking_scale_validation_observations_, observation);
    BootstrapSolution proposal_diagnostics;
    proposal_diagnostics.valid = true;
    proposal_diagnostics.raw_scale = tracking_scale_proposal_raw_scale_;
    proposal_diagnostics.raw_log_scale_variance = std::pow(
        tracking_scale_proposal_raw_sigma_ /
            tracking_scale_proposal_raw_scale_, 2.0);
    proposal_diagnostics.baseline_m = tracking_scale_proposal_baseline_m_;
    // The proposal already has the long-baseline, multi-tile support.  For a
    // causal scale change, waiting for another full 60--80 m Sim(2) solve is
    // impossible when the VIO scale changes over a short segment.  Three
    // spatially separated observations provide the short held-out check; the
    // merged proposal+validation set below still has to pass the full solve.
    const double short_validation_baseline = std::max(
        config_.bootstrap.min_pair_baseline_m,
        2.0 * config_.bootstrap.min_sample_separation_m);
    const bool short_validation =
        tracking_scale_validation_observations_.size() >= 3 &&
        recovery_estimator_.observationBaseline(
            tracking_scale_validation_observations_) >=
            short_validation_baseline;
    BootstrapSolution validation;
    if (short_validation)
    {
        validation.valid = true;
        validation.raw_scale = proposal_diagnostics.raw_scale;
        validation.raw_log_scale_variance =
            proposal_diagnostics.raw_log_scale_variance;
        validation.scale = tracking_scale_proposal_scale_;
        validation.log_scale_variance = std::max(
            1e-9, std::pow(tracking_scale_proposal_posterior_sigma_ /
                               tracking_scale_proposal_scale_, 2.0));
        validation.baseline_m = recovery_estimator_.observationBaseline(
            tracking_scale_validation_observations_);
        validation.rmse_m = tracking_scale_proposal_rmse_m_;
        validation.inliers.resize(
            tracking_scale_validation_observations_.size());
        std::iota(validation.inliers.begin(), validation.inliers.end(), 0);
    }
    else
    {
        validation = solveObservationSetLocked(
            &tracking_scale_validation_observations_, true);
        if (!validation.valid || validation.baseline_m < required_baseline_m)
            return false;
    }
    if (!short_validation &&
        !bootstrap_estimator_.independentScaleEstimatesConsistent(
            proposal_diagnostics, validation))
    {
        const std::deque<Observation> independent_validation =
            tracking_scale_validation_observations_;
        resetTrackingScaleProposalLocked(
            "independent long-baseline scale estimate contradicted the proposal", false);
        for (const Observation& validation_observation :
             independent_validation)
        {
            recovery_estimator_.appendObservation(
                &tracking_scale_observations_, validation_observation);
        }
        if (event_detail)
        {
            std::ostringstream detail;
            detail << "independent long-baseline scale contradiction: proposal="
                   << std::fixed << std::setprecision(4)
                   << proposal_diagnostics.raw_scale
                   << " validation=" << validation.raw_scale
                   << "; restart from the newer evidence";
            *event_detail = detail.str();
        }
        return false;
    }
    const size_t current_validation_index =
        tracking_scale_validation_observations_.size() - 1;
    if (std::find(validation.inliers.begin(), validation.inliers.end(),
                  current_validation_index) == validation.inliers.end())
    {
        return false;
    }

    std::deque<Observation> confirmed_observations;
    for (const Observation& inlier : tracking_scale_proposal_inliers_)
        confirmed_observations.push_back(inlier);
    for (const size_t inlier_index : validation.inliers)
        confirmed_observations.push_back(
            tracking_scale_validation_observations_[inlier_index]);
    BootstrapSolution solution =
        solveObservationSetLocked(&confirmed_observations, true);
    if (!solution.valid || solution.baseline_m < required_baseline_m ||
        !applyTrackingScalePriorLocked(confirmed_observations, &solution) ||
        solution.baseline_m < required_baseline_m) return false;
    const auto current_observation = std::find_if(
        solution.inliers.begin(), solution.inliers.end(),
        [&confirmed_observations, &observation](size_t index) {
            return confirmed_observations[index].query_id == observation.query_id &&
                   confirmed_observations[index].stamp == observation.stamp;
        });
    if (current_observation == solution.inliers.end()) return false;

    const double proposal_common_baseline_m = std::min(
        tracking_scale_proposal_baseline_m_, solution.baseline_m);
    const double validation_common_baseline_m = std::min(
        validation.baseline_m, solution.baseline_m);
    if (!bootstrap_estimator_.scaleDifferenceFitsGeometryBudget(
            solution.scale, tracking_scale_proposal_raw_scale_,
            proposal_common_baseline_m) ||
        (!short_validation &&
         !bootstrap_estimator_.scaleDifferenceFitsGeometryBudget(
            solution.scale, validation.raw_scale,
            validation_common_baseline_m)))
    {
        const std::deque<Observation> independent_validation =
            tracking_scale_validation_observations_;
        resetTrackingScaleProposalLocked(
            "merged tracking-scale solution exceeded an independent geometry budget",
            false);
        for (const Observation& validation_observation : independent_validation)
        {
            recovery_estimator_.appendObservation(
                &tracking_scale_observations_, validation_observation);
        }
        if (event_detail)
        {
            std::ostringstream detail;
            detail << "merged tracking-scale contradiction: candidate="
                   << std::fixed << std::setprecision(4) << solution.scale
                   << " proposal=" << proposal_diagnostics.raw_scale
                   << " validation=" << validation.raw_scale
                   << "; restart from the newer evidence";
            *event_detail = detail.str();
        }
        return false;
    }

    const size_t proposal_observation_count =
        tracking_scale_proposal_inliers_.size();
    std::vector<size_t> confirmed_proposal_inliers;
    std::vector<size_t> confirmed_validation_inliers;
    for (const size_t index : solution.inliers)
    {
        if (index < proposal_observation_count)
            confirmed_proposal_inliers.push_back(index);
        else
            confirmed_validation_inliers.push_back(index);
    }
    const auto independently_observable =
        [this, required_baseline_m, short_validation,
         short_validation_baseline, &confirmed_observations](
            const std::vector<size_t>& indices) {
            const bool is_short_validation = short_validation &&
                !indices.empty() && indices.front() >=
                    tracking_scale_proposal_inliers_.size();
            const size_t minimum_samples = is_short_validation ? 3 :
                static_cast<size_t>(config_.bootstrap.min_samples);
            const double minimum_baseline = is_short_validation ?
                short_validation_baseline : required_baseline_m;
            return indices.size() >= minimum_samples &&
                bootstrap_estimator_.uniqueTileCount(
                    confirmed_observations, &indices) >=
                    (is_short_validation ? 1 :
                     static_cast<size_t>(config_.bootstrap.min_unique_tiles)) &&
                bootstrap_estimator_.baseline(
                    confirmed_observations, indices) >= minimum_baseline;
        };
    if (!independently_observable(confirmed_proposal_inliers) ||
        !independently_observable(confirmed_validation_inliers))
    {
        return false;
    }

    const double prior_variance =
        propagatedScaleBeliefVarianceLocked(observation.stamp);
    constexpr double kMaximumPosteriorToPriorVarianceRatio = 0.8;
    if (!std::isfinite(prior_variance) || prior_variance <= 0.0 ||
        !std::isfinite(solution.log_scale_variance) ||
        solution.log_scale_variance <= 0.0 ||
        solution.log_scale_variance >
            kMaximumPosteriorToPriorVarianceRatio * prior_variance)
    {
        if (event_detail)
        {
            std::ostringstream detail;
            detail << "independent tracking-scale evidence adds insufficient information: "
                   << std::fixed << std::setprecision(6)
                   << "prior variance=" << prior_variance
                   << " posterior variance=" << solution.log_scale_variance;
            *event_detail = detail.str();
        }
        resetTrackingScaleProposalLocked(
            "independent evidence did not materially reduce scale uncertainty", false);
        return false;
    }

    const double old_scale = globalScaleReferenceLocked();
    const double log_scale_change = std::abs(std::log(solution.scale / old_scale));
    const double maximum_tracking_log_scale_change =
        3.0 * config_.pose_graph.vio_initial_log_scale_sigma;
    if (!std::isfinite(log_scale_change) ||
        log_scale_change > maximum_tracking_log_scale_change)
    {
        std::ostringstream reason;
        reason << "validated tracking scale requests a gross change "
               << std::fixed << std::setprecision(4) << old_scale << "->"
               << solution.scale << "; require independent global recovery";
        const std::string reason_text = reason.str();
        requestGlobalRecoveryLocked(observation.stamp, reason_text,
                                    observation.query_id, observation.tile_id,
                                    true);
        if (event_detail) *event_detail = reason_text;
        return false;
    }

    const double proposal_raw_scale = tracking_scale_proposal_raw_scale_;
    if (tracking_scale_global_anchor_valid_ &&
        recovery_estimator_.trackingScaleChangeIsMaterial(
            tracking_scale_global_anchor_scale_, solution.scale,
            solution.baseline_m))
    {
        const double hypothesis_separation_m =
            std::abs(solution.scale / old_scale - 1.0) *
            solution.baseline_m;
        if (!recovery_estimator_.trackingScaleChangeIsGloballyDiscriminable(
                old_scale, solution.scale, solution.baseline_m))
        {
            if (event_detail)
            {
                std::ostringstream detail;
                detail << "validated cumulative tracking scale remains frozen: "
                       << "anchor/current/candidate="
                       << std::fixed << std::setprecision(4)
                       << tracking_scale_global_anchor_scale_ << "/"
                       << old_scale << "/" << solution.scale
                       << ", hypothesis separation="
                       << std::setprecision(2) << hypothesis_separation_m
                       << "/" << config_.bootstrap.ransac_threshold_m
                       << "m; continue independent tracking evidence before "
                       << "starting a global scale probe";
                *event_detail = detail.str();
            }
            return false;
        }
        if (stageTrackingScaleGlobalConfirmationLocked(
                solution, confirmed_observations, proposal_raw_scale,
                validation.raw_scale, observation, event_detail))
        {
            return false;
        }
        if (event_detail)
        {
            std::ostringstream detail;
            detail << "material cumulative tracking-scale change separated "
                   << "the current and candidate hypotheses by "
                   << std::fixed << std::setprecision(2)
                   << hypothesis_separation_m
                   << "m, but could not start an independent global "
                   << "confirmation probe";
            *event_detail = detail.str();
        }
        return false;
    }

    /* Small changes relative to the last globally confirmed anchor retain
       the existing transactional fixed-lag commit and rollback policy. */
    return commitTrackingScaleSolutionLocked(
        solution, confirmed_observations, proposal_raw_scale,
        validation.raw_scale, observation, event_detail);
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
        window_recovery_first_stamp_ = fusionTimeFromSeconds(0);
}

bool LooseVprFusion::retainWindowRecoveryCandidateLocked(
    const Observation& observation, uint8_t candidate_source,
    const Eigen::Matrix2d& factor_covariance)
{
    if (!config_.pose_graph.window_scale_optimization_enabled ||
        !observation.map_position_en.allFinite() ||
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
    if (window_recovery_first_stamp_.nanoseconds() == 0)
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
    if (!config_.pose_graph.window_scale_optimization_enabled ||
        graph_nodes_.empty())
        return false;
    pruneWindowRecoveryCandidatesLocked();

    const size_t minimum_samples = recovery_estimator_.localMinimumSamples();
    std::vector<WindowRecoveryCandidate> candidates(
        window_recovery_candidates_.begin(), window_recovery_candidates_.end());
    std::vector<size_t> global_indices;
    for (size_t index = 0; index < candidates.size(); ++index)
    {
        if (candidates[index].candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
            global_indices.push_back(index);
    }
    const auto current = std::find_if(
        candidates.begin(), candidates.end(),
        [&observation](const WindowRecoveryCandidate& candidate) {
            return candidate.observation.query_id == observation.query_id &&
                candidate.observation.stamp == observation.stamp &&
                candidate.candidate_source ==
                    vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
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
                vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
            validation_indices.push_back(index);
        else if (index < validation_first)
            training_indices.push_back(index);
    }
    const rclcpp::Time validation_first_stamp =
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

    // Diagnostic only: use the existing diagnostics destination, not another
    // tuning switch. Record actual factor weights on each recovery snapshot.
    const auto audit_factor_residuals =
        [this, &candidates, &validation_indices, &matches, &observation](
            const std::deque<GraphNode>& nodes,
            const std::vector<AbsoluteConstraint>& constraints,
            const char* stage) {
        if (config_.output.diagnostics_file.empty()) return;
        std::ofstream stream(config_.output.diagnostics_file +
            ".recovery_factors.tsv", std::ios::app);
        if (!stream.is_open()) return;
        if (stream.tellp() == std::streampos(0))
            stream << "attempt_stamp\tstage\tfactor_stamp\tquery_id"
                   << "\tsource\trole\ttile_id\tsupport_role"
                   << "\tresidual_e_m\tresidual_n_m\tresidual_norm_m"
                   << "\twhitened_squared_norm\thuber_rho_prime\n";
        stream << std::fixed << std::setprecision(9);
        for (const AbsoluteConstraint& constraint : constraints)
        {
            if (constraint.node_index >= nodes.size()) continue;
            const GraphNode& node = nodes[constraint.node_index];
            const Eigen::Vector2d residual =
                Eigen::Vector2d(node.global_pose[0], node.global_pose[1]) +
                loose_vpr_common::rotationMatrix2d(node.global_pose[2]) *
                    constraint.camera_offset_body_heading -
                constraint.map_position_en;
            const Eigen::LDLT<Eigen::Matrix2d> solver(constraint.covariance_en);
            if (!residual.allFinite() || solver.info() != Eigen::Success ||
                !solver.isPositive()) continue;
            const double squared_norm = std::max(0.0,
                residual.dot(solver.solve(residual)));
            const double whitened_norm = std::sqrt(squared_norm);
            const double weight = whitened_norm <= config_.pose_graph.huber_delta ?
                1.0 : config_.pose_graph.huber_delta / whitened_norm;
            const bool held_out = std::any_of(
                validation_indices.begin(), validation_indices.end(),
                [&candidates, &matches, &constraint](size_t index) {
                    return matches(constraint, candidates[index].observation);
                });
            stream << observation.stamp.seconds() << '\t' << stage << '\t'
                   << node.odometry.stamp.seconds() << '\t' << constraint.query_id
                   << '\t' << static_cast<unsigned>(constraint.candidate_source)
                   << '\t' << static_cast<unsigned>(constraint.role)
                   << '\t' << constraint.tile_id << '\t'
                   << (held_out ? "held_out" : "training_or_retained_history")
                   << '\t' << residual.x() << '\t' << residual.y()
                   << '\t' << residual.norm() << '\t' << squared_norm
                   << '\t' << weight << '\n';
        }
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
    local_propagation_scale_valid_ = true;
    local_propagation_log_scale_ = graph_nodes_.back().global_pose[3];
    local_propagation_scale_stamp_ = graph_nodes_.back().odometry.stamp;
    local_propagation_scale_query_id_ = observation.query_id;
    local_propagation_log_scale_variance_ =
        std::numeric_limits<double>::infinity();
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
    window_recovery_first_stamp_ = fusionTimeFromSeconds(0);
    global_probe_active_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearTrackingScaleGlobalConfirmationLocked();
    clearGlobalProbeHypothesisLocked();
    resetTrackingScaleProposalLocked("", false);
    clearTrackingScaleCommitLocked();
    clearTrackingHealthMonitorLocked();
    tracking_health_monitor_armed_ = true;
    global_recovery_required_ = false;
    recovery_scale_required_ = false;
    recovery_output_convergence_active_ = true;
    adaptive_sim2_tracking_active_ = false;
    adaptive_sim2_scale_transition_first_stamp_ = fusionTimeFromSeconds(0);
    adaptive_sim2_latest_log_scale_prior_ = std::numeric_limits<double>::quiet_NaN();
    adaptive_sim2_latest_log_scale_sigma_ = std::numeric_limits<double>::quiet_NaN();
    initialization_sim2_window_active_ = false;
    initialization_window_scale_active_ = false;
    routine_pose_graph_optimization_mode_ = routinePoseGraphMode(config_.pose_graph);
    consecutive_matcher_failures_ = 0;
    clearInnovationRejectionEvidenceLocked();
    resetMetricPredictorAfterRecoveryLocked(observation, graph_nodes_[latest_node]);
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
           << ", terminal scale=" << std::exp(local_propagation_log_scale_)
           << "; no common-scale terminal prior";
    if (event_detail) *event_detail = detail.str();
    FUSION_WARN("[LooseVprFusion] %s", detail.str().c_str());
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
