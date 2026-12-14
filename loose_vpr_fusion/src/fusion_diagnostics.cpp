#include "loose_vpr_fusion.h"
#include "loose_vpr_fusion/fusion_pair_scale.h"
#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <stdexcept>

namespace loose_vpr_fusion
{

void LooseVprFusion::initializeOptimizationAudit()
{
    if (!config_.output.record_diagnostics) return;
    std::string pose_graph_optimization_audit_file;
    private_nh_.param<std::string>(
        "pose_graph_optimization_audit_file",
        pose_graph_optimization_audit_file, std::string());
    private_nh_.param(
        "pose_graph_optimization_audit_start_sec",
        pose_graph_optimization_audit_start_sec_,
        pose_graph_optimization_audit_start_sec_);
    private_nh_.param(
        "pose_graph_optimization_audit_end_sec",
        pose_graph_optimization_audit_end_sec_,
        pose_graph_optimization_audit_end_sec_);
    if (!pose_graph_optimization_audit_file.empty())
    {
        if (!std::isfinite(pose_graph_optimization_audit_start_sec_) ||
            !std::isfinite(pose_graph_optimization_audit_end_sec_) ||
            pose_graph_optimization_audit_start_sec_ <= 0.0 ||
            pose_graph_optimization_audit_end_sec_ <=
                pose_graph_optimization_audit_start_sec_)
        {
            ROS_WARN("[LooseVprFusion] pose-graph optimization audit disabled: invalid timestamp window");
        }
        else
        {
            pose_graph_optimization_audit_stream_.open(
                pose_graph_optimization_audit_file.c_str(),
                std::ios::out | std::ios::trunc);
            if (!pose_graph_optimization_audit_stream_.is_open())
                throw std::runtime_error(
                    "failed to open pose-graph optimization audit file: " +
                    pose_graph_optimization_audit_file);
            pose_graph_optimization_audit_stream_
                << "# request_query_id\trequest_stamp\toptimization_mode"
                << "\tgraph_generation\tnonlocal_commit_validated"
                << "\tsnapshot_committed"
                << "\tnode_stamp\tnode_index\tabs_constraint_count"
                << "\tbefore_east_m\tbefore_north_m\tbefore_yaw_rad\tbefore_log_scale"
                << "\tafter_east_m\tafter_north_m\tafter_yaw_rad\tafter_log_scale"
                << "\tdelta_east_m\tdelta_north_m\tdelta_position_m"
                << "\tdelta_yaw_deg\tdelta_log_scale\tdelta_scale\n";
            pose_graph_optimization_audit_stream_.flush();
            ROS_INFO("[LooseVprFusion] pose-graph optimization audit enabled for %.3f..%.3f s: %s",
                     pose_graph_optimization_audit_start_sec_,
                     pose_graph_optimization_audit_end_sec_,
                     pose_graph_optimization_audit_file.c_str());
        }
    }
}

void LooseVprFusion::recordPairScaleLocked(const Observation& observation)
{
    if (!config_.output.record_diagnostics || !output_.hasDiagnosticsFile() ||
        !initialized_ || graph_nodes_.empty()) return;
    pair_scale_trace_.observe(config_, observation, graph_nodes_.back().global_pose[3]);
}

// This trace has no access to graph state. Never feed reused VPR pairs back
// into the optimizer as independent scale constraints.
void LooseVprFusion::PairScaleTrace::observe(
    const FusionConfig& settings, const Observation& observation, double log_scale)
{
    const auto& config = settings.pair_scale;
    if (!config.enabled) return;
    current = LocalPairScaleDiagnostic();
    current.evaluated = true;
    current.query_id = observation.query_id;
    current.stamp = observation.stamp;
    if (!observation.stamp.isValid() || !observation.camera_position_v.allFinite() ||
        !observation.map_position_en.allFinite())
    {
        return;
    }

    while (!history.empty() &&
           (observation.stamp - history.front().stamp).toSec() >=
               settings.recovery.max_seconds_without_absolute)
    {
        history.pop_front();
    }

    const LocalPairScaleEstimate estimate = estimateLocalPairScale(
        observation, history, config,
        settings.bootstrap.scale_min, settings.bootstrap.scale_max);

    history.push_back(observation);
    while (history.size() >
           static_cast<size_t>(config.local_pair_scale_history_size + 1))
    {
        history.pop_front();
    }

    current.sample_count = estimate.sample_count;
    current.geometric_pair_count =
        estimate.geometric_pair_count;
    current.covariance_rejected_count =
        estimate.covariance_rejected_count;
    current.minimum_baseline_sigma =
        estimate.minimum_baseline_sigma;
    current.median_scale = estimate.weighted_median_scale;
    current.log_mad = estimate.log_mad;
    // These pairs reuse graph observations. Record the witness without
    // introducing a second scale prior or modifying a propagated edge.
    current.valid = estimate.valid;
    current.propagated_scale =
        std::exp(log_scale);
}

void LooseVprFusion::writeDiagnosticLocked(const vpr_loose_msgs::LooseVprMeasurement& measurement,
                           const Eigen::Vector2d* map_position,
                           double innovation_m, double innovation_chi2,
                           bool accepted, const std::string& detail,
                           const FusionInnovationDiagnostic* innovation_diagnostic,
                           const Observation* observation)
{
    if (!output_.hasDiagnosticsFile()) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    FusionDiagnosticRecord record;
    record.timestamp = measurement.header.stamp.toSec();
    record.query_id = measurement.query_id;
    record.source = measurement.candidate_source;
    record.observation_role = observation ?
        observationRoleName(observation->role) :
        ((measurement.candidate_source ==
              vpr_loose_msgs::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL) ?
             (!initialized_ ? "anchor" :
                 (global_recovery_required_ || global_probe_active_ ?
                      "recovery" : "unknown")) :
             (measurement.candidate_source ==
                  vpr_loose_msgs::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION ?
                  "instant_vpr" : "unknown"));
    record.matcher_status = measurement.status;
    record.tile_id = measurement.tile_id;
    record.measurement_east_m = map_position ? map_position->x() : nan;
    record.measurement_north_m = map_position ? map_position->y() : nan;
    record.innovation_m = innovation_m;
    record.innovation_chi2 = innovation_chi2;
    record.accepted = accepted;
    record.recovery_required = global_recovery_required_;
    record.global_probe_active = global_probe_active_;
    record.routine_graph_mode =
        poseGraphOptimizationModeName(routine_pose_graph_optimization_mode_);
    record.bootstrap_reason =
        bootstrapSolveReasonName(bootstrap_diagnostic_reason_);
    record.detail = detail;
    if (!config_.output.record_diagnostics)
    {
        output_.writeDiagnostic(record);
        return;
    }

    const bool local_correction_valid =
        global_alignment_valid_ && !graph_nodes_.empty();
    const Alignment local_correction = local_correction_valid ?
        trajectory_.localCorrectionFromGlobalPose(
            graph_nodes_.back().odometry,
            graph_nodes_.back().global_pose,
            global_alignment_, global_alignment_valid_) : Alignment();
    const std::vector<RecoveryPositionHypothesis> recovery_hints =
        recovery_estimator_.recoveryPositionHypotheses(
            recovery_hint_observations_, kMaximumRecoveryPositionHints);

    record.prediction_valid = measurement.fused_prediction_valid;
    record.predicted_east_m = measurement.fused_prediction_valid ?
        measurement.fused_prediction_east_m : nan;
    record.predicted_north_m = measurement.fused_prediction_valid ?
        measurement.fused_prediction_north_m : nan;
    record.predicted_tile_id = measurement.predicted_tile_id;
    record.predicted_tile_distance_m = measurement.fused_prediction_valid ?
        measurement.predicted_tile_distance_m : nan;
    record.covariance_type = measurement.covariance_type;
    record.retrieval_score = measurement.retrieval_score;
    record.retrieval_margin = measurement.retrieval_margin;
    record.candidate_count = measurement.candidate_count;
    record.raw_match_count = measurement.raw_match_count;
    record.inlier_count = measurement.inlier_count;
    record.inlier_ratio = measurement.inlier_ratio;
    record.reprojection_rmse_px = measurement.reprojection_rmse_px;
    record.inlier_coverage = measurement.inlier_coverage;
    record.camera_tilt_deg = measurement.camera_tilt_deg;
    record.matcher_processing_sec = measurement.processing_time.toSec();
    record.associated_odometry_stamp = observation ?
        observation->stamp.toSec() : nan;
    // VINS publishes optimized poses with the original camera timestamp.
    record.applied_time_offset_sec = 0.0;
    record.timestamp_uncertainty_sec = 0.0;
    record.interpolation_fraction = nan;
    record.interpolation_bracket_sec = nan;
    record.delay_variance_m2 = 0.0;
    record.alignment_covariance_in_gate = false;
    record.alignment_covariance_in_graph_prior = true;
    record.odometry_association_mode = observation ?
        odometryAssociationModeName(observation->odometry_association_mode) :
        "none";
    if (observation && observation->delay_covariance_en.allFinite())
    {
        record.delay_covariance_ee_m2 =
            observation->delay_covariance_en(0, 0);
        record.delay_covariance_en_m2 =
            observation->delay_covariance_en(0, 1);
        record.delay_covariance_nn_m2 =
            observation->delay_covariance_en(1, 1);
        record.delay_variance_m2 =
            0.5 * observation->delay_covariance_en.trace();
    }
    Eigen::Matrix2d matcher_covariance_en;
    bool matcher_covariance_valid = false;
    if (observation && observation->matcher_covariance_en.allFinite())
    {
        matcher_covariance_en = observation->matcher_covariance_en;
        matcher_covariance_valid = true;
    }
    else if (measurement.status ==
                 vpr_loose_msgs::LooseVprMeasurement::STATUS_VALID &&
             measurement_adapter_.validPositionMeasurement(measurement))
    {
        matcher_covariance_valid = measurement_adapter_.matcherCovarianceEn(
            measurement, geodesy_, &matcher_covariance_en);
    }
    if (matcher_covariance_valid)
    {
        record.reported_covariance_ee_m2 = matcher_covariance_en(0, 0);
        record.reported_covariance_en_m2 = matcher_covariance_en(0, 1);
        record.reported_covariance_nn_m2 = matcher_covariance_en(1, 1);
    }
    if (innovation_diagnostic && innovation_diagnostic->valid)
    {
        const FusionInnovationDiagnostic& diagnostic = *innovation_diagnostic;
        record.innovation_east_m = diagnostic.residual_en.x();
        record.innovation_north_m = diagnostic.residual_en.y();
        record.reported_covariance_ee_m2 =
            diagnostic.matcher_measurement_covariance_en(0, 0);
        record.reported_covariance_en_m2 =
            diagnostic.matcher_measurement_covariance_en(0, 1);
        record.reported_covariance_nn_m2 =
            diagnostic.matcher_measurement_covariance_en(1, 1);
        record.effective_covariance_ee_m2 =
            diagnostic.effective_measurement_covariance_en(0, 0);
        record.effective_covariance_en_m2 =
            diagnostic.effective_measurement_covariance_en(0, 1);
        record.effective_covariance_nn_m2 =
            diagnostic.effective_measurement_covariance_en(1, 1);
        record.innovation_covariance_ee_m2 =
            diagnostic.innovation_covariance_en(0, 0);
        record.innovation_covariance_en_m2 =
            diagnostic.innovation_covariance_en(0, 1);
        record.innovation_covariance_nn_m2 =
            diagnostic.innovation_covariance_en(1, 1);
        record.covariance_inflation = diagnostic.covariance_inflation;
        record.factor_covariance_inflation =
            diagnostic.factor_covariance_inflation;
        record.innovation_process_variance_m2 = diagnostic.process_variance;
        record.delay_variance_m2 = diagnostic.delay_variance_m2;
        record.delay_covariance_ee_m2 =
            diagnostic.delay_covariance_en(0, 0);
        record.delay_covariance_en_m2 =
            diagnostic.delay_covariance_en(0, 1);
        record.delay_covariance_nn_m2 =
            diagnostic.delay_covariance_en(1, 1);
        record.alignment_covariance_in_gate =
            diagnostic.alignment_covariance_in_gate;
        record.odometry_association_mode =
            diagnostic.odometry_association_mode;
        record.innovation_gate_threshold = diagnostic.gate_threshold;
        record.innovation_degrees_of_freedom = diagnostic.degrees_of_freedom;
    }
    record.global_probe_sample_count =
        global_probe_observations_.size();
    record.recovery_hint_count = recovery_hints.size();
    if (!recovery_hints.empty())
    {
        const RecoveryPositionHypothesis& best = recovery_hints.front();
        record.recovery_hint_best_support_count = best.support_count;
        record.recovery_hint_best_east_correction_m = best.correction_en.x();
        record.recovery_hint_best_north_correction_m = best.correction_en.y();
        record.recovery_hint_best_baseline_m = best.support_baseline_m;
        record.recovery_hint_best_rmse_m = best.rmse_m;
    }
    record.recovery_output_convergence_active =
        recovery_output_convergence_active_;
    // Keep legacy TSV columns at their false/none/NaN record defaults for
    // archived analysis compatibility; no removed recovery model is active.
    record.vio_translation_scale = graph_nodes_.empty() ?
        1.0 : std::exp(graph_nodes_.back().global_pose[3]);
    record.local_pair_scale_evaluated = pair_scale_trace_.current.evaluated;
    record.local_pair_scale_valid = pair_scale_trace_.current.valid;
    record.local_pair_scale_geometric_pair_count =
        pair_scale_trace_.current.geometric_pair_count;
    record.local_pair_scale_covariance_rejected_count =
        pair_scale_trace_.current.covariance_rejected_count;
    record.local_pair_scale_sample_count = pair_scale_trace_.current.sample_count;
    record.local_pair_scale_median = pair_scale_trace_.current.median_scale;
    record.local_pair_scale_log_mad = pair_scale_trace_.current.log_mad;
    record.local_pair_scale_minimum_baseline_sigma =
        pair_scale_trace_.current.minimum_baseline_sigma;
    record.local_pair_scale_propagated = pair_scale_trace_.current.propagated_scale;
    record.global_g_east_m = global_alignment_valid_ ? global_alignment_.state(0) : nan;
    record.global_g_north_m = global_alignment_valid_ ? global_alignment_.state(1) : nan;
    record.global_g_yaw_deg = global_alignment_valid_ ?
        global_alignment_.state(2) * 180.0 / loose_vpr_common::kPi : nan;
    record.local_c_east_m = local_correction_valid ? local_correction.state(0) : nan;
    record.local_c_north_m = local_correction_valid ? local_correction.state(1) : nan;
    record.local_c_yaw_deg = local_correction_valid ?
        local_correction.state(2) * 180.0 / loose_vpr_common::kPi : nan;
    record.bootstrap_candidate_inlier_count =
        bootstrap_candidate_inlier_count_;
    record.bootstrap_candidate_unique_tile_count =
        bootstrap_candidate_unique_tile_count_;
    record.bootstrap_candidate_baseline_m = bootstrap_candidate_baseline_m_;
    record.bootstrap_candidate_rmse_m = bootstrap_candidate_rmse_m_;
    record.bootstrap_current_sample_inlier_valid =
        bootstrap_current_sample_inlier_valid_;
    record.bootstrap_current_sample_inlier = bootstrap_current_sample_inlier_;
    record.bootstrap_translation_delta_m = bootstrap_translation_delta_m_;
    record.bootstrap_yaw_delta_deg = bootstrap_yaw_delta_deg_;
    record.bootstrap_stable_confirmation_count =
        bootstrap_stable_confirmation_count_;
    const bool temporal_diagnostic_matches_measurement =
        temporal_consistency_diagnostic_.evaluated &&
        temporal_consistency_diagnostic_.query_id == measurement.query_id &&
        temporal_consistency_diagnostic_.stamp == measurement.header.stamp;
    if (temporal_diagnostic_matches_measurement)
    {
        const TemporalConsistencyDiagnostic& temporal =
            temporal_consistency_diagnostic_;
        record.temporal_consistency_evaluated = true;
        record.temporal_reference_valid = temporal.reference_valid;
        record.temporal_reference_query_id = temporal.reference_query_id;
        record.temporal_reference_stamp = temporal.reference_valid ?
            temporal.reference_stamp.toSec() : nan;
        record.temporal_baseline_m = temporal.baseline_m;
        record.temporal_baseline_sufficient = temporal.baseline_sufficient;
        record.temporal_residual_east_m = temporal.reference_valid ?
            temporal.residual_en.x() : nan;
        record.temporal_residual_north_m = temporal.reference_valid ?
            temporal.residual_en.y() : nan;
        record.temporal_residual_m = temporal.residual_m;
        record.temporal_chi2 = temporal.chi2;
        record.temporal_consistent = temporal.consistent;
    }
    record.quality_evidence_evaluated = quality_evidence_diagnostic_.evaluated;
    record.quality_evidence_pass = quality_evidence_diagnostic_.pass;
    record.quality_evidence_score = quality_evidence_diagnostic_.score;
    record.quality_evidence_primary_votes =
        quality_evidence_diagnostic_.primary_votes;
    record.principal_support_evaluated = measurement.principal_support_evaluated;
    record.principal_support_strong = measurement.principal_support_strong;
    output_.writeDiagnostic(record);
}

void LooseVprFusion::writePoseGraphOptimizationAudit(
    const PoseGraphOptimizationSnapshot& snapshot,
    const std::vector<GraphNode>& before_nodes, bool snapshot_committed)
{
    if (!pose_graph_optimization_audit_stream_.is_open()) return;
    for (const GraphNode& before : before_nodes)
    {
        const auto after = std::lower_bound(
            snapshot.graph_nodes.begin(), snapshot.graph_nodes.end(),
            before.odometry.stamp,
            [](const GraphNode& node, const ros::Time& stamp) {
                return node.odometry.stamp < stamp;
            });
        if (after == snapshot.graph_nodes.end() ||
            after->odometry.stamp != before.odometry.stamp)
        {
            continue;
        }
        const std::size_t node_index = static_cast<std::size_t>(
            std::distance(snapshot.graph_nodes.begin(), after));
        std::size_t absolute_constraint_count = 0;
        for (const AbsoluteConstraint& constraint :
             snapshot.absolute_constraints)
        {
            if (constraint.node_index == node_index)
                ++absolute_constraint_count;
        }
        const double delta_east =
            after->global_pose[0] - before.global_pose[0];
        const double delta_north =
            after->global_pose[1] - before.global_pose[1];
        const double delta_yaw = loose_vpr_common::normalizeAngleRadians(
            after->global_pose[2] - before.global_pose[2]);
        const double delta_log_scale =
            after->global_pose[3] - before.global_pose[3];
        pose_graph_optimization_audit_stream_
            << snapshot.request_query_id << '\t' << std::setprecision(12)
            << snapshot.request_stamp.toSec() << '\t'
            << poseGraphOptimizationModeName(snapshot.optimization_mode) << '\t'
            << snapshot.graph_generation << '\t'
            << (snapshot.nonlocal_commit_validated ? 1 : 0) << '\t'
            << (snapshot_committed ? 1 : 0) << '\t'
            << before.odometry.stamp.toSec() << '\t' << node_index << '\t'
            << absolute_constraint_count << '\t'
            << before.global_pose[0] << '\t' << before.global_pose[1] << '\t'
            << before.global_pose[2] << '\t' << before.global_pose[3] << '\t'
            << after->global_pose[0] << '\t' << after->global_pose[1] << '\t'
            << after->global_pose[2] << '\t' << after->global_pose[3] << '\t'
            << delta_east << '\t' << delta_north << '\t'
            << std::hypot(delta_east, delta_north) << '\t'
            << delta_yaw * 180.0 / loose_vpr_common::kPi << '\t'
            << delta_log_scale << '\t'
            << (std::exp(after->global_pose[3]) -
                std::exp(before.global_pose[3])) << '\n';
    }
    pose_graph_optimization_audit_stream_.flush();
}

void LooseVprFusion::writeRecoveryFactors(
    const ros::Time& stamp, const char* stage,
    const std::deque<GraphNode>& nodes,
    const std::vector<AbsoluteConstraint>& constraints,
    const std::vector<WindowRecoveryCandidate>& candidates,
    const std::vector<size_t>& validation_indices) const
{
    if (!config_.output.record_diagnostics || config_.output.diagnostics_file.empty()) return;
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
            [&candidates, &node, &constraint](size_t index) {
                const auto& sample = candidates[index].observation;
                return constraint.query_id == sample.query_id &&
                       node.odometry.stamp == sample.stamp;
            });
        stream << stamp.toSec() << '\t' << stage << '\t'
               << node.odometry.stamp.toSec() << '\t' << constraint.query_id
               << '\t' << static_cast<unsigned>(constraint.candidate_source)
               << '\t' << static_cast<unsigned>(constraint.role)
               << '\t' << constraint.tile_id << '\t'
               << (held_out ? "held_out" : "training_or_retained_history")
               << '\t' << residual.x() << '\t' << residual.y()
               << '\t' << residual.norm() << '\t' << squared_norm
               << '\t' << weight << '\n';
    }
}

}  // namespace loose_vpr_fusion
