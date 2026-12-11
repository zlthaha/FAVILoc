#include "loose_vpr_fusion.h"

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
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <functional>

namespace loose_vpr_fusion
{

namespace
{
constexpr size_t kMaximumRecoveryPositionHints = 3;

FusionConfig runtimeScaleEstimatorConfig(const FusionConfig& config)
{
    FusionConfig runtime_config = config;
    runtime_config.bootstrap.min_baseline_m = runtimeScaleBaselineM(config);
    return runtime_config;
}

}

// ROS lifecycle, normal tracking, pose-graph scheduling and output publishing.
LooseVprFusion::LooseVprFusion(const rclcpp::NodeOptions& options)
    : rclcpp::Node("loose_vpr_fusion", options), config_(loadFusionConfig(*this)),
      pose_graph_(config_),
      bootstrap_estimator_(config_),
      runtime_scale_estimator_(runtimeScaleEstimatorConfig(config_)),
      recovery_estimator_(config_), measurement_adapter_(config_),
      trajectory_(config_)
{
    if (config_.frames.map_frame == config_.frames.vins_frame &&
        !config_.frames.publish_alignment_tf)
    {
        FUSION_WARN("[LooseVprFusion] map_frame and vins_frame are both '%s'; the ENU pose-graph solution is published numerically without a same-frame TF, enabling direct raw/fused RViz comparison",
                 config_.frames.map_frame.c_str());
    }
    // Reset all fusion/alignment state for a new epoch.
    resetAlignmentLocked();
    // Initialize the geodesy and publish the map origin. If a valid first GT pose is available, it takes precedence over the configured fallback and defines the GeographicLib ENU origin.
    initializeGeodesyAndGroundTruth();

    // come from the VIO node.
    odometry_subscriber_ = create_subscription<nav_msgs::msg::Odometry>(
        config_.topics.vio_odometry, rclcpp::QoS(500),
        std::bind(&LooseVprFusion::odometryCallback, this, std::placeholders::_1));
    // Validate Query metadata and synchronize Fusion with VIO epoch changes.come from the query node.
    query_subscriber_ = create_subscription<vpr_loose_msgs::msg::LooseVprQuery>(
        config_.topics.query, rclcpp::QoS(50),
        std::bind(&LooseVprFusion::queryCallback, this, std::placeholders::_1));
    // come from the matcher node.
    measurement_subscriber_ = create_subscription<vpr_loose_msgs::msg::LooseVprMeasurement>(
        config_.topics.measurement, rclcpp::QoS(50),
        std::bind(&LooseVprFusion::measurementCallback, this, std::placeholders::_1));
    fused_odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(
        config_.topics.fused_odometry, rclcpp::QoS(20));
    fused_path_publisher_ = create_publisher<nav_msgs::msg::Path>(
        config_.topics.fused_path, rclcpp::QoS(2).transient_local());
    internal_odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>(
        config_.topics.internal_odometry, rclcpp::QoS(20));
    internal_path_publisher_ = create_publisher<nav_msgs::msg::Path>(
        config_.topics.internal_path, rclcpp::QoS(2).transient_local());
    alignment_publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        config_.topics.alignment, rclcpp::QoS(10));
    status_publisher_ = create_publisher<vpr_loose_msgs::msg::LooseVprFusionStatus>(
        config_.topics.status, rclcpp::QoS(20).transient_local());
    ground_truth_path_publisher_ = create_publisher<nav_msgs::msg::Path>(
        config_.topics.ground_truth_path, rclcpp::QoS(1).transient_local());
    map_origin_publisher_ = create_publisher<sensor_msgs::msg::NavSatFix>(
        config_.topics.map_origin, rclcpp::QoS(1).transient_local());
    transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    output_.initialize(config_.output);
    std::string pose_graph_optimization_audit_file;
    pose_graph_optimization_audit_file = declare_parameter<std::string>(
        "pose_graph_optimization_audit_file", "");
    pose_graph_optimization_audit_start_sec_ = declare_parameter<double>(
        "pose_graph_optimization_audit_start_sec",
        pose_graph_optimization_audit_start_sec_);
    pose_graph_optimization_audit_end_sec_ = declare_parameter<double>(
        "pose_graph_optimization_audit_end_sec",
        pose_graph_optimization_audit_end_sec_);
    if (!pose_graph_optimization_audit_file.empty())
    {
        if (!std::isfinite(pose_graph_optimization_audit_start_sec_) ||
            !std::isfinite(pose_graph_optimization_audit_end_sec_) ||
            pose_graph_optimization_audit_start_sec_ <= 0.0 ||
            pose_graph_optimization_audit_end_sec_ <=
                pose_graph_optimization_audit_start_sec_)
        {
            FUSION_WARN("[LooseVprFusion] pose-graph optimization audit disabled: invalid timestamp window");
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
            FUSION_INFO("[LooseVprFusion] pose-graph optimization audit enabled for %.3f..%.3f s: %s",
                     pose_graph_optimization_audit_start_sec_,
                     pose_graph_optimization_audit_end_sec_,
                     pose_graph_optimization_audit_file.c_str());
        }
    }
    work_timer_ = create_wall_timer(
        std::chrono::milliseconds(5),
        std::bind(&LooseVprFusion::workTimerCallback, this));

    if (!geodesy_.groundTruthPath().poses.empty())
        ground_truth_path_publisher_->publish(geodesy_.groundTruthPath());
    publishMapOrigin();

    {
        std::lock_guard<std::mutex> lock(mutex_);
        publishStatusLocked(now(), vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_NONE,
                            "waiting for first VIO epoch", 0, "");
    }
    optimization_thread_ = std::thread(&LooseVprFusion::optimizationLoop, this);
    FUSION_INFO("Loose VPR fusion ready: odom=%s measurement=%s public=%s internal=%s status=%s smoothing_tau=%.2fs ENU_origin=(%.9f, %.9f, %.3f) source=%s quality_evidence_soft_weighting=%s physical_gate=%.2fm ransac_gate=%.2fm",
             config_.topics.vio_odometry.c_str(), config_.topics.measurement.c_str(),
             config_.topics.fused_odometry.c_str(), config_.topics.internal_odometry.c_str(), config_.topics.status.c_str(),
             config_.output.smoothing_time_constant_sec,
             config_.geodesy.origin_latitude_deg, config_.geodesy.origin_longitude_deg, config_.geodesy.origin_altitude_m,
             geodesy_.originFromGroundTruth() ? "ground_truth" : "configuration",
             config_.measurement.quality_evidence_enabled ? "enabled" : "disabled",
             config_.measurement.physical_residual_gate_m,
             config_.bootstrap.ransac_threshold_m);
    FUSION_INFO("[LooseVprFusion] graph policy: routine=%s propagation_scale=%s scale_bounds=[%.3f, %.3f] log_scale_rw=%.3f/sqrt(s)",
             poseGraphOptimizationModeName(routinePoseGraphMode(config_.pose_graph)),
             config_.pose_graph.window_scale_optimization_enabled ?
                 "optimized-node" : "legacy",
             config_.pose_graph.vio_translation_scale_min,
             config_.pose_graph.vio_translation_scale_max,
             config_.pose_graph.window_scale_optimization_enabled ?
                 config_.pose_graph.window_log_scale_random_walk_per_sqrt_s :
                 config_.pose_graph.vio_log_scale_random_walk_per_sqrt_s);
    FUSION_INFO("[LooseVprFusion] recovery policy: tracking health arms after %zu healthy samples/%.2fm; once armed, predicted residual>%.2fm starts a quarantined probe after %zu samples/%.2fm and requires the same amount of independent global confirmation; epoch bootstrap remains %d samples/%.2fm (local yaw baseline %.2fm, unified per-node-scale recovery)",
             recovery_estimator_.localMinimumSamples(),
             recovery_estimator_.localMinimumBaseline(),
             config_.measurement.physical_residual_gate_m,
             recovery_estimator_.localMinimumSamples(),
             recovery_estimator_.localMinimumBaseline(),
             config_.bootstrap.min_samples,
             config_.bootstrap.min_baseline_m,
             recovery_estimator_.localYawBaseline());
}

LooseVprFusion::~LooseVprFusion()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        optimization_shutdown_ = true;
        optimization_requested_ = false;
    }
    optimization_condition_.notify_all();
    if (optimization_thread_.joinable()) optimization_thread_.join();
}

void LooseVprFusion::writeDiagnosticLocked(const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
                           const Eigen::Vector2d* map_position,
                           double innovation_m, double innovation_chi2,
                           bool accepted, const std::string& detail,
                           const FusionInnovationDiagnostic* innovation_diagnostic,
                           const Observation* observation)
{
    if (!output_.hasDiagnosticsFile()) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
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

    FusionDiagnosticRecord record;
    record.timestamp = fusionSeconds(measurement.header.stamp);
    record.query_id = measurement.query_id;
    record.source = measurement.candidate_source;
    record.observation_role = observation ?
        observationRoleName(observation->role) :
        ((measurement.candidate_source ==
              vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL) ?
             (!initialized_ ? "anchor" :
                 (global_recovery_required_ || global_probe_active_ ?
                      "recovery" : "unknown")) :
             (measurement.candidate_source ==
                  vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION ?
                  "instant_vpr" : "unknown"));
    record.matcher_status = measurement.status;
    record.tile_id = measurement.tile_id;
    record.prediction_valid = measurement.fused_prediction_valid;
    record.predicted_east_m = measurement.fused_prediction_valid ?
        measurement.fused_prediction_east_m : nan;
    record.predicted_north_m = measurement.fused_prediction_valid ?
        measurement.fused_prediction_north_m : nan;
    record.predicted_tile_id = measurement.predicted_tile_id;
    record.predicted_tile_distance_m = measurement.fused_prediction_valid ?
        measurement.predicted_tile_distance_m : nan;
    record.measurement_east_m = map_position ? map_position->x() : nan;
    record.measurement_north_m = map_position ? map_position->y() : nan;
    record.innovation_m = innovation_m;
    record.innovation_chi2 = innovation_chi2;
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
    record.matcher_processing_sec = fusionSeconds(measurement.processing_time);
    record.associated_odometry_stamp = observation ?
        observation->stamp.seconds() : nan;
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
                 vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID &&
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
    record.accepted = accepted;
    record.recovery_required = global_recovery_required_;
    record.global_probe_active = global_probe_active_;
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
    record.tracking_scale_proposal_valid = tracking_scale_proposal_valid_;
    record.tracking_scale_sample_count = tracking_scale_observations_.size();
    record.tracking_scale_validation_count =
        tracking_scale_validation_observations_.size();
    record.tracking_scale_contradiction_count =
        tracking_scale_contradiction_observations_.size();
    record.tracking_scale_proposal_scale = tracking_scale_proposal_valid_ ?
        tracking_scale_proposal_scale_ : nan;
    record.tracking_scale_raw_scale = tracking_scale_proposal_valid_ ?
        tracking_scale_proposal_raw_scale_ : nan;
    record.tracking_scale_raw_sigma = tracking_scale_proposal_valid_ ?
        tracking_scale_proposal_raw_sigma_ : nan;
    record.tracking_scale_prior = tracking_scale_proposal_valid_ ?
        tracking_scale_proposal_prior_scale_ : nan;
    record.tracking_scale_prior_sigma = tracking_scale_proposal_valid_ ?
        tracking_scale_proposal_prior_sigma_ : nan;
    record.tracking_scale_posterior_sigma = tracking_scale_proposal_valid_ ?
        tracking_scale_proposal_posterior_sigma_ : nan;
    record.tracking_scale_proposal_baseline_m = tracking_scale_proposal_valid_ ?
        tracking_scale_proposal_baseline_m_ : nan;
    record.tracking_scale_proposal_rmse_m = tracking_scale_proposal_valid_ ?
        tracking_scale_proposal_rmse_m_ : nan;
    record.tracking_scale_proposal_first_stamp = tracking_scale_proposal_valid_ &&
        tracking_scale_proposal_first_stamp_.nanoseconds() != 0 ?
        tracking_scale_proposal_first_stamp_.seconds() : nan;
    record.tracking_scale_proposal_last_stamp = tracking_scale_proposal_valid_ &&
        tracking_scale_proposal_last_stamp_.nanoseconds() != 0 ?
        tracking_scale_proposal_last_stamp_.seconds() : nan;
    const TrackingScaleLocalShadowDiagnostic& local_scale_shadow =
        tracking_scale_local_shadow_diagnostic_;
    record.local_pair_scale_evaluated = local_pair_scale_diagnostic_.evaluated;
    record.local_pair_scale_valid = local_pair_scale_diagnostic_.valid;
    record.local_pair_scale_geometric_pair_count =
        local_pair_scale_diagnostic_.geometric_pair_count;
    record.local_pair_scale_covariance_rejected_count =
        local_pair_scale_diagnostic_.covariance_rejected_count;
    record.local_pair_scale_sample_count = local_pair_scale_diagnostic_.sample_count;
    record.local_pair_scale_median = local_pair_scale_diagnostic_.median_scale;
    record.local_pair_scale_log_mad = local_pair_scale_diagnostic_.log_mad;
    record.local_pair_scale_minimum_baseline_sigma =
        local_pair_scale_diagnostic_.minimum_baseline_sigma;
    record.local_pair_scale_propagated = local_pair_scale_diagnostic_.propagated_scale;
    const bool local_scale_shadow_matches_measurement =
        local_scale_shadow.evaluated &&
        local_scale_shadow.query_id == measurement.query_id &&
        local_scale_shadow.stamp == rclcpp::Time(measurement.header.stamp);
    record.tracking_scale_local_shadow_evaluated =
        local_scale_shadow_matches_measurement;
    record.tracking_scale_local_shadow_valid =
        local_scale_shadow_matches_measurement && local_scale_shadow.valid;
    if (local_scale_shadow_matches_measurement)
    {
        record.tracking_scale_local_shadow_sample_count =
            local_scale_shadow.sample_count;
        record.tracking_scale_local_shadow_unique_tile_count =
            local_scale_shadow.unique_tile_count;
        record.tracking_scale_local_shadow_scale = local_scale_shadow.scale;
        record.tracking_scale_local_shadow_raw_scale =
            local_scale_shadow.raw_scale;
        record.tracking_scale_local_shadow_raw_log_scale_sigma =
            local_scale_shadow.raw_log_scale_sigma;
        record.tracking_scale_local_shadow_posterior_sigma =
            local_scale_shadow.posterior_sigma;
        record.tracking_scale_local_shadow_baseline_m =
            local_scale_shadow.baseline_m;
        record.tracking_scale_local_shadow_path_length_m =
            local_scale_shadow.path_length_m;
        record.tracking_scale_local_shadow_time_span_sec =
            local_scale_shadow.time_span_sec;
        record.tracking_scale_local_shadow_rmse_m =
            local_scale_shadow.rmse_m;
        record.tracking_scale_local_shadow_maximum_path_length_m =
            local_scale_shadow.maximum_path_length_m;
        record.tracking_scale_local_shadow_source_baseline_m =
            local_scale_shadow.source_baseline_m;
        record.tracking_scale_local_shadow_source_path_length_m =
            local_scale_shadow.source_path_length_m;
        record.tracking_scale_local_shadow_vs_source_drift_m =
            local_scale_shadow.local_vs_source_drift_m;
        record.tracking_scale_local_shadow_latest_observation_residual_m =
            local_scale_shadow.latest_observation_residual_m;
        record.tracking_scale_local_shadow_latest_observation_inlier =
            local_scale_shadow.latest_observation_inlier;
    }
    record.tracking_scale_commit_valid = tracking_scale_commit_.valid;
    record.tracking_scale_previous_committed = tracking_scale_commit_.valid ?
        std::exp(tracking_scale_commit_.previous_log_scale) : nan;
    record.tracking_scale_latest_committed = tracking_scale_commit_.valid ?
        std::exp(tracking_scale_commit_.committed_log_scale) : nan;
    record.tracking_scale_commit_stamp = tracking_scale_commit_.valid &&
        tracking_scale_commit_.stamp.nanoseconds() != 0 ?
        tracking_scale_commit_.stamp.seconds() : nan;
    record.routine_graph_mode =
        poseGraphOptimizationModeName(routine_pose_graph_optimization_mode_);
    record.global_g_east_m = global_alignment_valid_ ? global_alignment_.state(0) : nan;
    record.global_g_north_m = global_alignment_valid_ ? global_alignment_.state(1) : nan;
    record.global_g_yaw_deg = global_alignment_valid_ ?
        global_alignment_.state(2) * 180.0 / loose_vpr_common::kPi : nan;
    record.local_c_east_m = local_correction_valid ? local_correction.state(0) : nan;
    record.local_c_north_m = local_correction_valid ? local_correction.state(1) : nan;
    record.local_c_yaw_deg = local_correction_valid ?
        local_correction.state(2) * 180.0 / loose_vpr_common::kPi : nan;
    record.bootstrap_reason =
        bootstrapSolveReasonName(bootstrap_diagnostic_reason_);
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
        temporal_consistency_diagnostic_.stamp ==
            rclcpp::Time(measurement.header.stamp);
    if (temporal_diagnostic_matches_measurement)
    {
        const TemporalConsistencyDiagnostic& temporal =
            temporal_consistency_diagnostic_;
        record.temporal_consistency_evaluated = true;
        record.temporal_reference_valid = temporal.reference_valid;
        record.temporal_reference_query_id = temporal.reference_query_id;
        record.temporal_reference_stamp = temporal.reference_valid ?
            temporal.reference_stamp.seconds() : nan;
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
    record.detail = detail;
    if (tracking_scale_global_confirmation_active_ &&
        pending_tracking_scale_confirmation_.valid)
    {
        record.tracking_scale_confirmation_chi2_delta =
            pending_tracking_scale_confirmation_.current_chi2_sum -
            pending_tracking_scale_confirmation_.candidate_chi2_sum;
        record.tracking_scale_confirmation_sample_count =
            pending_tracking_scale_confirmation_.likelihood_sample_count;
        record.tracking_scale_confirmation_candidate_support_count =
            tracking_scale_global_support_observations_.size();
        record.tracking_scale_confirmation_current_support_count =
            tracking_scale_current_support_observations_.size();
    }
    output_.writeDiagnostic(record);
}

void LooseVprFusion::publishMapOrigin() const
{
    sensor_msgs::msg::NavSatFix origin;
    origin.header.stamp = now();
    origin.header.frame_id = config_.frames.map_frame;
    origin.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    origin.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    origin.latitude = config_.geodesy.origin_latitude_deg;
    origin.longitude = config_.geodesy.origin_longitude_deg;
    origin.altitude = config_.geodesy.origin_altitude_m;
    origin.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    map_origin_publisher_->publish(origin);
}

void LooseVprFusion::evaluateTemporalConsistencyLocked(
    const Observation& observation,
    const Eigen::Matrix2d& effective_covariance_en,
    double vio_translation_scale)
{
    if (!global_alignment_valid_) return;
    temporal_consistency_diagnostic_ =
        measurement_adapter_.evaluateTemporalConsistency(
            temporal_consistency_reference_, observation,
            effective_covariance_en, global_alignment_.state(2),
            vio_translation_scale);
}

void LooseVprFusion::updateTemporalConsistencyReferenceLocked(
    const Observation& observation,
    const Eigen::Matrix2d& effective_covariance_en,
    double vio_translation_scale)
{
    // Keep a spatially independent anchor so consecutive rows measure a
    // meaningful displacement instead of frame-to-frame noise.
    if (temporal_consistency_reference_.valid &&
        (observation.camera_position_v -
             temporal_consistency_reference_.observation.camera_position_v)
                .norm() < config_.bootstrap.min_sample_separation_m)
    {
        return;
    }
    temporal_consistency_reference_.valid = true;
    temporal_consistency_reference_.observation = observation;
    temporal_consistency_reference_.effective_covariance_en =
        effective_covariance_en;
    temporal_consistency_reference_.vio_translation_scale =
        vio_translation_scale;
}

void LooseVprFusion::updateRecoverySearchReferenceLocked(
    const Observation& observation, const GraphNode& measurement_node,
    bool independently_validated)
{
    // This is a retrieval reference, never an innovation anchor. Ordinary
    // accepted factors may refresh it only in healthy tracking; quarantined
    // samples and recovery hints must not move the physical search region.
    if (!initialized_ || (!independently_validated &&
            (global_recovery_required_ || global_probe_active_)) ||
        observation.stamp.nanoseconds() == 0 ||
        (recovery_search_reference_.valid &&
         observation.stamp < recovery_search_reference_.stamp))
        return;

    const double yaw = loose_vpr_common::normalizeAngleRadians(
        measurement_node.global_pose[2] -
        loose_vpr_common::quaternionYawRadians(
            measurement_node.odometry.orientation_vb));
    const double scale = std::exp(measurement_node.global_pose[3]);
    if (!observation.camera_position_v.allFinite() ||
        !measurement_node.odometry.position_v.allFinite() ||
        !observation.map_position_en.allFinite() ||
        !observation.body_to_camera_translation.allFinite() ||
        !std::isfinite(yaw) || !std::isfinite(scale) || scale <= 0.0)
        return;

    RecoverySearchReference reference;
    reference.valid = true;
    reference.stamp = observation.stamp;
    reference.camera_position_v = observation.camera_position_v;
    reference.body_position_v = measurement_node.odometry.position_v.head<2>();
    reference.camera_position_en = observation.map_position_en;
    reference.body_to_camera_translation =
        observation.body_to_camera_translation;
    reference.alignment_yaw_rad = yaw;
    reference.vio_translation_scale = scale;
    recovery_search_reference_ = reference;
}

void LooseVprFusion::fillRecoverySearchStatusLocked(
    vpr_loose_msgs::msg::LooseVprFusionStatus* status) const
{
    status->recovery_search_valid = false;
    status->recovery_search_stamp = fusionTimeFromSeconds(0);
    status->recovery_search_reference_stamp = fusionTimeFromSeconds(0);
    status->recovery_search_east_m =
        std::numeric_limits<double>::quiet_NaN();
    status->recovery_search_north_m =
        std::numeric_limits<double>::quiet_NaN();
    if (!initialized_ || !have_epoch_ ||
        !recovery_search_reference_.valid || odometry_history_.empty())
        return;
    const OdomSample& current = odometry_history_.back();
    const RecoverySearchReference& reference = recovery_search_reference_;
    if (current.stamp.nanoseconds() == 0 || current.stamp < reference.stamp ||
        !current.position_v.allFinite() ||
        !current.orientation_vb.coeffs().allFinite() ||
        current.orientation_vb.norm() < 0.5)
        return;
    const Eigen::Vector3d current_lever_v =
        current.orientation_vb.normalized().toRotationMatrix() *
            reference.body_to_camera_translation;
    const Eigen::Vector2d reference_lever_v =
        reference.camera_position_v - reference.body_position_v;
    // Local VIO scale corrects body translation, not the physical metric
    // extrinsic. In particular, a pure rotation must never scale the camera
    // lever-arm displacement merely because VIO translation scale is wrong.
    const Eigen::Vector2d predicted_camera_en =
        reference.camera_position_en +
            loose_vpr_common::rotationMatrix2d(reference.alignment_yaw_rad) *
                (reference.vio_translation_scale *
                     (current.position_v.head<2>() - reference.body_position_v) +
                 current_lever_v.head<2>() - reference_lever_v);
    if (!predicted_camera_en.allFinite()) return;
    status->recovery_search_valid = true;
    status->recovery_search_stamp = current.stamp;
    status->recovery_search_reference_stamp = reference.stamp;
    status->recovery_search_east_m = predicted_camera_en.x();
    status->recovery_search_north_m = predicted_camera_en.y();
}

void LooseVprFusion::initializeGeodesyAndGroundTruth()
{
    geodesy_.initialize(&config_.geodesy, config_.frames.map_frame);
    declare_parameter<double>("effective_map_origin_latitude_deg",
                              config_.geodesy.origin_latitude_deg);
    declare_parameter<double>("effective_map_origin_longitude_deg",
                              config_.geodesy.origin_longitude_deg);
    declare_parameter<double>("effective_map_origin_altitude_m",
                              config_.geodesy.origin_altitude_m);
    declare_parameter<std::string>(
        "enu_origin_source", geodesy_.originFromGroundTruth() ?
            "ground_truth" : "configuration");
}

void LooseVprFusion::resetAlignmentLocked()
{
    ++pose_graph_generation_;
    optimization_requested_ = false;
    optimization_request_nonlocal_commit_validated_ = false;
    alignment_ = Alignment();
    global_alignment_ = Alignment();
    global_alignment_valid_ = false;
    pending_bootstrap_alignment_ = Alignment();
    pending_bootstrap_scale_ = 1.0;
    pending_bootstrap_alignment_valid_ = false;
    bootstrap_stable_confirmation_count_ = 0;
    initialized_ = false;
    last_measurement_stamp_ = fusionTimeFromSeconds(0);
    last_tile_constraint_stamp_.clear();
    last_tile_constraint_camera_position_v_.clear();
    bootstrap_observations_.clear();
    bootstrap_inlier_count_ = 0;
    bootstrap_baseline_m_ = 0.0;
    bootstrap_rmse_m_ = std::numeric_limits<double>::quiet_NaN();
    bootstrap_committed_scale_ = 1.0;
    bootstrap_diagnostic_reason_ = BootstrapSolveReason::kNotEvaluated;
    bootstrap_candidate_inlier_count_ = 0;
    bootstrap_candidate_unique_tile_count_ = 0;
    bootstrap_candidate_baseline_m_ = 0.0;
    bootstrap_candidate_rmse_m_ = std::numeric_limits<double>::quiet_NaN();
    bootstrap_current_sample_inlier_valid_ = false;
    bootstrap_current_sample_inlier_ = false;
    bootstrap_translation_delta_m_ = std::numeric_limits<double>::quiet_NaN();
    bootstrap_yaw_delta_deg_ = std::numeric_limits<double>::quiet_NaN();
    temporal_consistency_reference_ = TemporalConsistencyReference();
    recovery_search_reference_ = RecoverySearchReference();
    temporal_consistency_diagnostic_ = TemporalConsistencyDiagnostic();
    quality_evidence_diagnostic_ = QualityEvidenceResult();
    tracking_scale_local_shadow_diagnostic_ =
        TrackingScaleLocalShadowDiagnostic();
    local_pair_scale_diagnostic_ = LocalPairScaleDiagnostic();
    tracking_scale_local_shadow_observations_.clear();
    local_pair_scale_observations_.clear();
    local_propagation_scale_valid_ = false;
    local_propagation_log_scale_ = 0.0;
    local_propagation_log_scale_variance_ =
        std::numeric_limits<double>::infinity();
    local_propagation_scale_stamp_ = fusionTimeFromSeconds(0);
    local_propagation_scale_query_id_ = 0;
    resetMetricPredictorLocked();
    tracking_scale_change_evidence_.clear();
    local_scale_jump_evidence_.clear();

    last_innovation_chi2_ = std::numeric_limits<double>::quiet_NaN();
    accepted_measurement_count_ = 0;
    rejected_measurement_count_ = 0;
    dropped_no_odom_count_ = 0;
    matcher_failure_count_ = 0;
    consecutive_matcher_failures_ = 0;
    clearInnovationRejectionEvidenceLocked();
    global_recovery_required_ = false;
    global_probe_active_ = false;
    global_probe_observations_.clear();
    global_probe_local_observations_.clear();
    clearTrackingScaleGlobalConfirmationLocked();
    tracking_scale_global_anchor_valid_ = false;
    tracking_scale_global_anchor_scale_ = 1.0;
    clearGlobalProbeHypothesisLocked();
    clearTrackingHealthMonitorLocked();
    tracking_health_monitor_armed_ = false;
    recovery_hint_observations_.clear();
    window_recovery_candidates_.clear();
    window_recovery_first_stamp_ = fusionTimeFromSeconds(0);
    recovery_output_convergence_active_ = false;
    recovery_scale_required_ = false;
    routine_pose_graph_optimization_mode_ =
        routinePoseGraphMode(config_.pose_graph);
    initialization_sim2_window_active_ = false;
    initialization_window_scale_active_ = false;
    adaptive_sim2_tracking_active_ = false;
    adaptive_sim2_scale_transition_first_stamp_ = fusionTimeFromSeconds(0);
    adaptive_sim2_latest_log_scale_prior_ =
        std::numeric_limits<double>::quiet_NaN();
    adaptive_sim2_latest_log_scale_sigma_ =
        std::numeric_limits<double>::quiet_NaN();
    resetTrackingScaleProposalLocked("", false);
    clearTrackingScaleCommitLocked();
    scale_belief_valid_ = false;
    scale_belief_log_mean_ = 0.0;
    scale_belief_log_variance_ =
        config_.pose_graph.vio_initial_log_scale_sigma * config_.pose_graph.vio_initial_log_scale_sigma;
    scale_belief_stamp_ = fusionTimeFromSeconds(0);
    graph_nodes_.clear();
    absolute_constraints_.clear();
    marginalization_prior_ = MarginalizationPrior();
    frozen_boundary_node_ = GraphNode();
    frozen_boundary_node_valid_ = false;
    frozen_path_.poses.clear();
    frozen_path_.header.frame_id = config_.frames.map_frame;
    last_absolute_constraint_stamp_ = fusionTimeFromSeconds(0);
    last_absolute_constraint_distance_m_ = 0.0;
    fused_path_.poses.clear();
    fused_path_.header.frame_id = config_.frames.map_frame;
    internal_path_.poses.clear();
    internal_path_.header.frame_id = config_.frames.map_frame;
    smoothed_output_state_ = SmoothedOutputState();
}

void LooseVprFusion::resetMetricPredictorLocked()
{
    metric_predictor_valid_ = false;
    metric_predictor_stamp_ = fusionTimeFromSeconds(0);
    metric_predictor_last_absolute_valid_ = false;
    metric_predictor_last_absolute_stamp_ = fusionTimeFromSeconds(0);
    metric_predictor_last_absolute_position_en_.setZero();
    metric_predictor_anchor_vio_valid_ = false;
    metric_predictor_anchor_camera_position_v_.setZero();
    metric_predictor_anchor_alignment_yaw_rad_ = 0.0;
    scale_jump_last_candidate_valid_ = false;
    scale_jump_last_candidate_scale_ = 1.0;
}

void LooseVprFusion::initializeMetricPredictorLocked(
    const OdomSample& odometry, double initial_scale)
{
    resetMetricPredictorLocked();
    if (!std::isfinite(initial_scale) || initial_scale <= 0.0) return;
    metric_predictor_valid_ = true;
    metric_predictor_stamp_ = odometry.stamp;
}

void LooseVprFusion::updateMetricPredictorFromAcceptedVprLocked(
    const Observation& observation, const GraphNode& measurement_node,
    bool update_anchor)
{
    if (!config_.pose_graph.se2_only_graph_enabled ||
        !metric_predictor_valid_ || !observation.map_position_en.allFinite())
        return;

    // Absolute constraints are expressed as pose + rotated camera offset =
    // map position.  Convert the accepted VPR observation to a camera/world
    // position before updating the relative-motion anchor.
    const Eigen::Vector2d rotated_offset =
        loose_vpr_common::rotationMatrix2d(measurement_node.global_pose[2]) *
        observation.camera_offset_body_heading;
    const Eigen::Vector2d camera_position =
        observation.map_position_en - rotated_offset;

    if (update_anchor)
    {
        metric_predictor_last_absolute_position_en_ = camera_position;
        metric_predictor_last_absolute_stamp_ = observation.stamp;
        metric_predictor_last_absolute_valid_ = true;
        const double vio_yaw = loose_vpr_common::quaternionYawRadians(
            measurement_node.odometry.orientation_vb);
        metric_predictor_anchor_camera_position_v_ = observation.camera_position_v;
        metric_predictor_anchor_alignment_yaw_rad_ =
            loose_vpr_common::normalizeAngleRadians(
                measurement_node.global_pose[2] - vio_yaw);
        metric_predictor_anchor_vio_valid_ =
            observation.camera_position_v.allFinite() &&
            std::isfinite(metric_predictor_anchor_alignment_yaw_rad_);
    }
}

void LooseVprFusion::resetMetricPredictorAfterRecoveryLocked(
    const Observation& observation, const GraphNode& measurement_node)
{
    const Eigen::Vector2d camera_position =
        observation.map_position_en -
        loose_vpr_common::rotationMatrix2d(measurement_node.global_pose[2]) *
            observation.camera_offset_body_heading;
    metric_predictor_last_absolute_position_en_ = camera_position;
    metric_predictor_last_absolute_stamp_ = observation.stamp;
    metric_predictor_last_absolute_valid_ = true;
    metric_predictor_anchor_camera_position_v_ = observation.camera_position_v;
    const double vio_yaw = loose_vpr_common::quaternionYawRadians(
        measurement_node.odometry.orientation_vb);
    metric_predictor_anchor_alignment_yaw_rad_ =
        loose_vpr_common::normalizeAngleRadians(
            measurement_node.global_pose[2] - vio_yaw);
    metric_predictor_anchor_vio_valid_ =
        observation.camera_position_v.allFinite() &&
        std::isfinite(metric_predictor_anchor_alignment_yaw_rad_);
}

double LooseVprFusion::sameTileCovarianceInflationLocked(
    const Observation& observation, double* delta_sec, double* baseline_m,
    std::size_t* independent_tile_count) const
{
    const auto it = last_tile_constraint_stamp_.find(observation.tile_id);
    if (it == last_tile_constraint_stamp_.end())
    {
        if (delta_sec) *delta_sec = std::numeric_limits<double>::quiet_NaN();
        if (baseline_m) *baseline_m = std::numeric_limits<double>::quiet_NaN();
        if (independent_tile_count) *independent_tile_count = 0;
        return 1.0;
    }

    const double dt = std::max(0.0,
        std::abs((observation.stamp - it->second).seconds()));
    double baseline = 0.0;
    const auto position_it =
        last_tile_constraint_camera_position_v_.find(observation.tile_id);
    if (position_it != last_tile_constraint_camera_position_v_.end())
        baseline = (observation.camera_position_v - position_it->second).norm();

    // Count distinct tiles represented by recent graph factors.  This is a
    // conservative proxy for independent spatial support; the candidate tile
    // itself is excluded from the count.
    std::unordered_set<std::string> support_tiles;
    const double horizon_sec = std::max(
        4.0 * config_.measurement.same_tile_min_interval_sec, 8.0);
    for (const AbsoluteConstraint& constraint : absolute_constraints_)
    {
        if (constraint.tile_id == observation.tile_id ||
            constraint.node_index >= graph_nodes_.size())
            continue;
        const double age = (observation.stamp -
                            graph_nodes_[constraint.node_index].odometry.stamp).seconds();
        if (age >= 0.0 && age <= horizon_sec)
            support_tiles.insert(constraint.tile_id);
    }
    if (delta_sec) *delta_sec = dt;
    if (baseline_m) *baseline_m = baseline;
    if (independent_tile_count) *independent_tile_count = support_tiles.size();
    const double baseline_reference_m = std::max(
        4.0 * config_.bootstrap.min_sample_separation_m,
        2.0 * config_.bootstrap.min_pair_baseline_m);
    return adaptiveSameTileCovarianceInflation(
        config_.measurement, dt, baseline, support_tiles.size(),
        baseline_reference_m);
}

uint8_t LooseVprFusion::fusionStateLocked() const
{
    if (!have_epoch_) return vpr_loose_msgs::msg::LooseVprFusionStatus::STATE_WAITING_FOR_EPOCH;
    if (!initialized_) return vpr_loose_msgs::msg::LooseVprFusionStatus::STATE_BOOTSTRAP_COLLECTING;
    if (global_recovery_required_)
        return vpr_loose_msgs::msg::LooseVprFusionStatus::STATE_GLOBAL_RECOVERY;
    if (global_probe_active_)
        return vpr_loose_msgs::msg::LooseVprFusionStatus::STATE_GLOBAL_PROBE;
    return vpr_loose_msgs::msg::LooseVprFusionStatus::STATE_ALIGNED;
}

void LooseVprFusion::publishStatusLocked(const rclcpp::Time& stamp, uint8_t event, const std::string& detail,
                         uint64_t query_id, const std::string& tile_id)
{
    vpr_loose_msgs::msg::LooseVprFusionStatus status;
    status.header.stamp = stamp;
    status.header.frame_id = config_.frames.map_frame;
    status.contract_version = vpr_loose_msgs::msg::LooseVprFusionStatus::CONTRACT_VERSION;
    status.vio_epoch = vio_epoch_;
    status.state = fusionStateLocked();
    status.event = event;
    status.event_detail = detail;
    status.query_id = query_id;
    status.tile_id = tile_id;
    status.bootstrap_sample_count = static_cast<uint32_t>(bootstrap_observations_.size());
    status.bootstrap_inlier_count = bootstrap_inlier_count_;
    status.bootstrap_unique_tile_count = static_cast<uint32_t>(
        bootstrap_estimator_.uniqueTileCount(bootstrap_observations_));
    status.bootstrap_baseline_m = bootstrap_baseline_m_;
    status.bootstrap_rmse_m = bootstrap_rmse_m_;
    status.innovation_chi2 = last_innovation_chi2_;
    status.accepted_measurement_count = accepted_measurement_count_;
    status.rejected_measurement_count = rejected_measurement_count_;
    status.dropped_no_odom_count = dropped_no_odom_count_;
    status.matcher_failure_count = matcher_failure_count_;
    status.vio_translation_scale = graph_nodes_.empty() ? 1.0 :
        std::exp(graph_nodes_.back().global_pose[3]);
    status.global_recovery_required = global_recovery_required_;
    status.global_probe_required = global_probe_active_;
    status.consecutive_matcher_failures = consecutive_matcher_failures_;
    status.consecutive_innovation_rejections = consecutive_innovation_rejections_;
    status.global_recovery_sample_count = static_cast<uint32_t>(
        window_recovery_candidates_.size());
    status.global_probe_sample_count = static_cast<uint32_t>(
        global_probe_observations_.size());
    const std::vector<RecoveryPositionHypothesis> recovery_hints =
        recovery_estimator_.recoveryPositionHypotheses(
            recovery_hint_observations_, kMaximumRecoveryPositionHints);
    status.recovery_hint_count = static_cast<uint32_t>(recovery_hints.size());
    for (const RecoveryPositionHypothesis& hint : recovery_hints)
    {
        status.recovery_hint_east_correction_m.push_back(
            hint.correction_en.x());
        status.recovery_hint_north_correction_m.push_back(
            hint.correction_en.y());
        status.recovery_hint_sigma_m.push_back(std::max(
            config_.measurement.minimum_sigma_m,
            std::sqrt(std::max(
                hint.covariance_en(0, 0), hint.covariance_en(1, 1)))));
        status.recovery_hint_support_count.push_back(
            static_cast<uint32_t>(hint.support_count));
        status.recovery_hint_baseline_m.push_back(hint.support_baseline_m);
    }
    status.recovery_output_convergence_active =
        recovery_output_convergence_active_;
    status.seconds_since_last_absolute = -1.0;
    status.distance_since_last_absolute_m = -1.0;
    if (initialized_ && last_absolute_constraint_stamp_.nanoseconds() != 0)
    {
        status.seconds_since_last_absolute = std::max(
            0.0, (stamp - last_absolute_constraint_stamp_).seconds());
        if (!graph_nodes_.empty())
        {
            status.distance_since_last_absolute_m = std::max(
                0.0, graph_nodes_.back().cumulative_distance_m -
                     last_absolute_constraint_distance_m_);
        }
    }
    trajectory_.fillAlignmentPose(&status.alignment, alignment_, initialized_);
    fillRecoverySearchStatusLocked(&status);
    status_publisher_->publish(status);
}

Alignment LooseVprFusion::alignmentFromGlobalPoseLocked(
    const OdomSample& odometry,
    const std::array<double, kGraphStateSize>& global_pose) const
{
    return trajectory_.alignmentFromGlobalPose(
        odometry, global_pose, global_alignment_,
        global_alignment_valid_, alignment_);
}

void LooseVprFusion::rebuildInternalPathLocked()
{
    trajectory_.rebuildInternalPath(
        frozen_path_, graph_nodes_, &internal_path_);
}

bool LooseVprFusion::marginalizeOldestGraphNodeLocked()
{
    GraphNode marginalized_node;
    if (!pose_graph_.marginalizeOldest(
            &graph_nodes_, &absolute_constraints_,
            &marginalization_prior_, &marginalized_node))
    {
        return false;
    }
    frozen_path_.poses.push_back(trajectory_.graphNodePose(marginalized_node));
    frozen_boundary_node_ = marginalized_node;
    frozen_boundary_node_valid_ = true;
    return true;
}

void LooseVprFusion::trimPoseGraphLocked()
{
    //if the number of graph nodes exceeds the maximum allowed, marginalize the oldest node until within limit
    while (static_cast<int>(graph_nodes_.size()) > config_.pose_graph.max_nodes)
    {
        if (!marginalizeOldestGraphNodeLocked())
        {
            FUSION_ERROR_THROTTLE(1.0,
                "[LooseVprFusion] cannot marginalize oldest pose-graph node; retain it rather than lose the fixed-lag boundary prior");
            break;
        }
    }
    pruneWindowRecoveryCandidatesLocked();
    while (static_cast<int>(frozen_path_.poses.size() + graph_nodes_.size()) > config_.output.path_max_poses &&
           !frozen_path_.poses.empty())
    {
        frozen_path_.poses.erase(frozen_path_.poses.begin());
    }
}

void LooseVprFusion::initializePoseGraphLocked(
    const OdomSample& odometry, const Alignment& alignment,
    double initial_scale, double initial_log_scale_variance,
    const std::vector<size_t>& bootstrap_inliers)
{
    if (!std::isfinite(initial_scale) || initial_scale <= 0.0 ||
        !std::isfinite(initial_log_scale_variance) ||
        initial_log_scale_variance <= 0.0)
    {
        throw std::invalid_argument("invalid bootstrap scale or variance");
    }
    ++pose_graph_generation_;
    optimization_requested_ = false;
    optimization_request_nonlocal_commit_validated_ = false;
    graph_nodes_.clear();
    absolute_constraints_.clear();
    frozen_path_.poses.clear();
    frozen_boundary_node_ = GraphNode();
    frozen_boundary_node_valid_ = false;

    /* The long-baseline bootstrap delays publication on purpose.  Seed the
    new graph from the earliest retained odometry in this epoch and then
    replay all optimized VIO states, instead of starting the fused path
    only at the final bootstrap observation. */
    const OdomSample& first_odometry =
        odometry_history_.empty() ? odometry : odometry_history_.front();
    const double vio_yaw = loose_vpr_common::quaternionYawRadians(first_odometry.orientation_vb);
    const Eigen::Vector2d global_position = initial_scale *
        loose_vpr_common::rotationMatrix2d(alignment.state(2)) *
        first_odometry.position_v.head<2>() + alignment.state.head<2>();
    // Construct the first graph node from the earliest retained odometry and the global pose implied by the bootstrap alignment.
    GraphNode node;
    node.odometry = first_odometry;
    node.global_pose = {{global_position.x(), global_position.y(),
                         loose_vpr_common::normalizeAngleRadians(vio_yaw + alignment.state(2)),
                         std::log(initial_scale)}};
    graph_nodes_.push_back(node);

    initializeMetricPredictorLocked(first_odometry, initial_scale);
    // The routine SE(2) graph has no optimized scale degree of freedom. Seed
    // its external causal VIO-translation scale from the bootstrap Sim(2).
    local_propagation_scale_valid_ = true;
    local_propagation_log_scale_ = std::log(initial_scale);
    local_propagation_log_scale_variance_ = initial_log_scale_variance;
    local_propagation_scale_stamp_ = first_odometry.stamp;
    local_propagation_scale_query_id_ = 0;

    // update the scale.
    updateScaleBeliefLocked(
        std::log(initial_scale), initial_log_scale_variance,
        first_odometry.stamp);
    tracking_scale_global_anchor_valid_ = true;
    tracking_scale_global_anchor_scale_ = initial_scale;

    // Calculate the marginalization prior for the first node, which is used to constrain the pose graph optimization.
    if (!pose_graph_.initializeMarginalizationPrior(
            node, alignment, initial_log_scale_variance,
            &marginalization_prior_))
        throw std::runtime_error("failed to initialize pose-graph marginalization prior");

    for (const OdomSample& sample : odometry_history_)
    {
        if (sample.stamp <= first_odometry.stamp) continue;
        if (!appendPropagatedGraphNodeLocked(sample))
            throw std::runtime_error("failed to replay bootstrap VIO history into pose graph");
    }
    // A measurement may be processed before its source odometry has been
    // inserted into the retained deque only in synthetic/direct calls.
    if (graph_nodes_.back().odometry.stamp < odometry.stamp &&
        !appendPropagatedGraphNodeLocked(odometry))
    {
        throw std::runtime_error("failed to append bootstrap measurement odometry");
    }
    alignment_ = alignmentFromGlobalPoseLocked(
        graph_nodes_.back().odometry, graph_nodes_.back().global_pose);
    rebuildInternalPathLocked();
    fused_path_ = internal_path_;
    for (const geometry_msgs::msg::PoseStamped& pose : fused_path_.poses)
        output_.writeResultPose(pose);
    output_.flushResult();
}

bool LooseVprFusion::appendPropagatedGraphNodeLocked(const OdomSample& odometry)
{
    if (graph_nodes_.empty()) return false;
    if (odometry.stamp == graph_nodes_.back().odometry.stamp)
    {
        graph_nodes_.back().odometry = odometry;
        return true;
    }
    if (odometry.stamp < graph_nodes_.back().odometry.stamp) return false;

    // A rolling local scale changes only the outgoing edge at the first VIO
    // sample after its evidence stamp.  Earlier states and the long-baseline
    // scale belief are left untouched.  This makes local scale a causal
    // propagation state rather than a retrospective global-scale commit.
    if (config_.pose_graph.local_scale_propagation_enabled &&
        !config_.pose_graph.window_scale_optimization_enabled &&
        local_propagation_scale_valid_ &&
        odometry.stamp > local_propagation_scale_stamp_ &&
        std::isfinite(local_propagation_log_scale_))
    {
        const double bounded_log_scale = std::max(
            std::log(config_.bootstrap.scale_min),
            std::min(std::log(config_.bootstrap.scale_max),
                     local_propagation_log_scale_));
        if (std::abs(graph_nodes_.back().global_pose[3] -
                     bounded_log_scale) > 1e-12)
        {
            graph_nodes_.back().global_pose[3] = bounded_log_scale;
            // Invalidate a background snapshot made with the previous edge
            // scale. No existing position is rewritten here.
            ++pose_graph_generation_;
            optimization_requested_ = false;
            optimization_request_nonlocal_commit_validated_ = false;
        }
    }

    GraphNode node;
    const GraphNode& previous = graph_nodes_.back();
    if (config_.pose_graph.window_scale_optimization_enabled)
    {
        // The newest optimized outgoing scale predicts the next increment.
        // Raw VIO increments remain available for later window optimization.
        if (!pose_graph_.propagateNode(graph_nodes_.back(), odometry, &node))
            return false;
    }
    else if (config_.pose_graph.se2_only_graph_enabled)
    {
        const double previous_vio_yaw =
            loose_vpr_common::quaternionYawRadians(previous.odometry.orientation_vb);
        const double current_vio_yaw =
            loose_vpr_common::quaternionYawRadians(odometry.orientation_vb);
        const double dt = (odometry.stamp - previous.odometry.stamp).seconds();
        if (!std::isfinite(dt) || dt <= 0.0) return false;
        const Eigen::Vector2d relative_translation_vio =
            loose_vpr_common::rotationMatrix2d(-previous_vio_yaw) *
            (odometry.position_v - previous.odometry.position_v).head<2>();
        const double propagation_scale = local_propagation_scale_valid_ ?
            std::exp(local_propagation_log_scale_) :
            std::exp(previous.global_pose[3]);
        if (!std::isfinite(propagation_scale) || propagation_scale <= 0.0)
            return false;
        const Eigen::Vector2d metric_delta_en = propagation_scale *
            loose_vpr_common::rotationMatrix2d(previous.global_pose[2]) *
            relative_translation_vio;
        if (!metric_delta_en.allFinite()) return false;
        const double yaw_delta = loose_vpr_common::normalizeAngleRadians(
            current_vio_yaw - previous_vio_yaw);
        // VIO supplies the short-term motion shape and turn direction; an
        // independently validated external scale supplies metric magnitude.
        node.odometry = odometry;
        node.global_pose = {{
            previous.global_pose[0] + metric_delta_en.x(),
            previous.global_pose[1] + metric_delta_en.y(),
            loose_vpr_common::normalizeAngleRadians(previous.global_pose[2] + yaw_delta),
            std::log(propagation_scale)}};
        node.incoming_translation_m =
            loose_vpr_common::rotationMatrix2d(-previous.global_pose[2]) *
            metric_delta_en;
        node.incoming_edge_valid = true;
        node.cumulative_distance_m =
            previous.cumulative_distance_m + metric_delta_en.norm();
        metric_predictor_stamp_ = odometry.stamp;
    }
    else if (!pose_graph_.propagateNode(previous, odometry, &node))
        return false;
    graph_nodes_.push_back(node);
    trimPoseGraphLocked();
    alignment_ = alignmentFromGlobalPoseLocked(
        graph_nodes_.back().odometry, graph_nodes_.back().global_pose);
    return true;
}

bool LooseVprFusion::ensureGraphNodeLocked(
    const OdomSample& odometry, size_t* index)
{
    if (!index || graph_nodes_.empty()) return false;
    if (findGraphNodeLocked(odometry.stamp, index)) return true;
    if (!pose_graph_.insertNode(
            &graph_nodes_, &absolute_constraints_, odometry, index))
        return false;

    // Invalidate an in-flight snapshot because graph indexing has changed.
    ++pose_graph_generation_;
    if (!absolute_constraints_.empty() &&
        !global_recovery_required_ && !global_probe_active_)
    {
        // The first solve over the replayed bootstrap window is intentionally
        // per-node Sim(2).  It is a one-shot initialization transaction; the
        // successful commit switches routine propagation back to SE(2).
        if (!config_.pose_graph.window_scale_optimization_enabled)
        {
            initialization_sim2_window_active_ = true;
            routine_pose_graph_optimization_mode_ =
                PoseGraphOptimizationMode::kSim2;
        }
        optimization_requested_ = true;
        optimization_condition_.notify_one();
    }
    trimPoseGraphLocked();
    return findGraphNodeLocked(odometry.stamp, index);
}

bool LooseVprFusion::findGraphNodeLocked(const rclcpp::Time& stamp, size_t* index) const
{
    for (size_t candidate = 0; candidate < graph_nodes_.size(); ++candidate)
    {
        if (graph_nodes_[candidate].odometry.stamp == stamp)
        {
            *index = candidate;
            return true;
        }
    }
    return false;
}


void LooseVprFusion::requestPoseGraphOptimizationLocked(const rclcpp::Time& stamp, uint64_t query_id,
                                        const std::string& tile_id,
                                        bool nonlocal_commit_validated)
{
    // Only the isolated recovery transaction may update the committed graph
    // while independent evidence is being collected. Relative-motion support
    // and the ordinary tracking-budget exemption are not recovery authority.
    if (global_recovery_required_ || global_probe_active_) return;
    optimization_request_stamp_ = stamp;
    optimization_request_query_id_ = query_id;
    optimization_request_tile_id_ = tile_id;
    // Coalesce pending requests without losing stronger validation carried by
    // an earlier observation in the same optimization batch.
    optimization_request_nonlocal_commit_validated_ =
        optimization_request_nonlocal_commit_validated_ ||
        nonlocal_commit_validated;
    optimization_requested_ = true;
    optimization_condition_.notify_one();
}

bool LooseVprFusion::commitOptimizedSnapshotLocked(const PoseGraphOptimizationSnapshot& snapshot)
{
    if (global_recovery_required_ || global_probe_active_ ||
        !have_epoch_ || snapshot.vio_epoch != vio_epoch_ ||
        snapshot.graph_generation != pose_graph_generation_ ||
        snapshot.optimization_mode !=
            routine_pose_graph_optimization_mode_ ||
        graph_nodes_.empty())
    {
        return false;
    }

    /* Never rewrite a node after it has crossed into frozen_path_.  If the
    fixed-lag boundary advanced while Ceres was solving, the snapshot's
    anchor is stale and the only safe action is to request a fresh solve. */
    if (snapshot.graph_nodes.empty() ||
        snapshot.graph_nodes.front().odometry.stamp !=
            graph_nodes_.front().odometry.stamp)
    {
        return false;
    }

    if (!pose_graph_.mergeOptimizedSnapshot(snapshot, &graph_nodes_))
        return false;

    if (initialization_sim2_window_active_ &&
        snapshot.initialization_sim2_window &&
        snapshot.optimization_mode == PoseGraphOptimizationMode::kSim2)
    {
        initialization_sim2_window_active_ = false;
        routine_pose_graph_optimization_mode_ =
            routinePoseGraphMode(config_.pose_graph);
        FUSION_INFO("[LooseVprFusion] committed one-shot per-node bootstrap Sim(2); resumed routine %s graph mode",
                 poseGraphOptimizationModeName(
                     routine_pose_graph_optimization_mode_));
    }
    else if (initialization_window_scale_active_ &&
             snapshot.optimization_mode ==
                 PoseGraphOptimizationMode::kLocalScale)
    {
        initialization_window_scale_active_ = false;
        routine_pose_graph_optimization_mode_ =
            routinePoseGraphMode(config_.pose_graph);
        FUSION_INFO("[LooseVprFusion] committed common window-scale bootstrap; resumed routine %s graph mode",
                 poseGraphOptimizationModeName(
                     routine_pose_graph_optimization_mode_));
    }

    alignment_ = alignmentFromGlobalPoseLocked(
        graph_nodes_.back().odometry, graph_nodes_.back().global_pose);
    if (config_.pose_graph.window_scale_optimization_enabled)
    {
        // All causal prediction consumers share the committed graph scale.
        // Pair-scale/shadow measurements never overwrite this state.
        local_propagation_scale_valid_ = true;
        local_propagation_log_scale_ = graph_nodes_.back().global_pose[3];
        local_propagation_scale_stamp_ = graph_nodes_.back().odometry.stamp;
    }
    rebuildInternalPathLocked();
    return true;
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
            [](const GraphNode& node, const rclcpp::Time& stamp) {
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
            << snapshot.request_stamp.seconds() << '\t'
            << poseGraphOptimizationModeName(snapshot.optimization_mode) << '\t'
            << snapshot.graph_generation << '\t'
            << (snapshot.nonlocal_commit_validated ? 1 : 0) << '\t'
            << (snapshot_committed ? 1 : 0) << '\t'
            << before.odometry.stamp.seconds() << '\t' << node_index << '\t'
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

void LooseVprFusion::optimizationLoop()
{
    while (true)
    {
        PoseGraphOptimizationSnapshot snapshot;
        std::vector<GraphNode> audit_before_nodes;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            optimization_condition_.wait(lock, [this]() {
                return optimization_shutdown_ || optimization_requested_;
            });
            if (optimization_shutdown_) return;

            optimization_requested_ = false;
            if (global_recovery_required_ || global_probe_active_)
            {
                optimization_request_nonlocal_commit_validated_ = false;
                continue;
            }
            snapshot.graph_nodes = graph_nodes_;
            snapshot.absolute_constraints = absolute_constraints_;
            snapshot.marginalization_prior = marginalization_prior_;
            snapshot.optimization_mode =
                routine_pose_graph_optimization_mode_;
            snapshot.vio_epoch = vio_epoch_;
            snapshot.graph_generation = pose_graph_generation_;
            snapshot.request_query_id = optimization_request_query_id_;
            snapshot.request_stamp = optimization_request_stamp_;
            snapshot.request_tile_id = optimization_request_tile_id_;
            snapshot.nonlocal_commit_validated =
                optimization_request_nonlocal_commit_validated_ ||
                (adaptive_sim2_tracking_active_ &&
                 snapshot.optimization_mode ==
                     PoseGraphOptimizationMode::kScaleTransition);
            snapshot.initialization_sim2_window =
                initialization_sim2_window_active_ &&
                snapshot.optimization_mode == PoseGraphOptimizationMode::kSim2;
            if (snapshot.optimization_mode ==
                PoseGraphOptimizationMode::kScaleTransition)
            {
                snapshot.latest_log_scale_prior =
                    adaptive_sim2_latest_log_scale_prior_;
                snapshot.latest_log_scale_sigma =
                    adaptive_sim2_latest_log_scale_sigma_;
                snapshot.scale_transition_first_stamp =
                    adaptive_sim2_scale_transition_first_stamp_;
                snapshot.scale_transition_random_walk_per_sqrt_s =
                    config_.pose_graph
                        .adaptive_sim2_log_scale_random_walk_per_sqrt_s;
            }
            optimization_request_nonlocal_commit_validated_ = false;
            if (pose_graph_optimization_audit_stream_.is_open())
            {
                for (const GraphNode& node : snapshot.graph_nodes)
                {
                    const double stamp = node.odometry.stamp.seconds();
                    if (stamp >= pose_graph_optimization_audit_start_sec_ &&
                        stamp <= pose_graph_optimization_audit_end_sec_)
                    {
                        audit_before_nodes.push_back(node);
                    }
                }
            }
        }

        if (!pose_graph_.solve(
                &snapshot.graph_nodes, snapshot.absolute_constraints,
                snapshot.marginalization_prior,
                snapshot.optimization_mode,
                snapshot.latest_log_scale_prior,
                snapshot.latest_log_scale_sigma,
                snapshot.scale_transition_first_stamp,
                snapshot.scale_transition_random_walk_per_sqrt_s,
                fusionTimeFromSeconds(0), snapshot.initialization_sim2_window))
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (snapshot.vio_epoch == vio_epoch_ &&
                snapshot.graph_generation == pose_graph_generation_)
            {
                std::ostringstream detail;
                detail << "background "
                       << poseGraphOptimizationModeName(
                              snapshot.optimization_mode)
                       << " pose-graph optimization failed";
                publishStatusLocked(
                    snapshot.request_stamp,
                    vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_UPDATE_NUMERICAL_FAILURE,
                    detail.str(), snapshot.request_query_id,
                    snapshot.request_tile_id);
            }
            continue;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (global_recovery_required_ || global_probe_active_)
        {
            writePoseGraphOptimizationAudit(snapshot, audit_before_nodes, false);
            continue;
        }
        if (snapshot.vio_epoch == vio_epoch_ &&
            snapshot.graph_generation == pose_graph_generation_)
        {
            double maximum_translation_change_m = 0.0;
            double maximum_yaw_change_deg = 0.0;
            if (!snapshot.nonlocal_commit_validated &&
                !pose_graph_.trackingSnapshotWithinCommitBudget(
                    graph_nodes_,
                    snapshot, &maximum_translation_change_m,
                    &maximum_yaw_change_deg))
            {
                std::ostringstream reason;
                reason << "ordinary "
                       << poseGraphOptimizationModeName(
                              snapshot.optimization_mode)
                       << " solve proposed a non-local correction: max translation="
                       << std::fixed << std::setprecision(2)
                       << maximum_translation_change_m << "m, max yaw="
                       << maximum_yaw_change_deg
                       << "deg; require independent global validation";
                // Preserve the rejected proposal as evidence without
                // changing the commit decision or recovery policy.
                writePoseGraphOptimizationAudit(
                    snapshot, audit_before_nodes, false);
                requestGlobalRecoveryLocked(
                    snapshot.request_stamp, reason.str(),
                    snapshot.request_query_id, snapshot.request_tile_id,
                    false);
                continue;
            }
        }
        if (!commitOptimizedSnapshotLocked(snapshot))
        {
            // Epoch/relocalization changes intentionally invalidate old
            // work. If only the active window moved past the snapshot,
            // request a fresh solve using the latest graph instead.
            if (!optimization_shutdown_ && have_epoch_ && initialized_ &&
                !global_recovery_required_ && !global_probe_active_ &&
                snapshot.vio_epoch == vio_epoch_ &&
                snapshot.graph_generation == pose_graph_generation_ &&
                snapshot.optimization_mode ==
                    routine_pose_graph_optimization_mode_ &&
                !absolute_constraints_.empty())
            {
                optimization_requested_ = true;
                optimization_condition_.notify_one();
            }
            continue;
        }
        writePoseGraphOptimizationAudit(snapshot, audit_before_nodes);
        internal_path_publisher_->publish(internal_path_);
    }
}

void LooseVprFusion::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odometry)
{
    if (odometry->header.frame_id != config_.frames.vins_frame)
    {
        FUSION_WARN_THROTTLE(2.0, "[LooseVprFusion] ignore odometry in frame '%s'; expected '%s'",
                          odometry->header.frame_id.c_str(), config_.frames.vins_frame.c_str());
        return;
    }

    const Eigen::Vector3d position(odometry->pose.pose.position.x, odometry->pose.pose.position.y,
                                   odometry->pose.pose.position.z);
    Eigen::Quaterniond orientation(odometry->pose.pose.orientation.w, odometry->pose.pose.orientation.x,
                                   odometry->pose.pose.orientation.y, odometry->pose.pose.orientation.z);
    if (!position.allFinite() || !orientation.coeffs().allFinite() ||
        orientation.norm() < 0.5)
    {
        FUSION_WARN_THROTTLE(2.0, "[LooseVprFusion] ignore odometry with invalid pose");
        return;
    }
    orientation.normalize();
    const rclcpp::Time odometry_stamp(odometry->header.stamp);

    bool publish = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!odometry_history_.empty() && odometry_stamp < odometry_history_.back().stamp)
        {
            FUSION_WARN("[LooseVprFusion] VIO timestamp moved backwards; wait for a new epoch");
            odometry_history_.clear();
            measurement_queue_.clear();
            have_epoch_ = false;
            resetAlignmentLocked();
            publishStatusLocked(odometry_stamp, vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_EPOCH_RESET,
                                "VIO odometry timestamp moved backwards", 0, "");
        }
        odometry_history_.push_back({odometry_stamp, position, orientation});
        // Retain pre-bootstrap odometry so initialization preserves early poses.
        // After initialization, keep only exact-association history.
        if (have_epoch_ && !initialized_)
        {
            while (static_cast<int>(odometry_history_.size()) >
                   config_.output.path_max_poses)
            {
                odometry_history_.pop_front();
            }
        }
        else
        {
            while (!odometry_history_.empty() &&
                   (odometry_stamp -
                    odometry_history_.front().stamp).seconds() >
                       config_.measurement.odometry_history_sec)
            {
                odometry_history_.pop_front();
            }
        }
        if (initialized_)
        {
            if (!appendPropagatedGraphNodeLocked({odometry_stamp, position, orientation}))
            {
                FUSION_WARN_THROTTLE(2.0, "[LooseVprFusion] cannot append VIO pose to active pose graph");
                return;
            }
            // Update recovery state from time and travel since the last accepted absolute constraint.
            updateRecoveryHealthLocked(odometry_stamp);
            // Keep the recovery search centre fresh even while Matcher has
            // no usable observations. This does not refresh its absolute
            // reference or change the estimator's recovery decisions.
            publishStatusLocked(odometry_stamp,
                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_NONE,
                "raw VIO recovery-search prediction refreshed", 0, "");
            publish = true;
        }
    }
    // Publish/save graph and smoothed fusion outputs, then broadcast the map-to-VINS alignment.
    if (publish) publishFusionOutputs(*odometry);
}

void LooseVprFusion::queryCallback(const vpr_loose_msgs::msg::LooseVprQuery::ConstSharedPtr& query)
{
    if (query->contract_version != vpr_loose_msgs::msg::LooseVprQuery::CONTRACT_VERSION ||
        query->header.frame_id != config_.frames.vins_frame)
    {
        FUSION_WARN_THROTTLE(2.0, "[LooseVprFusion] ignore query with incompatible contract or VINS frame");
        return;
    }

    const rclcpp::Time query_stamp(query->header.stamp);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_epoch_ || query->vio_epoch > vio_epoch_)
    {
        vio_epoch_ = query->vio_epoch;
        have_epoch_ = true;
        const auto exact_odometry = std::find_if(
            odometry_history_.begin(), odometry_history_.end(),
            [&query_stamp](const OdomSample& sample) {
                return sample.stamp == query_stamp;
            });
        if (exact_odometry != odometry_history_.end())
        {
            const OdomSample current_epoch_sample = *exact_odometry;
            odometry_history_.clear();
            odometry_history_.push_back(current_epoch_sample);
        }
        else
        {
            odometry_history_.clear();
        }
        measurement_queue_.clear();
        resetAlignmentLocked();
        publishStatusLocked(query_stamp, vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_EPOCH_RESET,
                            "begin new VIO epoch and collect bootstrap correspondences", query->query_id, "");
        FUSION_INFO("[LooseVprFusion] begin VIO epoch %u; bootstrap initial VIO-to-ENU yaw/translation",
                 vio_epoch_);
    }
    else if (query->vio_epoch < vio_epoch_)
    {
        FUSION_WARN_THROTTLE(2.0, "[LooseVprFusion] ignore stale query epoch %u (current %u)",
                          query->vio_epoch, vio_epoch_);
    }
}

void LooseVprFusion::measurementCallback(const vpr_loose_msgs::msg::LooseVprMeasurement::ConstSharedPtr& measurement)
{
    const rclcpp::Time measurement_stamp(measurement->header.stamp);
    // if the measurement is not valid, check if it is stale or from a different epoch
    if (measurement->status != vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (measurement->contract_version !=
                vpr_loose_msgs::msg::LooseVprMeasurement::CONTRACT_VERSION ||
            !have_epoch_ || measurement->vio_epoch != vio_epoch_)
        {
            ++rejected_measurement_count_;
            const std::string detail = "ignore non-valid matcher result outside the current contract/epoch";
            publishStatusLocked(measurement_stamp,
                                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MEASUREMENT_STALE_EPOCH,
                                detail, measurement->query_id, measurement->tile_id);
            writeDiagnosticLocked(*measurement, nullptr,
                                  std::numeric_limits<double>::quiet_NaN(),
                                  std::numeric_limits<double>::quiet_NaN(), false, detail);
            return;
        }
        ++matcher_failure_count_;
        ++consecutive_matcher_failures_;
        rclcpp::Time latest_scale_evidence_stamp{0, 0, RCL_ROS_TIME};
        if (tracking_scale_proposal_valid_)
            latest_scale_evidence_stamp = tracking_scale_proposal_last_stamp_;
        else if (!tracking_scale_observations_.empty())
            latest_scale_evidence_stamp =
                tracking_scale_observations_.back().stamp;
        const bool scale_evidence_expired =
            latest_scale_evidence_stamp.nanoseconds() != 0 &&
            (measurement_stamp - latest_scale_evidence_stamp).seconds() >=
                config_.recovery.max_seconds_without_absolute;
        if (scale_evidence_expired)
        {
            resetTrackingScaleProposalLocked(
                "matcher outage exceeded the absolute-position health budget",
                false);
        }
        if (!tracking_scale_local_shadow_observations_.empty() &&
            (measurement_stamp -
             tracking_scale_local_shadow_observations_.back().stamp).seconds() >=
                config_.recovery.max_seconds_without_absolute)
        {
            tracking_scale_local_shadow_observations_.clear();
            tracking_scale_change_evidence_.clear();
        }
        const std::string detail = "matcher result status=" + std::to_string(measurement->status) +
            " consecutive=" + std::to_string(consecutive_matcher_failures_) +
            (global_recovery_required_
                ? "; visual observation unavailable, sticky global recovery remains active"
                : (global_probe_active_
                    ? "; visual observation unavailable, quarantined global probe remains active"
                    : "; visual observation unavailable, matcher failures alone do not trigger recovery"));
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MATCHER_NON_VALID,
                            detail, measurement->query_id, measurement->tile_id);
        writeDiagnosticLocked(*measurement, nullptr,
                              std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::quiet_NaN(), false, detail);
        return;
    }
    // check if the measurement is valid.
    if (!measurement_adapter_.validPositionMeasurement(*measurement))
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++rejected_measurement_count_;
        writeDiagnosticLocked(*measurement, nullptr,
                              std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::quiet_NaN(), false,
                              "valid-status measurement violates the data contract");
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MEASUREMENT_INVALID,
                            "valid-status measurement violates the data contract",
                            measurement->query_id, measurement->tile_id);
        FUSION_WARN_THROTTLE(2.0, "[LooseVprFusion] ignore malformed valid measurement");
        return;
    }

    // check if the measurement belongs to the current epoch and queue it for processing.
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_epoch_ || measurement->vio_epoch != vio_epoch_)
    {
        ++rejected_measurement_count_;
        const std::string detail =
            "measurement does not belong to current VIO epoch";
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MEASUREMENT_STALE_EPOCH,
                            detail,
                            measurement->query_id, measurement->tile_id);
        writeDiagnosticLocked(*measurement, nullptr,
                              std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::quiet_NaN(), false,
                              detail);
        return;
    }

    PendingMeasurement pending;
    pending.measurement = measurement;
    pending.preceding_matcher_failures = consecutive_matcher_failures_;
    consecutive_matcher_failures_ = 0;

    // check if the measurement queue is full and drop the oldest measurement if necessary.
    if (static_cast<int>(measurement_queue_.size()) >= config_.measurement.queue_size)
    {
        const PendingMeasurement dropped = measurement_queue_.front();
        measurement_queue_.pop_front();
        ++rejected_measurement_count_;
        publishStatusLocked(rclcpp::Time(dropped.measurement->header.stamp),
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MEASUREMENT_QUEUE_OVERFLOW,
                            "measurement queue full; dropped oldest",
                            dropped.measurement->query_id,
                            dropped.measurement->tile_id);
        writeDiagnosticLocked(*dropped.measurement, nullptr,
                              std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::quiet_NaN(), false,
                              "measurement queue full; dropped oldest");
    }
    measurement_queue_.push_back(pending);
}

void LooseVprFusion::workTimerCallback()
{
    PendingMeasurement pending;
    OdometryAssociation odometry_association;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (measurement_queue_.empty()) return;
        pending = measurement_queue_.front();
        measurement_queue_.pop_front();
        std::string association_failure;
        if (!measurement_adapter_.associateOdometry(
                odometry_history_, rclcpp::Time(pending.measurement->header.stamp),
                &odometry_association, &association_failure))
        {
            ++dropped_no_odom_count_;
            ++rejected_measurement_count_;
            const std::string detail =
                "cannot associate exposure with VIO pose: " +
                association_failure;
            publishStatusLocked(rclcpp::Time(pending.measurement->header.stamp),
                                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MEASUREMENT_NO_ODOM,
                                detail,
                                pending.measurement->query_id,
                                pending.measurement->tile_id);
            writeDiagnosticLocked(*pending.measurement, nullptr,
                                  std::numeric_limits<double>::quiet_NaN(),
                                  std::numeric_limits<double>::quiet_NaN(), false,
                                  detail);
            return;
        }
    }

    Alignment alignment_snapshot;
    processMeasurement(*pending.measurement, odometry_association,
                       pending.preceding_matcher_failures,
                       &alignment_snapshot);
}

bool LooseVprFusion::addBootstrapObservationLocked(const Observation& observation, const OdomSample& odometry,
                                   Alignment* alignment_snapshot)
{
    // Reject bootstrap samples that are too close to existing samples, to avoid degenerate geometry.
    for (const Observation& existing : bootstrap_observations_)
    {
        // Bootstrap observations are deduplicated in the metric map frame.
        // Raw VIO separation is not meaningful while startup scale is
        // unobservable or collapsed.
        if ((existing.map_position_en - observation.map_position_en).norm() <
            config_.bootstrap.min_sample_separation_m)
        {
            ++rejected_measurement_count_;
            bootstrap_diagnostic_reason_ =
                BootstrapSolveReason::kSampleTooClose;
            bootstrap_candidate_inlier_count_ = 0;
            bootstrap_candidate_unique_tile_count_ = 0;
            bootstrap_candidate_baseline_m_ = 0.0;
            bootstrap_candidate_rmse_m_ =
                std::numeric_limits<double>::quiet_NaN();
            bootstrap_current_sample_inlier_valid_ = false;
            bootstrap_current_sample_inlier_ = false;
            publishStatusLocked(observation.stamp,
                                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_BOOTSTRAP_SAMPLE_REJECTED,
                                "insufficient VIO motion from an existing bootstrap sample",
                                observation.query_id, observation.tile_id);
            return false;
        }
    }

    // Keep a rolling bootstrap sample window.
    if (static_cast<int>(bootstrap_observations_.size()) >= config_.bootstrap.max_samples)
        bootstrap_observations_.pop_front();
    bootstrap_observations_.push_back(observation);
    ++accepted_measurement_count_;
    std::vector<size_t> all_indices(bootstrap_observations_.size());
    for (size_t index = 0; index < all_indices.size(); ++index) all_indices[index] = index;
    bootstrap_baseline_m_ = bootstrap_estimator_.baseline(
        bootstrap_observations_, all_indices);

    // Epoch bootstrap is always a Sim(2) solve. The legacy configuration
    // switch remains loadable but must not silently fall back to SE(2).
    const BootstrapSolution solution = bootstrap_estimator_.solve(
        bootstrap_observations_, true);
    // From this point onward expose the conservative metric hybrid baseline,
    // not the collapsed raw-VIO baseline, in status and diagnostics.
    if (std::isfinite(solution.baseline_m) && solution.baseline_m > 0.0)
        bootstrap_baseline_m_ = solution.baseline_m;
    bootstrap_diagnostic_reason_ = solution.reason;
    bootstrap_candidate_inlier_count_ = solution.candidate_inlier_count;
    bootstrap_candidate_unique_tile_count_ =
        solution.candidate_unique_tile_count;
    bootstrap_candidate_baseline_m_ = solution.candidate_baseline_m;
    bootstrap_candidate_rmse_m_ = solution.candidate_rmse_m;
    bootstrap_current_sample_inlier_valid_ = false;
    bootstrap_current_sample_inlier_ = false;
    bootstrap_translation_delta_m_ =
        std::numeric_limits<double>::quiet_NaN();
    bootstrap_yaw_delta_deg_ = std::numeric_limits<double>::quiet_NaN();
    bootstrap_inlier_count_ = static_cast<uint32_t>(solution.inliers.size());
    if (std::isfinite(solution.rmse_m)) bootstrap_rmse_m_ = solution.rmse_m;
    if (!solution.valid)
    {
        pending_bootstrap_alignment_valid_ = false;
        bootstrap_stable_confirmation_count_ = 0;
        std::ostringstream detail;
        detail << "bootstrap sample stored; reason="
               << bootstrapSolveReasonName(solution.reason)
               << ", candidate=" << solution.candidate_inlier_count
               << " inliers/" << solution.candidate_unique_tile_count
               << " tiles, baseline=" << std::fixed
               << std::setprecision(2) << solution.candidate_baseline_m
               << "m, RMSE=" << solution.candidate_rmse_m << "m";
        publishStatusLocked(observation.stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_BOOTSTRAP_SAMPLE_ACCEPTED,
                            detail.str(),
                            observation.query_id, observation.tile_id);
        return false;
    }

    const size_t current_index = bootstrap_observations_.size() - 1;
    const auto current_inlier = std::find(
        solution.inliers.begin(), solution.inliers.end(), current_index);
    bootstrap_current_sample_inlier_valid_ = true;
    bootstrap_current_sample_inlier_ = current_inlier != solution.inliers.end();
    if (current_inlier == solution.inliers.end())
    {
        pending_bootstrap_alignment_valid_ = false;
        bootstrap_stable_confirmation_count_ = 0;
        bootstrap_diagnostic_reason_ =
            BootstrapSolveReason::kNewestSampleNotInlier;
        publishStatusLocked(observation.stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_BOOTSTRAP_SAMPLE_ACCEPTED,
                            "bootstrap geometry is valid, but the newest independent sample is not an inlier",
                            observation.query_id, observation.tile_id);
        return false;
    }

    double candidate_translation_change_m =
        std::numeric_limits<double>::infinity();
    double candidate_yaw_change_deg =
        std::numeric_limits<double>::infinity();
    if (pending_bootstrap_alignment_valid_)
    {
        const double previous_scale = pending_bootstrap_scale_;
        const double current_scale = solution.scale;
        const Eigen::Vector2d previous_prediction =
            previous_scale *
                loose_vpr_common::rotationMatrix2d(
                    pending_bootstrap_alignment_.state(2)) *
                observation.camera_position_v +
                pending_bootstrap_alignment_.state.head<2>();
        const Eigen::Vector2d current_prediction =
            current_scale *
                loose_vpr_common::rotationMatrix2d(
                    solution.alignment.state(2)) *
                observation.camera_position_v +
                solution.alignment.state.head<2>();
        candidate_translation_change_m =
            (current_prediction - previous_prediction).norm();
        candidate_yaw_change_deg = std::abs(loose_vpr_common::normalizeAngleRadians(
            solution.alignment.state(2) -
            pending_bootstrap_alignment_.state(2))) * 180.0 / loose_vpr_common::kPi;
        bootstrap_translation_delta_m_ = candidate_translation_change_m;
        bootstrap_yaw_delta_deg_ = candidate_yaw_change_deg;

        const double translation_stability_limit_m =
            config_.bootstrap.translation_sigma_floor_m;
        const double yaw_stability_limit_deg =
            0.5 * config_.bootstrap.yaw_sigma_floor_deg;
        const double scale_stability_limit_log = 0.05;
        const double scale_change_log =
            std::abs(std::log(std::max(1e-9, current_scale)) -
                     std::log(std::max(1e-9, previous_scale)));
        if (candidate_translation_change_m <= translation_stability_limit_m &&
            candidate_yaw_change_deg <= yaw_stability_limit_deg &&
            scale_change_log <= scale_stability_limit_log)
        {
            ++bootstrap_stable_confirmation_count_;
        }
        else
        {
            bootstrap_stable_confirmation_count_ = 1;
        }
    }
    else
    {
        bootstrap_stable_confirmation_count_ = 1;
    }
    pending_bootstrap_alignment_ = solution.alignment;
    pending_bootstrap_scale_ = solution.scale;
    pending_bootstrap_alignment_valid_ = true;

    // Wait for the required number of stable bootstrap solutions.
    if (bootstrap_stable_confirmation_count_ <
        kBootstrapStableConfirmationCount)
    {
        bootstrap_diagnostic_reason_ =
            (std::isfinite(candidate_translation_change_m) &&
             (candidate_translation_change_m >
                  config_.bootstrap.translation_sigma_floor_m ||
              candidate_yaw_change_deg >
                  0.5 * config_.bootstrap.yaw_sigma_floor_deg)) ?
            BootstrapSolveReason::kUnstableAlignment :
            BootstrapSolveReason::kWaitingForStableConfirmation;
        std::ostringstream detail;
        detail << "observable bootstrap candidate "
               << bootstrap_stable_confirmation_count_ << "/"
               << kBootstrapStableConfirmationCount
               << " stable confirmations, baseline=" << std::fixed
               << std::setprecision(2) << solution.baseline_m
               << "m, RMSE=" << solution.rmse_m << "m";
        if (std::isfinite(candidate_translation_change_m))
        {
            detail << ", delta=" << candidate_translation_change_m
                   << "m/" << candidate_yaw_change_deg << "deg";
        }
        publishStatusLocked(observation.stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_BOOTSTRAP_SAMPLE_ACCEPTED,
                            detail.str(), observation.query_id,
                            observation.tile_id);
        return false;
    }

    /* This is the only place (apart from a new VIO epoch reset) that sets
    G_EV.  Global recovery and routine graph updates operate on the
    implicit per-node C_k and log-scale states and must not alter it. */
    global_alignment_ = solution.alignment;
    global_alignment_valid_ = true;
    alignment_ = global_alignment_;
    initialized_ = true;
    recovery_scale_required_ = false;
    const double initial_scale = solution.scale;
    bootstrap_committed_scale_ = initial_scale;
    const double default_scale_variance = std::pow(
        config_.pose_graph.vio_initial_log_scale_sigma, 2.0);
    const double initial_log_scale_variance =
        std::isfinite(solution.log_scale_variance) &&
            solution.log_scale_variance > 0.0 ?
        std::max(default_scale_variance, solution.log_scale_variance) :
        default_scale_variance;
    initializePoseGraphLocked(
        odometry, alignment_, initial_scale, initial_log_scale_variance,
        solution.inliers);
    bootstrap_diagnostic_reason_ = BootstrapSolveReason::kInitialized;
    pending_bootstrap_alignment_valid_ = false;
    bootstrap_inlier_count_ = static_cast<uint32_t>(solution.inliers.size());
    bootstrap_baseline_m_ = solution.baseline_m;
    bootstrap_rmse_m_ = solution.rmse_m;
    last_measurement_stamp_ = fusionTimeFromSeconds(0);
    for (const size_t index : solution.inliers)
    {
        const Observation& inlier = bootstrap_observations_[index];
        last_tile_constraint_stamp_[inlier.tile_id] = inlier.stamp;
        last_tile_constraint_camera_position_v_[inlier.tile_id] =
            inlier.camera_position_v;
        if (last_measurement_stamp_.nanoseconds() == 0 || inlier.stamp > last_measurement_stamp_)
            last_measurement_stamp_ = inlier.stamp;
    }

    // Start health ageing from the newest independent bootstrap inlier,
    // even when the just-arrived sample itself was not selected.
    last_absolute_constraint_stamp_ = last_measurement_stamp_;
    // Reinsert every robust bootstrap inlier as an absolute factor. A single
    // newest-frame anchor is insufficient when the VIO scale is wrong across
    // the retained initialization history; these factors keep the whole
    // replayed window tied to the same Sim(2) evidence.
    std::unordered_set<size_t> bootstrap_constraint_nodes;
    for (const size_t index : solution.inliers)
    {
        if (index >= bootstrap_observations_.size()) continue;
        const Observation& inlier = bootstrap_observations_[index];
        size_t node_index = 0;
        if (!findGraphNodeLocked(inlier.odometry_stamp, &node_index)) continue;
        absolute_constraints_.push_back({
            node_index, inlier.query_id, inlier.tile_id,
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
            ObservationRole::kAnchor, inlier.camera_offset_body_heading,
            inlier.map_position_en, inlier.covariance_en});
        bootstrap_constraint_nodes.insert(node_index);
    }

    // The newest observation must remain anchored even if an old log lacks
    // the associated odometry stamp (or the node was trimmed unexpectedly).
    size_t measurement_node_index = 0;
    if (!ensureGraphNodeLocked(odometry, &measurement_node_index))
        throw std::runtime_error(
            "bootstrap measurement node is outside the retained pose graph");
    if (bootstrap_constraint_nodes.insert(measurement_node_index).second)
    {
        absolute_constraints_.push_back({
            measurement_node_index, observation.query_id, observation.tile_id,
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
            ObservationRole::kAnchor, observation.camera_offset_body_heading,
            observation.map_position_en, observation.covariance_en});
    }
    if (!absolute_constraints_.empty())
    {
        // The bootstrap observation's graph node is usually already present
        // because initializePoseGraphLocked() replayed the retained VIO
        // history.  In that case ensureGraphNodeLocked() returns early, so it
        // cannot arm the one-shot Sim(2) initialization solve itself.
        initialization_sim2_window_active_ =
            !config_.pose_graph.window_scale_optimization_enabled;
        initialization_window_scale_active_ =
            config_.pose_graph.window_scale_optimization_enabled;
        routine_pose_graph_optimization_mode_ =
            config_.pose_graph.window_scale_optimization_enabled ?
                PoseGraphOptimizationMode::kLocalScale :
                PoseGraphOptimizationMode::kSim2;
        optimization_request_stamp_ = observation.stamp;
        optimization_request_query_id_ = observation.query_id;
        optimization_request_tile_id_ = observation.tile_id;
        // The multi-frame bootstrap consensus already independently
        // validated this initialization-window correction.
        optimization_request_nonlocal_commit_validated_ = true;
        optimization_requested_ = true;
        optimization_condition_.notify_one();
    }
    last_absolute_constraint_distance_m_ =
        graph_nodes_[measurement_node_index].cumulative_distance_m;
    updateMetricPredictorFromAcceptedVprLocked(
        observation, graph_nodes_[measurement_node_index], true);
    updateTemporalConsistencyReferenceLocked(
        observation, observation.covariance_en,
        std::exp(graph_nodes_[measurement_node_index].global_pose[3]));
    updateRecoverySearchReferenceLocked(
        observation, graph_nodes_[measurement_node_index], true);
    last_absolute_constraint_stamp_ = observation.stamp;
    last_absolute_constraint_distance_m_ =
        graph_nodes_[measurement_node_index].cumulative_distance_m;
    *alignment_snapshot = alignment_;
    publishStatusLocked(observation.stamp,
                        vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_BOOTSTRAP_INITIALIZED,
                        "stable long-baseline RANSAC/weighted-Procrustes G_EV initialization locked",
                        observation.query_id, observation.tile_id);
    FUSION_INFO("[LooseVprFusion] locked epoch-static G_EV from %u/%zu inliers after %d stable solutions: yaw %.3fdeg, bootstrap scale %.5f, baseline %.2fm, RMSE %.2fm",
             bootstrap_inlier_count_, bootstrap_observations_.size(),
             kBootstrapStableConfirmationCount,
             global_alignment_.state(2) * 180.0 / loose_vpr_common::kPi,
             initial_scale,
             bootstrap_baseline_m_, bootstrap_rmse_m_);
    return true;
}

// Returns true only when initialization or relocalization commits immediately.
bool LooseVprFusion::processMeasurement(const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
                        const OdometryAssociation& odometry_association,
                        uint32_t preceding_matcher_failures,
                        Alignment* alignment_snapshot)
{
    // Construct an Observation from the measurement and odometry, then lock the mutex for processing.
    Observation observation = measurement_adapter_.makeObservation(
        measurement, odometry_association.sample, geodesy_);
    observation.exposure_stamp = rclcpp::Time(measurement.header.stamp);
    observation.stamp = rclcpp::Time(measurement.header.stamp);
    const rclcpp::Time measurement_stamp = observation.stamp;
    observation.odometry_stamp = odometry_association.sample.stamp;
    observation.odometry_association_mode = odometry_association.mode;
    observation.timestamp_uncertainty_sec = 0.0;
    observation.interpolation_fraction =
        std::numeric_limits<double>::quiet_NaN();
    observation.interpolation_bracket_sec =
        std::numeric_limits<double>::quiet_NaN();
    observation.linear_velocity_valid = false;
    const OdomSample& odometry = odometry_association.sample;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_epoch_ || measurement.vio_epoch != vio_epoch_) return false;
    if (measurement.candidate_source ==
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
    {
        observation.role = !initialized_ ? ObservationRole::kAnchor :
            (global_recovery_required_ || global_probe_active_ ?
                 ObservationRole::kRecovery : ObservationRole::kUnknown);
    }
    else if (measurement.candidate_source ==
             vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION)
    {
        observation.role = ObservationRole::kInstantVpr;
    }
    temporal_consistency_diagnostic_ = TemporalConsistencyDiagnostic();
    quality_evidence_diagnostic_ = QualityEvidenceResult();
    local_pair_scale_diagnostic_ = LocalPairScaleDiagnostic();

    // Compute diagnostic evidence for every valid candidate, including global
    // recovery samples. This is observational only; source-specific handling
    // below decides whether the candidate can affect the graph.
    if (measurement.status ==
        vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID)
    {
        quality_evidence_diagnostic_ = evaluateQualityEvidence(
            measurement, temporal_consistency_diagnostic_);
    }

    // Initialization.
    if (!initialized_)
    {
        // Global Intialization requires independent global-retrieval candidates.
        if (measurement.candidate_source !=
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
        {
            ++rejected_measurement_count_;
            const std::string detail = "bootstrap requires independent global-retrieval candidates";
            publishStatusLocked(measurement_stamp,
                                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MEASUREMENT_INVALID,
                                detail, measurement.query_id, measurement.tile_id);
            writeDiagnosticLocked(measurement, &observation.map_position_en,
                                  std::numeric_limits<double>::quiet_NaN(),
                                  std::numeric_limits<double>::quiet_NaN(), false, detail,
                                  nullptr, &observation);
            return false;
        }
        // Lock G_EV only after stable multi-frame global consensus.
        const bool initialized = addBootstrapObservationLocked(
            observation, odometry, alignment_snapshot);
    std::string bootstrap_detail = initialized ?
        "global bootstrap initialized" :
        "global bootstrap sample stored; reason=" +
            std::string(bootstrapSolveReasonName(
                bootstrap_diagnostic_reason_));
    if (initialized)
    {
        bootstrap_detail += "; initial_scale=" +
            std::to_string(bootstrap_committed_scale_);
    }
        writeDiagnosticLocked(measurement, &observation.map_position_en,
                              std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::quiet_NaN(), initialized,
                              bootstrap_detail, nullptr, &observation);
        return initialized;
    }

    if (last_measurement_stamp_.nanoseconds() != 0 &&
        observation.stamp < last_measurement_stamp_)
    {
        ++rejected_measurement_count_;
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MEASUREMENT_OUT_OF_ORDER,
                            "measurement timestamp precedes the last filter update",
                            measurement.query_id, measurement.tile_id);
        writeDiagnosticLocked(measurement, &observation.map_position_en,
                              std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::quiet_NaN(), false,
                              "measurement timestamp precedes the last filter update",
                              nullptr, &observation);
        return false;
    }

    size_t graph_node_index = 0;
    if (!ensureGraphNodeLocked(odometry, &graph_node_index))
    {
        ++dropped_no_odom_count_;
        ++rejected_measurement_count_;
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_MEASUREMENT_NO_ODOM,
                            "associated VIO pose is outside the active pose-graph window",
                            measurement.query_id, measurement.tile_id);
        writeDiagnosticLocked(measurement, &observation.map_position_en,
                              std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::quiet_NaN(), false,
                              "associated VIO pose is outside the active pose-graph window",
                              nullptr, &observation);
        return false;
    }

    const GraphNode& measurement_node = graph_nodes_[graph_node_index];
    const double graph_yaw = measurement_node.global_pose[2];
    // Inflate repeated-tile covariance and throttle closely spaced factors.
    // Keep the innovation/health covariance independent from the optional
    // pose-graph factor covariance. Repeated-tile correlation applies to both
    // paths; quality evidence applies only to the factor path below.
    const Eigen::Matrix2d base_measurement_covariance =
        observation.covariance_en;
    Eigen::Matrix2d measurement_covariance = base_measurement_covariance;
    Eigen::Matrix2d factor_covariance = measurement_covariance;
    const double factor_sigma_m =
        config_.measurement.pose_graph_factor_sigma_m > 0.0 ?
            config_.measurement.pose_graph_factor_sigma_m :
            config_.measurement.minimum_sigma_m;
    if (factor_sigma_m != config_.measurement.minimum_sigma_m)
    {
        // Admission and health monitoring retain the conservative covariance.
        // Only an already accepted graph factor uses this floor; correlation
        // and quality inflation are still applied below.
        factor_covariance = observation.matcher_covariance_en;
        factor_covariance.diagonal().array() +=
            factor_sigma_m * factor_sigma_m;
    }
    const bool tile_has_prior_constraint =
        last_tile_constraint_stamp_.find(measurement.tile_id) !=
        last_tile_constraint_stamp_.end();
    double same_tile_delta_sec = std::numeric_limits<double>::quiet_NaN();
    double same_tile_baseline_m = std::numeric_limits<double>::quiet_NaN();
    std::size_t independent_tile_count = 0;
    double covariance_inflation = tile_has_prior_constraint ?
        sameTileCovarianceInflationLocked(
            observation, &same_tile_delta_sec, &same_tile_baseline_m,
            &independent_tile_count) : 1.0;
    const double factor_covariance_inflation = tile_has_prior_constraint &&
        config_.measurement.same_tile_factor_covariance_inflation > 0.0 ?
        config_.measurement.same_tile_factor_covariance_inflation :
        covariance_inflation;
    const auto tile_constraint_it = last_tile_constraint_stamp_.find(measurement.tile_id);
    const bool throttle_same_tile_factor = tile_has_prior_constraint &&
        std::abs((observation.stamp - tile_constraint_it->second).seconds()) <
            config_.measurement.same_tile_min_interval_sec;
    if (tile_has_prior_constraint)
    {
        measurement_covariance *= covariance_inflation;
        factor_covariance *= factor_covariance_inflation;
    }
    measurement_covariance += observation.delay_covariance_en;
    factor_covariance += observation.delay_covariance_en;
    observation.covariance_en =
        base_measurement_covariance + observation.delay_covariance_en;

    // Update the causal local-scale shadow before constructing this sample's
    // prediction. A validated short-window scale jump can therefore affect
    // the current innovation instead of waiting for the next VPR frame.
    if (measurement.candidate_source ==
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
    {
        updateTrackingScaleLocalShadowLocked(observation);
    }

    // Predict the camera position and build its innovation covariance.
    // Predict camera XY in ENU.
    Eigen::Vector2d prediction = Eigen::Vector2d(measurement_node.global_pose[0],
                                                 measurement_node.global_pose[1]) +
        loose_vpr_common::rotationMatrix2d(graph_yaw) * observation.camera_offset_body_heading;
    // Window-scale tracking uses this timestamp's already committed graph
    // state, propagated with optimized local scales. Evaluate the candidate
    // before inserting its absolute factor, so admission and graph fitting
    // share the same camera-position residual without self-validation.
    // The legacy fixed-scale path retains its independent VPR anchor to
    // compensate for factor throttling and asynchronous graph updates.
    if (!config_.pose_graph.window_scale_optimization_enabled &&
        metric_predictor_last_absolute_valid_ &&
        metric_predictor_anchor_vio_valid_ &&
        local_propagation_scale_valid_ &&
        observation.camera_position_v.allFinite())
    {
        const Eigen::Vector2d relative_vio_camera =
            observation.camera_position_v - metric_predictor_anchor_camera_position_v_;
        const Eigen::Vector2d predicted_camera_position =
            metric_predictor_last_absolute_position_en_ +
            std::exp(local_propagation_log_scale_) *
                loose_vpr_common::rotationMatrix2d(
                    metric_predictor_anchor_alignment_yaw_rad_) *
                relative_vio_camera;
        prediction = predicted_camera_position +
            loose_vpr_common::rotationMatrix2d(graph_yaw) *
                observation.camera_offset_body_heading;
    }

    // Candidate source describes how retrieval searched the map; it is not a
    // measurement-validity label.  An independently retrieved result that
    // arrives while tracking is still nominal must therefore not be discarded
    // merely because the state machine has not entered recovery yet.  Keep it
    // outside the ordinary graph when recovery or a non-local correction
    // requires held-out validation. Every recovery uses the same per-node
    // scale graph, including when normal tracking uses the fixed-scale
    // research ablation. Retrieval source alone never establishes
    // measurement validity.
    const bool strong_global_tracking_factor =
        config_.measurement.allow_global_tracking_factor &&
        measurement.status ==
            vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID &&
        quality_evidence_diagnostic_.geometry_pass &&
        measurement.inlier_count >=
            config_.measurement.global_tracking_factor_min_inlier_count &&
        measurement.raw_match_count >=
            config_.measurement.global_tracking_factor_min_raw_match_count &&
        std::isfinite(measurement.inlier_coverage) &&
        measurement.inlier_coverage >=
            config_.measurement.global_tracking_factor_min_inlier_coverage;
    // A delayed prediction-source result shares the suspect prediction. It
    // may support a recovery training set, but cannot refresh absolute health,
    // cancel the probe, or write an absolute factor into the committed graph.
    // Keep this isolation independent of the graph mode used by ablations.
    if ((global_recovery_required_ || global_probe_active_) &&
        measurement.candidate_source !=
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
    {
        observation.role = ObservationRole::kRecovery;
        if (config_.pose_graph.window_scale_optimization_enabled &&
            quality_evidence_diagnostic_.geometry_pass)
        {
            Eigen::Matrix2d recovery_factor_covariance = factor_covariance;
            if (!global_recovery_required_)
                applyPrincipalSupportFactorInflation(
                    measurement,
                    config_.measurement.weak_principal_support_factor_covariance_inflation,
                    &recovery_factor_covariance);
            retainWindowRecoveryCandidateLocked(
                observation, measurement.candidate_source,
                recovery_factor_covariance);
        }
        ++rejected_measurement_count_;
        const std::string detail =
            "prediction-source observation quarantined during global probe/recovery; "
            "training evidence only, absolute health and committed graph unchanged";
        publishStatusLocked(measurement_stamp,
            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_PREDICTED_MEASUREMENT_SUPPRESSED,
            detail, measurement.query_id, measurement.tile_id);
        writeDiagnosticLocked(measurement, &observation.map_position_en,
            (observation.map_position_en - prediction).norm(),
            std::numeric_limits<double>::quiet_NaN(), false,
            detail, nullptr, &observation);
        return false;
    }
    if (config_.pose_graph.window_scale_optimization_enabled &&
        (global_recovery_required_ || global_probe_active_ ||
         (measurement.candidate_source ==
              vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL &&
          !strong_global_tracking_factor &&
          (observation.map_position_en - prediction).norm() >
              config_.measurement.physical_residual_gate_m)))
    {
        observation.role = ObservationRole::kRecovery;
        const bool geometry_valid = measurement.status ==
            vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID &&
            quality_evidence_diagnostic_.geometry_pass;
        Eigen::Matrix2d recovery_factor_covariance = factor_covariance;
        if (!global_recovery_required_)
            applyPrincipalSupportFactorInflation(
                measurement,
                config_.measurement.weak_principal_support_factor_covariance_inflation,
                &recovery_factor_covariance);
        std::string detail = "window-scale recovery rejected invalid matcher geometry";
        const bool retained = geometry_valid &&
            retainWindowRecoveryCandidateLocked(
                observation, measurement.candidate_source,
                recovery_factor_covariance);
        const bool recovered = retained && tryWindowScaleRelocalizationLocked(
            observation, alignment_snapshot, &detail);
        if (recovered)
        {
            updateLocalPairScalePredictorLocked(observation);
            ++accepted_measurement_count_;
            internal_path_publisher_->publish(internal_path_);
            size_t recovered_node = 0;
            findGraphNodeLocked(observation.stamp, &recovered_node);
            updateTemporalConsistencyReferenceLocked(
                observation, measurement_covariance,
                std::exp(graph_nodes_[recovered_node].global_pose[3]));
        }
        else
        {
            ++rejected_measurement_count_;
            if (geometry_valid && !retained)
                detail = "window-scale recovery waits for a causal, spatially separated observation in the active graph";
        }
        publishStatusLocked(measurement_stamp,
            recovered ? vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_RECOVERY_ACCEPTED :
                        vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_SAMPLE,
            detail, measurement.query_id, measurement.tile_id);
        writeDiagnosticLocked(measurement, &observation.map_position_en,
            (observation.map_position_en - prediction).norm(),
            std::numeric_limits<double>::quiet_NaN(), recovered,
            detail, nullptr, &observation);
        return recovered;
    }
    if (global_probe_active_ &&
        tracking_scale_global_confirmation_active_ &&
        measurement.candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
    {
        std::string detail;
        const TrackingScaleConfirmationResult result =
            updateTrackingScaleGlobalConfirmationLocked(
                observation, prediction, graph_node_index, &detail);
        const bool accepted =
            result == TrackingScaleConfirmationResult::kCandidateCommitted ||
            result == TrackingScaleConfirmationResult::kCurrentRetained;
        if (accepted)
        {
            updateLocalPairScalePredictorLocked(observation);
            // An independent global sample that resolves the scale ambiguity
            // is also fresh absolute-position health evidence. It is reserved
            // for hypothesis discrimination rather than added as a graph
            // factor, but health ageing must not start a redundant probe.
            last_measurement_stamp_ = observation.stamp;
            last_absolute_constraint_stamp_ = observation.stamp;
            last_absolute_constraint_distance_m_ =
                measurement_node.cumulative_distance_m;
            clearInnovationRejectionEvidenceLocked();
            consecutive_matcher_failures_ = 0;
            ++accepted_measurement_count_;
            detail += "; refreshed absolute-position health from independent "
                      "global scale evidence";
        }

        if (result !=
            TrackingScaleConfirmationResult::kRecoveryRequested)
        {
            uint8_t event =
                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_SAMPLE;
            if (result ==
                TrackingScaleConfirmationResult::kCandidateCommitted)
            {
                event =
                    vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_UPDATE_ACCEPTED;
            }
            else if (result ==
                         TrackingScaleConfirmationResult::kCurrentRetained)
            {
                event = vpr_loose_msgs::msg::LooseVprFusionStatus::
                    EVENT_GLOBAL_PROBE_CANCELLED;
            }
            publishStatusLocked(
                measurement_stamp, event, detail,
                measurement.query_id, measurement.tile_id);
        }
        writeDiagnosticLocked(
            measurement, &observation.map_position_en,
            (observation.map_position_en - prediction).norm(),
            std::numeric_limits<double>::quiet_NaN(), accepted,
            detail, nullptr, &observation);
        if (accepted)
        {
            updateTemporalConsistencyReferenceLocked(
                observation, measurement_covariance,
                std::exp(measurement_node.global_pose[3]));
        }
        return accepted;
    }

    if (global_probe_active_ &&
        measurement.candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
    {
        LocalRecoveryObservation probe;
        probe.observation = observation;
        probe.predicted_camera_position_en = prediction;
        recovery_estimator_.appendLocalObservation(
            &global_probe_local_observations_, probe);
        recovery_estimator_.appendObservation(
            &global_probe_observations_, observation);

        std::ostringstream detail;
        bool promote_to_recovery = false;
        bool scale_aware_probe_recovery = false;
        bool cancel_probe = false;

        // A fixed-scale probe can fail even when the independent global
        // observations themselves form a valid Sim(2) trajectory.  This is
        // the characteristic signature of VIO scale drift: the correction
        // between map and graph changes with travelled distance, so the
        // local SE(2) residual pool has no constant-translation inliers.
        // Validate the raw global pool directly and let the normal
        // scale-aware recovery transaction handle it.
        if (!global_probe_tracking_hypothesis_valid_ &&
            global_probe_observations_.size() >=
                static_cast<size_t>(config_.bootstrap.min_samples))
        {
            const BootstrapSolution raw_scale_probe =
                solveObservationSetLocked(
                    &global_probe_observations_, true);
            const size_t current_probe_index =
                global_probe_observations_.size() - 1;
            const bool current_probe_inlier = raw_scale_probe.valid &&
                std::find(raw_scale_probe.inliers.begin(),
                          raw_scale_probe.inliers.end(),
                          current_probe_index) != raw_scale_probe.inliers.end();
            const double required_scale_baseline_m =
                runtimeScaleBaselineM(config_);
            if (raw_scale_probe.valid && current_probe_inlier &&
                raw_scale_probe.baseline_m >= required_scale_baseline_m &&
                raw_scale_probe.rmse_m <= config_.bootstrap.max_rmse_m &&
                raw_scale_probe.inliers.size() >=
                    static_cast<size_t>(config_.bootstrap.min_samples) &&
                bootstrap_estimator_.uniqueTileCount(
                    global_probe_observations_, &raw_scale_probe.inliers) >=
                    static_cast<size_t>(config_.bootstrap.min_unique_tiles))
            {
                promote_to_recovery = true;
                scale_aware_probe_recovery = true;
                detail << "raw global probe forms an independent Sim(2) "
                       << "consensus: scale=" << std::fixed
                       << std::setprecision(4) << raw_scale_probe.scale
                       << ", baseline=" << std::setprecision(2)
                       << raw_scale_probe.baseline_m << "m, RMSE="
                       << raw_scale_probe.rmse_m
                       << "m; promote to scale-aware recovery";
            }
        }

        if (global_probe_tracking_hypothesis_valid_)
        {
            double seed_residual_m =
                std::numeric_limits<double>::quiet_NaN();
            double seed_chi2 =
                std::numeric_limits<double>::quiet_NaN();
            const bool confirms_tracking_hypothesis =
                recovery_estimator_.localProposalConsistent(
                    global_probe_tracking_hypothesis_.correction,
                    global_probe_tracking_hypothesis_.estimates_yaw,
                    probe, &seed_residual_m, &seed_chi2);
            if (confirms_tracking_hypothesis)
            {
                recovery_estimator_.appendLocalObservation(
                    &global_probe_confirming_observations_, probe);
                recovery_estimator_.appendLocalObservation(
                    &recovery_hint_observations_, probe);
            }
            else
            {
                recovery_estimator_.appendLocalObservation(
                    &global_probe_contradicting_observations_, probe);
            }

            LocalRecoverySolution confirming_consensus;
            LocalRecoverySolution contradicting_consensus;
            // Do not overwrite an already confirmed raw Sim(2) promotion.
            // The fixed-scale hypothesis is a separate explanation; when the
            // independent global pool has already formed a valid scale-aware
            // consensus, that evidence must survive this branch and request
            // recovery immediately instead of waiting for the fixed-scale
            // confirmation budget to expire.
            const bool fixed_scale_promote =
                recovery_estimator_.postRecoveryFailureEvidenceSufficient(
                    global_probe_confirming_observations_,
                    &confirming_consensus);
            promote_to_recovery = promote_to_recovery || fixed_scale_promote;
            cancel_probe = !promote_to_recovery &&
                recovery_estimator_.postRecoveryFailureEvidenceSufficient(
                    global_probe_contradicting_observations_,
                    &contradicting_consensus);

            const auto local_pool_baseline = [this](
                const std::deque<LocalRecoveryObservation>& observations) {
                std::vector<size_t> indices(observations.size());
                for (size_t index = 0; index < indices.size(); ++index)
                    indices[index] = index;
                return recovery_estimator_.localBaseline(
                    observations, indices);
            };
            detail << "quarantine innovation-triggered global probe: "
                   << (confirms_tracking_hypothesis ? "confirming" : "contradicting")
                   << " sample residual=" << std::fixed
                   << std::setprecision(2) << seed_residual_m
                   << "m chi2=" << seed_chi2
                   << ", confirmation="
                   << global_probe_confirming_observations_.size() << "/"
                   << recovery_estimator_.localMinimumSamples()
                   << " over "
                   << local_pool_baseline(
                          global_probe_confirming_observations_)
                   << "/" << recovery_estimator_.localMinimumBaseline()
                   << "m, contradiction="
                   << global_probe_contradicting_observations_.size()
                   << "/" << recovery_estimator_.localMinimumSamples()
                   << " over "
                   << local_pool_baseline(
                          global_probe_contradicting_observations_)
                   << "/" << recovery_estimator_.localMinimumBaseline()
                   << "m; graph remains unchanged";
            if (promote_to_recovery)
            {
                detail << "; independent global evidence confirms the tracking "
                       << "innovation hypothesis, promote to formal recovery";
            }
            else if (cancel_probe)
            {
                detail << "; independent global evidence forms a coherent "
                       << "alternative, reject the tracking hypothesis and cancel probe";
            }
        }
        else
        {
            recovery_estimator_.appendLocalObservation(
                &recovery_hint_observations_, probe);
            LocalRecoverySolution probe_consensus;
            const bool fixed_scale_promote =
                recovery_estimator_.postRecoveryFailureEvidenceSufficient(
                    global_probe_local_observations_, &probe_consensus);
            promote_to_recovery = promote_to_recovery || fixed_scale_promote;
            detail << "quarantine global-probe observation "
                   << global_probe_local_observations_.size() << "/"
                   << recovery_estimator_.localMinimumSamples()
                   << ", fixed-scale baseline="
                   << std::fixed << std::setprecision(2)
                   << probe_consensus.baseline_m << "/"
                   << recovery_estimator_.localMinimumBaseline()
                   << "m, current-position residual="
                   << (observation.map_position_en - prediction).norm()
                   << "m; graph remains unchanged";
            if (promote_to_recovery)
            {
                detail << "; coherent probe evidence spans "
                       << probe_consensus.baseline_m
                       << "m, promote to formal recovery";
            }
        }

        if (promote_to_recovery)
        {
            requestGlobalRecoveryLocked(
                measurement_stamp, detail.str(),
                measurement.query_id, measurement.tile_id,
                scale_aware_probe_recovery);
        }
        else if (cancel_probe)
        {
            cancelGlobalProbeLocked(measurement_stamp, detail.str());
        }
        else
        {
            publishStatusLocked(
                measurement_stamp,
                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_SAMPLE,
                detail.str(), measurement.query_id, measurement.tile_id);
        }
        writeDiagnosticLocked(
            measurement, &observation.map_position_en,
            (observation.map_position_en - prediction).norm(),
            std::numeric_limits<double>::quiet_NaN(), false,
            detail.str(), nullptr, &observation);
        return false;
    }
    // Measure VIO distance and time since the last absolute constraint.
    const double distance_since_absolute = last_absolute_constraint_stamp_.nanoseconds() == 0 ? 0.0 :
        std::abs(measurement_node.cumulative_distance_m - last_absolute_constraint_distance_m_);
    const double time_since_absolute = last_absolute_constraint_stamp_.nanoseconds() == 0 ? 0.0 :
        std::abs((observation.stamp - last_absolute_constraint_stamp_).seconds());
    // Approximate VIO prediction covariance.
    const double process_variance = std::pow(config_.measurement.innovation_minimum_sigma_m, 2.0) +
        std::pow(config_.measurement.innovation_drift_sigma_per_sqrt_m, 2.0) * distance_since_absolute +
        std::pow(config_.measurement.innovation_random_walk_m_per_sqrt_s, 2.0) * time_since_absolute;
    // Construct innovation covariance.
    Eigen::Matrix2d innovation_covariance =
        measurement_covariance + process_variance * Eigen::Matrix2d::Identity();
    // Perform LDLT decomposition on the innovation covariance.
    Eigen::LDLT<Eigen::Matrix2d> innovation_solver(innovation_covariance);
    if (innovation_solver.info() != Eigen::Success || !innovation_solver.isPositive())
    {
        ++rejected_measurement_count_;
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_UPDATE_NUMERICAL_FAILURE,
                            "innovation covariance is not positive definite",
                            measurement.query_id, measurement.tile_id);
        return false;
    }
    // Compute the innovation, i.e., the measured position minus the predicted position.
    const Eigen::Vector2d innovation = observation.map_position_en - prediction;
    // Compute the normalized innovation squared, i.e., the squared Mahalanobis distance.
    last_innovation_chi2_ = innovation.dot(innovation_solver.solve(innovation));
    FusionInnovationDiagnostic innovation_diagnostic;
    innovation_diagnostic.valid = true;
    innovation_diagnostic.residual_en = innovation;
    innovation_diagnostic.matcher_measurement_covariance_en =
        observation.matcher_covariance_en;
    innovation_diagnostic.effective_measurement_covariance_en =
        measurement_covariance;
    innovation_diagnostic.innovation_covariance_en = innovation_covariance;
    innovation_diagnostic.covariance_inflation = covariance_inflation;
    innovation_diagnostic.factor_covariance_inflation =
        factor_covariance_inflation;
    innovation_diagnostic.process_variance = process_variance;
    innovation_diagnostic.delay_covariance_en =
        observation.delay_covariance_en;
    innovation_diagnostic.delay_variance_m2 =
        0.5 * observation.delay_covariance_en.trace();
    innovation_diagnostic.alignment_covariance_in_gate = false;
    innovation_diagnostic.odometry_association_mode =
        odometryAssociationModeName(observation.odometry_association_mode);
    innovation_diagnostic.gate_threshold =
        config_.measurement.innovation_chi2_gate;
    innovation_diagnostic.degrees_of_freedom = 2;

    if (measurement.candidate_source ==
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION)
    {
        evaluateTemporalConsistencyLocked(
            observation, measurement_covariance,
            std::exp(measurement_node.global_pose[3]));
        if (!global_recovery_required_ && measurement.status ==
            vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID)
        {
            // Refresh the score after temporal consistency has been evaluated
            // so prediction candidates include all available context.
            quality_evidence_diagnostic_ = evaluateQualityEvidence(
                measurement, temporal_consistency_diagnostic_);
        }
    }
    if (measurement.candidate_source ==
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION)
        updateTrackingScaleLocalShadowLocked(observation);
    // Absolute innovation answers whether the propagated state agrees with
    // the map; it must not also decide whether the map measurement is valid.
    // A spatially separated VPR displacement that agrees with VIO relative
    // motion provides independent multi-frame validation even when a stale
    // long-baseline scale makes the absolute prediction inaccurate.
    const bool relative_motion_validated =
        measurement.candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION &&
        temporal_consistency_diagnostic_.evaluated &&
        temporal_consistency_diagnostic_.reference_valid &&
        temporal_consistency_diagnostic_.baseline_sufficient &&
        temporal_consistency_diagnostic_.consistent;
    // During an adaptive scale transition the active graph can temporarily
    // predict a large absolute residual even when the local scale shadow has
    // independently consistent multi-tile geometry.  In that case the fixed
    // physical gate and repeated-tile throttle would starve the graph of the
    // very observations needed to finish the transition. Admit only strong
    // matcher evidence, and cap the residual by a fraction of the validated
    // metric shadow baseline.
    const double scale_transition_residual_gate_m =
        std::max(config_.measurement.physical_residual_gate_m,
                 0.75 * tracking_scale_local_shadow_diagnostic_.baseline_m);
    const double shadow_latest_residual_gate_m = std::max(
        8.0,
        3.0 * tracking_scale_local_shadow_diagnostic_.rmse_m + 5.0);
    const bool scale_transition_admission =
        adaptive_sim2_tracking_active_ &&
        measurement.candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION &&
        measurement.status ==
            vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID &&
        tracking_scale_local_shadow_diagnostic_.valid &&
        tracking_scale_local_shadow_diagnostic_.sample_count >=
            static_cast<size_t>(config_.bootstrap.min_samples) &&
        tracking_scale_local_shadow_diagnostic_.unique_tile_count >= 2 &&
        std::isfinite(tracking_scale_local_shadow_diagnostic_.baseline_m) &&
        tracking_scale_local_shadow_diagnostic_.baseline_m >=
            config_.pose_graph.adaptive_sim2_min_baseline_m &&
        std::isfinite(tracking_scale_local_shadow_diagnostic_.rmse_m) &&
        tracking_scale_local_shadow_diagnostic_.rmse_m <=
            config_.bootstrap.max_rmse_m &&
        measurement.inlier_count >=
            config_.measurement.global_tracking_factor_min_inlier_count &&
        std::isfinite(measurement.reprojection_rmse_px) &&
        measurement.reprojection_rmse_px <= 4.0 &&
        std::isfinite(measurement.inlier_coverage) &&
        measurement.inlier_coverage >= 0.15 &&
        tracking_scale_local_shadow_diagnostic_.latest_observation_inlier &&
        std::isfinite(
            tracking_scale_local_shadow_diagnostic_.latest_observation_residual_m) &&
        tracking_scale_local_shadow_diagnostic_.latest_observation_residual_m <=
            shadow_latest_residual_gate_m &&
        std::isfinite(scale_transition_residual_gate_m) &&
        innovation.norm() <= scale_transition_residual_gate_m;
    // Evidence is a confidence signal rather than an independent validity
    // test.  Keep geometrically valid candidates in the graph, but reduce
    // their influence with a bounded covariance inflation.  This prevents a
    // weak-texture run of low scores from starving absolute-health tracking
    // and cascading into global recovery.
    double quality_covariance_inflation = 1.0;
    if (config_.measurement.quality_evidence_enabled &&
        measurement.candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION &&
        !global_recovery_required_ &&
        quality_evidence_diagnostic_.evaluated)
    {
        quality_covariance_inflation = qualityEvidenceCovarianceInflation(
            quality_evidence_diagnostic_);
        if (quality_covariance_inflation > 1.0)
        {
            factor_covariance *= quality_covariance_inflation;
            innovation_diagnostic.factor_covariance_inflation =
                factor_covariance_inflation * quality_covariance_inflation;
        }
    }

    // Only ordinary tracking factors use this confidence penalty. All gates
    // above and below continue to use measurement_covariance, not this copy;
    // bootstrap and independent global recovery retain their existing model.
    if (!global_recovery_required_)
    {
        const double support_inflation = applyPrincipalSupportFactorInflation(
            measurement,
            config_.measurement.weak_principal_support_factor_covariance_inflation,
            &factor_covariance);
        innovation_diagnostic.factor_covariance_inflation *= support_inflation;
    }

    const auto quarantine_window_candidate = [this, &measurement, &observation,
                                               &factor_covariance]() {
        if (config_.pose_graph.window_scale_optimization_enabled &&
            measurement.status ==
                vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID &&
            quality_evidence_diagnostic_.geometry_pass)
            retainWindowRecoveryCandidateLocked(
                observation, measurement.candidate_source, factor_covariance);
    };

    std::string tracking_health_detail;
    if (measurement.candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION &&
        !relative_motion_validated &&
        updateTrackingHealthMonitorLocked(
            observation, prediction, innovation.norm(),
            &tracking_health_detail))
    {
        quarantine_window_candidate();
        // A short consensus may change retrieval mode only.  Keep its
        // triggering observation out of the graph until global evidence
        // independently confirms that normal tracking has failed.
        ++rejected_measurement_count_;
        publishStatusLocked(
            measurement_stamp,
            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_PROBE_STARTED,
            tracking_health_detail, measurement.query_id,
            measurement.tile_id);
        writeDiagnosticLocked(
            measurement, &observation.map_position_en,
            innovation.norm(), last_innovation_chi2_, false,
            tracking_health_detail, &innovation_diagnostic);
        FUSION_WARN("[LooseVprFusion] %s", tracking_health_detail.c_str());
        return false;
    }

    /* Measurement covariance must not hide a physically implausible position
    jump. Quarantined measurements request generic recovery only after a full
    coherent baseline; a pre-existing long-baseline scale proposal may instead
    request scale-aware recovery after independent validation. */
    // Keep a covariance-independent guard for predicted observations.  This
    // gate is intentionally independent of the RANSAC threshold so that
    // physical tracking policy can be tuned without changing geometric
    // consensus or recovery validation.
    const double physical_residual_gate_m =
        config_.measurement.physical_residual_gate_m;
    const bool global_factor_admitted = strong_global_tracking_factor &&
        measurement.candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL &&
        !global_recovery_required_ && !global_probe_active_;
    const bool physical_residual_rejected =
        innovation.norm() > physical_residual_gate_m;
    const bool statistical_innovation_rejected =
        !std::isfinite(last_innovation_chi2_) ||
        last_innovation_chi2_ > config_.measurement.innovation_chi2_gate;
    // A relative-motion-consistent observation is useful evidence that the
    // VIO scale may be wrong, but it does not by itself validate the absolute
    // position.  Likewise, scale-transition admission is only an evidence
    // path; it must not bypass the physical innovation guard.  Quarantine
    // large-residual observations for the scale/recovery pool instead of
    // committing them directly to the active pose graph.
    if (!global_recovery_required_ &&
        measurement.candidate_source ==
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION &&
        !global_factor_admitted &&
        physical_residual_rejected)
    {
        quarantine_window_candidate();
        const bool probe_was_active = global_probe_active_;
        std::string scale_recovery_detail;
        const bool require_scale_recovery =
            !probe_was_active && tryEarlyScaleRecoveryEvidenceLocked(
                observation, &scale_recovery_detail);
        LocalRecoverySolution rejection_consensus;
        const bool request_generic_recovery =
            recordInnovationRejectionEvidenceLocked(
                observation, prediction, &rejection_consensus);
        const bool request_recovery = !probe_was_active &&
            (require_scale_recovery || request_generic_recovery);
        ++rejected_measurement_count_;
        std::ostringstream detail;
        detail << "quarantine ordinary measurement on physical residual: residual="
               << std::fixed << std::setprecision(2) << innovation.norm()
               << "m exceeds " << physical_residual_gate_m
               << "m, preceding matcher failures=" << preceding_matcher_failures
               << "; rejection pool=" << consecutive_innovation_rejections_
               << ", coherent inliers=" << rejection_consensus.inliers.size()
               << "/" << config_.bootstrap.min_samples
               << ", baseline=" << rejection_consensus.baseline_m << "/"
               << config_.bootstrap.min_baseline_m << "m";
        if (!scale_recovery_detail.empty())
            detail << "; " << scale_recovery_detail;
        if (relative_motion_validated || scale_transition_admission)
        {
            detail << "; relative/scale-transition evidence retained for "
                   << "scale-recovery only; absolute graph factor deferred";
        }
        if (!tracking_health_detail.empty())
            detail << "; " << tracking_health_detail;
        if (request_recovery)
        {
            detail << "; request "
                   << (require_scale_recovery ? "scale-aware " : "")
                   << "independent global recovery";
            requestGlobalRecoveryLocked(measurement_stamp, detail.str(),
                                        measurement.query_id, measurement.tile_id,
                                        require_scale_recovery);
        }
        else
        {
            detail << (probe_was_active
                           ? "; global probe active; ordinary residual remains quarantined"
                           : "; wait for temporally consistent evidence or health-budget exhaustion");
        }
        publishStatusLocked(
            measurement_stamp,
            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_PREDICTED_MEASUREMENT_SUPPRESSED,
            detail.str(), measurement.query_id, measurement.tile_id);
        writeDiagnosticLocked(measurement, &observation.map_position_en,
                              innovation.norm(), last_innovation_chi2_,
                              false, detail.str(), &innovation_diagnostic);
        FUSION_WARN("[LooseVprFusion] %s", detail.str().c_str());
        return false;
    }

    if (global_recovery_required_)
    {
        // Recovery promotion and completion still require independent
        // global-retrieval evidence.
        if (measurement.candidate_source !=
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
        {
            quarantine_window_candidate();
            ++rejected_measurement_count_;
            const std::string detail = "predicted source cannot contribute to global recovery";
            publishStatusLocked(measurement_stamp,
                                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_PREDICTED_MEASUREMENT_SUPPRESSED,
                                detail, measurement.query_id, measurement.tile_id);
            writeDiagnosticLocked(measurement, &observation.map_position_en,
                                  innovation.norm(), last_innovation_chi2_, false,
                                  detail, &innovation_diagnostic);
            return false;
        }

        LocalRecoveryObservation recovery_hint;
        recovery_hint.observation = observation;
        recovery_hint.predicted_camera_position_en = prediction;
        recovery_estimator_.appendLocalObservation(
            &recovery_hint_observations_, recovery_hint);

        std::string recovery_detail;
        // Global recovery core function.
        if (tryConsistentRelocalizationLocked(
                observation, alignment_snapshot, &recovery_detail))
        {
            updateLocalPairScalePredictorLocked(observation);
            ++accepted_measurement_count_;
            internal_path_publisher_->publish(internal_path_);
            publishStatusLocked(measurement_stamp,
                                vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_GLOBAL_RECOVERY_ACCEPTED,
                                recovery_detail, measurement.query_id, measurement.tile_id);
            writeDiagnosticLocked(measurement, &observation.map_position_en,
                                  innovation.norm(), last_innovation_chi2_, true,
                                  recovery_detail, &innovation_diagnostic,
                                  &observation);
            size_t recovered_node_index = 0;
            const double recovered_scale =
                findGraphNodeLocked(observation.stamp, &recovered_node_index) ?
                    std::exp(graph_nodes_[recovered_node_index].global_pose[3]) :
                    std::exp(graph_nodes_.back().global_pose[3]);
            updateTemporalConsistencyReferenceLocked(
                observation, measurement_covariance, recovered_scale);
            return true;
        }
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_NONE,
                            recovery_detail, measurement.query_id, measurement.tile_id);
        writeDiagnosticLocked(measurement, &observation.map_position_en,
                              innovation.norm(), last_innovation_chi2_, false,
                              recovery_detail, &innovation_diagnostic,
                              &observation);
        return false;
    }

    // Reject the measurement if the normalized innovation exceeds the configured gate threshold.
    if (statistical_innovation_rejected && !global_factor_admitted)
    {
        quarantine_window_candidate();
        const bool probe_was_active = global_probe_active_;
        std::string scale_recovery_detail;
        const bool require_scale_recovery =
            !probe_was_active && measurement.candidate_source ==
                vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION &&
            tryEarlyScaleRecoveryEvidenceLocked(
                observation, &scale_recovery_detail);
        LocalRecoverySolution rejection_consensus;
        const bool request_generic_recovery =
            recordInnovationRejectionEvidenceLocked(
                observation, prediction, &rejection_consensus);
        const bool request_recovery = !probe_was_active &&
            (require_scale_recovery || request_generic_recovery);
        ++rejected_measurement_count_;
        std::ostringstream detail;
        detail << "pose-graph innovation gate rejected residual=" << std::fixed << std::setprecision(2)
               << innovation.norm() << "m chi2=" << last_innovation_chi2_
               << " rejection_pool=" << consecutive_innovation_rejections_
               << " coherent_inliers=" << rejection_consensus.inliers.size()
               << " baseline=" << rejection_consensus.baseline_m << "m";
        if (!scale_recovery_detail.empty())
            detail << "; " << scale_recovery_detail;
        if (relative_motion_validated || scale_transition_admission)
        {
            detail << "; relative/scale-transition evidence retained for "
                   << "scale-recovery only; absolute graph factor deferred";
        }
        if (!tracking_health_detail.empty())
            detail << "; " << tracking_health_detail;
        if (request_recovery)
            detail << "; temporally consistent innovation contradictions request "
                   << (require_scale_recovery ? "scale-aware " : "")
                   << "global recovery";
        else
            detail << (probe_was_active
                           ? "; global probe active; ordinary innovation remains quarantined"
                           : "; waiting for multi-frame temporal consistency or health-budget exhaustion");
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_UPDATE_REJECTED_INNOVATION,
                            detail.str(), measurement.query_id, measurement.tile_id);
        if (request_recovery)
        {
            std::ostringstream reason;
            if (require_scale_recovery)
            {
                reason << scale_recovery_detail;
            }
            else
            {
                reason << rejection_consensus.inliers.size()
                       << " temporally consistent innovation rejections over "
                       << std::fixed << std::setprecision(2)
                       << rejection_consensus.baseline_m << "m";
            }
            requestGlobalRecoveryLocked(measurement_stamp, reason.str(),
                                        measurement.query_id, measurement.tile_id,
                                        require_scale_recovery);
        }
        writeDiagnosticLocked(measurement, &observation.map_position_en,
                              innovation.norm(), last_innovation_chi2_, false,
                              detail.str(), &innovation_diagnostic);
        FUSION_WARN_THROTTLE(1.0, "[LooseVprFusion] reject pose-graph innovation %.2f (%.2fm, consecutive=%u)",
                          last_innovation_chi2_, innovation.norm(), consecutive_innovation_rejections_);
        return false;
    }

    last_measurement_stamp_ = observation.stamp;
    last_absolute_constraint_stamp_ = observation.stamp;
    last_absolute_constraint_distance_m_ = measurement_node.cumulative_distance_m;
    clearInnovationRejectionEvidenceLocked();
    consecutive_matcher_failures_ = 0;
    ++accepted_measurement_count_;
    updateLocalPairScalePredictorLocked(observation);
    *alignment_snapshot = alignment_;
    const bool update_metric_anchor =
        innovation.norm() <=
        config_.measurement.metric_predictor_anchor_max_innovation_m;
    updateMetricPredictorFromAcceptedVprLocked(
        observation, measurement_node,
        update_metric_anchor);
    if (global_probe_active_ &&
        !tracking_scale_global_confirmation_active_ &&
        !global_probe_tracking_hypothesis_valid_)
        cancelGlobalProbeLocked(
            measurement_stamp,
            "a delayed predicted-tile observation restored absolute-position health");

    std::string tracking_scale_detail;
    if (measurement.candidate_source ==
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION)
    {
        // A valid predicted-tile observation may update the scale proposal.
        tryValidatedTrackingScaleUpdateLocked(observation, &tracking_scale_detail);
        if (global_recovery_required_)
        {
            writeDiagnosticLocked(measurement, &observation.map_position_en,
                                  innovation.norm(), last_innovation_chi2_, false,
                                  tracking_scale_detail, &innovation_diagnostic);
            return false;
        }
    }

    if (throttle_same_tile_factor && !scale_transition_admission)
    {
        std::string detail =
            "measurement accepted for health; correlated same-tile pose-graph factor throttled";
        if (!tracking_health_detail.empty())
            detail += "; " + tracking_health_detail;
        if (!tracking_scale_detail.empty()) detail += "; " + tracking_scale_detail;
        publishStatusLocked(measurement_stamp,
                            vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_UPDATE_ACCEPTED,
                            detail, measurement.query_id, measurement.tile_id);
        writeDiagnosticLocked(measurement, &observation.map_position_en,
                              innovation.norm(), last_innovation_chi2_, true, detail,
                              &innovation_diagnostic);
        // Factor throttling removes correlated graph information, not the
        // measurement itself.  Keep the temporal-consistency anchor current
        // so subsequent validation remains local instead of comparing against
        // a stale observation across a long, scale-varying flight segment.
        updateTemporalConsistencyReferenceLocked(
            observation, measurement_covariance,
            std::exp(measurement_node.global_pose[3]));
        return false;
    }

    absolute_constraints_.push_back({graph_node_index, observation.query_id, observation.tile_id,
                                     measurement.candidate_source,
                                     observation.role,
                                     observation.camera_offset_body_heading,
                                     observation.map_position_en, factor_covariance});
    if (update_metric_anchor)
        updateRecoverySearchReferenceLocked(observation, measurement_node);
    last_tile_constraint_stamp_[measurement.tile_id] = observation.stamp;
    last_tile_constraint_camera_position_v_[measurement.tile_id] =
        observation.camera_position_v;
    const bool validated_nonlocal_commit = relative_motion_validated &&
        innovation.norm() >
            std::max(3.0, config_.measurement.minimum_sigma_m);
    requestPoseGraphOptimizationLocked(
        observation.stamp, measurement.query_id, measurement.tile_id,
        validated_nonlocal_commit);
    std::ostringstream tracking_detail;
    tracking_detail
        << "robust absolute-position constraint accepted; "
        << poseGraphOptimizationModeName(
               routine_pose_graph_optimization_mode_)
        << " tracking solve requested"
        << (routine_pose_graph_optimization_mode_ ==
                    PoseGraphOptimizationMode::kScaleTransition
                ? " with adaptive log-scale transition"
                : (routine_pose_graph_optimization_mode_ ==
                           PoseGraphOptimizationMode::kLocalScale
                       ? " with per-node local scale optimized"
                       : " with translation scale frozen"));
    if (validated_nonlocal_commit)
    {
        tracking_detail << "; absolute innovation was not used as a validity "
                           "gate because spatially separated relative-motion "
                           "evidence was consistent";
    }
    if (factor_sigma_m != config_.measurement.minimum_sigma_m)
    {
        tracking_detail << "; pose-graph VPR sigma floor="
                        << std::fixed << std::setprecision(2)
                        << factor_sigma_m << "m (admission floor="
                        << config_.measurement.minimum_sigma_m << "m)";
    }
    if (tile_has_prior_constraint &&
        config_.measurement.adaptive_same_tile_inflation_enabled)
    {
        tracking_detail << "; adaptive same-tile inflation="
                        << std::fixed << std::setprecision(2)
                        << covariance_inflation << " (dt="
                        << same_tile_delta_sec << "s, baseline="
                        << same_tile_baseline_m << "m, independent_tiles="
                        << independent_tile_count << ")";
    }
    if (tile_has_prior_constraint &&
        std::abs(factor_covariance_inflation - covariance_inflation) > 1e-9)
    {
        tracking_detail << "; factor-only same-tile inflation="
                        << std::fixed << std::setprecision(2)
                        << factor_covariance_inflation;
    }
    std::string detail = tracking_detail.str();
    if (!tracking_health_detail.empty())
        detail += "; " + tracking_health_detail;
    if (!tracking_scale_detail.empty()) detail += "; " + tracking_scale_detail;
    publishStatusLocked(measurement_stamp,
                        vpr_loose_msgs::msg::LooseVprFusionStatus::EVENT_UPDATE_ACCEPTED,
                        detail,
                        measurement.query_id, measurement.tile_id);
    writeDiagnosticLocked(measurement, &observation.map_position_en,
                          innovation.norm(), last_innovation_chi2_, true, detail,
                          &innovation_diagnostic);
    updateTemporalConsistencyReferenceLocked(
        observation, measurement_covariance,
        std::exp(measurement_node.global_pose[3]));
    // The worker publishes the immediate internal graph path after commit.
    // Public odometry/alignment advance only on the next VIO sample so the
    // causal output cannot jump from this timer thread.
    return false;
}

Alignment LooseVprFusion::updateSmoothedOutputLocked(
    const OdomSample& current, double target_scale)
{
    constexpr double kRecoverySmoothingTimeConstantScale = 1.0 / 3.0;
    const double smoothing_scale = recovery_output_convergence_active_ ?
        kRecoverySmoothingTimeConstantScale : 1.0;
    const Alignment result = trajectory_.updateSmoothedOutput(
        current, graph_nodes_.back(), target_scale, global_alignment_,
        global_alignment_valid_, alignment_, smoothing_scale,
        &smoothed_output_state_);

    if (recovery_output_convergence_active_ && smoothed_output_state_.valid)
    {
        const GraphNode& target = graph_nodes_.back();
        const double position_gap_m =
            (smoothed_output_state_.position_en -
             Eigen::Vector2d(target.global_pose[0], target.global_pose[1])).norm();
        const double yaw_gap_rad = std::abs(
            loose_vpr_common::normalizeAngleRadians(
                smoothed_output_state_.yaw_rad - target.global_pose[2]));
        if (position_gap_m <= config_.bootstrap.translation_sigma_floor_m &&
            yaw_gap_rad <= loose_vpr_common::degreesToRadians(
                config_.bootstrap.yaw_sigma_floor_deg))
        {
            recovery_output_convergence_active_ = false;
            FUSION_INFO("[LooseVprFusion] public output completed accelerated post-recovery convergence: position gap %.2fm, yaw gap %.2fdeg",
                     position_gap_m,
                     loose_vpr_common::radiansToDegrees(yaw_gap_rad));
        }
    }
    return result;
}

void LooseVprFusion::publishFusionOutputs(const nav_msgs::msg::Odometry& input)
{
    // The optimized graph is an immediate target used by retrieval.  The
    // public output is causal: it propagates every VIO increment and
    // approaches graph corrections over time without rewriting history.
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_ || graph_nodes_.empty()) return;

    const bool external_scale_se2_mode =
        config_.pose_graph.se2_only_graph_enabled;
    const double vio_translation_scale = external_scale_se2_mode &&
        !config_.pose_graph.window_scale_optimization_enabled &&
        local_propagation_scale_valid_ ?
        std::exp(local_propagation_log_scale_) :
        std::exp(graph_nodes_.back().global_pose[3]);
    const Alignment internal_alignment = alignment_;
    const Eigen::Vector2d internal_metric_position(
        graph_nodes_.back().global_pose[0], graph_nodes_.back().global_pose[1]);
    const bool metric_position_valid = (external_scale_se2_mode ||
        config_.pose_graph.window_scale_optimization_enabled) &&
        internal_metric_position.allFinite();
    const nav_msgs::msg::Odometry internal_output = trajectory_.transformedOdometry(
        input, internal_alignment, vio_translation_scale,
        internal_metric_position, metric_position_valid);

    OdomSample current;
    current.stamp = rclcpp::Time(input.header.stamp);
    current.position_v = Eigen::Vector3d(
        input.pose.pose.position.x,
        input.pose.pose.position.y,
        input.pose.pose.position.z);
    current.orientation_vb = Eigen::Quaterniond(
        input.pose.pose.orientation.w,
        input.pose.pose.orientation.x,
        input.pose.pose.orientation.y,
        input.pose.pose.orientation.z);
    current.orientation_vb.normalize();
    const Alignment smoothed_alignment = updateSmoothedOutputLocked(
        current, vio_translation_scale);
    const nav_msgs::msg::Odometry output = trajectory_.transformedOdometry(
        input, smoothed_alignment, vio_translation_scale,
        smoothed_output_state_.position_en,
        metric_position_valid && smoothed_output_state_.valid);

    geometry_msgs::msg::PoseStamped result_pose;
    result_pose.header = output.header;
    result_pose.pose = output.pose.pose;
    output_.writeResultPose(result_pose);

    geometry_msgs::msg::PoseStamped internal_result_pose;
    internal_result_pose.header = internal_output.header;
    internal_result_pose.pose = internal_output.pose.pose;
    output_.writeInternalResultPose(internal_result_pose);
    output_.flushResult();

    internal_odometry_publisher_->publish(internal_output);
    trajectory_.appendPathPose(&internal_path_, internal_output);
    internal_path_publisher_->publish(internal_path_);

    fused_odometry_publisher_->publish(output);
    trajectory_.appendPathPose(&fused_path_, output);
    fused_path_publisher_->publish(fused_path_);
    publishAlignment(rclcpp::Time(input.header.stamp), smoothed_alignment);
}

void LooseVprFusion::publishAlignment(const rclcpp::Time& stamp, const Alignment& alignment) const
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = config_.frames.map_frame;
    transform.child_frame_id = config_.frames.vins_frame;
    transform.transform.translation.x = alignment.state(0);
    transform.transform.translation.y = alignment.state(1);
    transform.transform.translation.z = config_.geodesy.vertical_offset_m;
    transform.transform.rotation.z = std::sin(alignment.state(2) / 2.0);
    transform.transform.rotation.w = std::cos(alignment.state(2) / 2.0);
    if (config_.frames.publish_alignment_tf)
        transform_broadcaster_->sendTransform(transform);

    geometry_msgs::msg::PoseWithCovarianceStamped message;
    message.header = transform.header;
    trajectory_.fillAlignmentPose(&message.pose, alignment, true);
    alignment_publisher_->publish(message);
}

}  // namespace loose_vpr_fusion
