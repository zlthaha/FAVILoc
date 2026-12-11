#include "loose_vpr_fusion/fusion_config.h"

#include "loose_vpr_fusion/ros2_logging.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <cstddef>

namespace loose_vpr_fusion
{

double runtimeScaleBaselineM(const FusionConfig& config)
{
    const double short_geometry_floor_m = std::max(
        config.bootstrap.min_pair_baseline_m,
        4.0 * config.bootstrap.min_sample_separation_m);
    // Proposal and validation each need this baseline. Half of the
    // absolute-position health distance keeps scale commits on a long,
    // independently validated geometry while remaining below epoch bootstrap.
    const double adaptive_horizon_m = std::max(
        short_geometry_floor_m,
        0.5 * config.recovery.max_distance_without_absolute_m);
    return std::min(config.bootstrap.min_baseline_m, adaptive_horizon_m);
}

double adaptiveSameTileCovarianceInflation(
    const FusionMeasurementConfig& config,
    double same_tile_delta_sec,
    double same_tile_baseline_m,
    std::size_t independent_tile_count,
    double baseline_reference_m)
{
    const double maximum = std::max(1.0,
                                    config.same_tile_covariance_inflation);
    const double minimum = std::max(
        1.0, std::min(maximum,
                      config.adaptive_same_tile_min_inflation));
    if (!config.adaptive_same_tile_inflation_enabled)
        return maximum;
    if (!std::isfinite(same_tile_delta_sec) ||
        !std::isfinite(same_tile_baseline_m) ||
        same_tile_delta_sec < 0.0 || same_tile_baseline_m < 0.0 ||
        independent_tile_count == 0)
        return maximum;

    const double interval = std::max(1e-3,
                                     config.same_tile_min_interval_sec);
    const double baseline_scale = std::max(1.0, baseline_reference_m);
    // These terms are combined conjunctively.  A long VIO baseline alone is
    // not independent map evidence and therefore cannot reduce the penalty.
    const double temporal_independence =
        1.0 - std::exp(-same_tile_delta_sec / (2.0 * interval));
    const double spatial_independence =
        1.0 - std::exp(-same_tile_baseline_m / baseline_scale);
    const double support_independence =
        1.0 - std::exp(-0.5 * static_cast<double>(independent_tile_count));
    const double joint_independence = std::max(
        0.0, std::min(1.0, temporal_independence *
                                 spatial_independence *
                                 support_independence));
    return maximum - (maximum - minimum) * joint_independence;
}

namespace
{

class ParameterReader
{
public:
    explicit ParameterReader(rclcpp::Node& node) : node_(node) {}

    template <typename T>
    void param(const std::string& name, T& value, const T& default_value)
    {
        if (node_.has_parameter(name))
            value = node_.get_parameter(name).get_value<T>();
        else
            value = node_.declare_parameter<T>(name, default_value);
    }

    template <typename T>
    bool getParam(const std::string& name, T& value)
    {
        if (!hasParam(name)) return false;
        if (node_.has_parameter(name))
            value = node_.get_parameter(name).get_value<T>();
        else
            value = node_.declare_parameter<T>(name, T{});
        return true;
    }

    bool hasParam(const std::string& name) const
    {
        const auto& overrides =
            node_.get_node_parameters_interface()->get_parameter_overrides();
        return overrides.find(name) != overrides.end() ||
            node_.has_parameter(name);
    }

private:
    rclcpp::Node& node_;
};

void requireParameter(bool condition, const std::string& name,
                      const std::string& requirement)
{
    if (!condition)
        throw std::runtime_error("~" + name + " " + requirement);
}

void requireFinite(double value, const std::string& name)
{
    requireParameter(std::isfinite(value), name, "must be finite");
}

void requireNonEmpty(const std::string& value, const std::string& name)
{
    requireParameter(!value.empty(), name, "must not be empty");
}

// Compatibility checks are not algorithm switches. Old configurations that
// requested a removed recovery model must fail explicitly, not silently run
// a different model under their historical result labels.
void checkRetiredRecoveryParameters(ParameterReader& private_nh)
{
    bool value = false;
    if (private_nh.hasParam("sim2_recovery_enabled"))
    {
        requireParameter(private_nh.getParam("sim2_recovery_enabled", value),
                         "sim2_recovery_enabled", "must be a boolean");
        requireParameter(value, "sim2_recovery_enabled",
                         "false selected a removed recovery mode; remove this key and use the unified per-node-scale graph");
        FUSION_WARN_ONCE("[LooseVprFusion] ~sim2_recovery_enabled is obsolete; unified per-node-scale recovery is always enabled. Remove this key.");
    }
    if (private_nh.hasParam("recovery_recent_scale_proposal_enabled"))
    {
        requireParameter(private_nh.getParam(
                             "recovery_recent_scale_proposal_enabled", value),
                         "recovery_recent_scale_proposal_enabled",
                         "must be a boolean");
        requireParameter(!value, "recovery_recent_scale_proposal_enabled",
                         "true selected a removed common-scale proposal; use the unified per-node-scale recovery graph");
        FUSION_WARN_ONCE("[LooseVprFusion] ~recovery_recent_scale_proposal_enabled is obsolete and ignored. Remove this key.");
    }
    if (private_nh.hasParam("scale_aware_recovery_on_global_probe"))
    {
        requireParameter(private_nh.getParam(
                             "scale_aware_recovery_on_global_probe", value),
                         "scale_aware_recovery_on_global_probe",
                         "must be a boolean");
        FUSION_WARN_ONCE("[LooseVprFusion] ~scale_aware_recovery_on_global_probe is obsolete; every recovery uses the same per-node-scale graph. Remove this key.");
    }
    if (private_nh.hasParam("recovery_min_unique_tiles"))
        FUSION_WARN_ONCE("[LooseVprFusion] ~recovery_min_unique_tiles is obsolete and has no effect on unified recovery. Remove this key; bootstrap_min_unique_tiles still controls initialization.");
}

void loadParameters(ParameterReader& private_nh, FusionConfig* config)
{
    if (!private_nh.getParam("map_origin_longitude_deg",
                             config->geodesy.origin_longitude_deg))
        throw std::runtime_error("~map_origin_longitude_deg is required");
    if (!private_nh.getParam("map_origin_latitude_deg",
                             config->geodesy.origin_latitude_deg))
        throw std::runtime_error("~map_origin_latitude_deg is required");

    private_nh.param<std::string>("map_frame", config->frames.map_frame,
                                  config->frames.map_frame);
    private_nh.param<std::string>("vins_frame", config->frames.vins_frame,
                                  config->frames.vins_frame);
    private_nh.param("publish_alignment_tf", config->frames.publish_alignment_tf,
                     config->frames.publish_alignment_tf);

    private_nh.param("map_origin_altitude_m", config->geodesy.origin_altitude_m,
                     config->geodesy.origin_altitude_m);
    private_nh.param("map_vertical_offset_m", config->geodesy.vertical_offset_m,
                     config->geodesy.vertical_offset_m);
    private_nh.param<std::string>("gt_file_path", config->geodesy.ground_truth_file,
                                  config->geodesy.ground_truth_file);

    private_nh.param("minimum_measurement_sigma_m", config->measurement.minimum_sigma_m,
                     config->measurement.minimum_sigma_m);
    private_nh.param("pose_graph_factor_sigma_m",
                     config->measurement.pose_graph_factor_sigma_m,
                     config->measurement.pose_graph_factor_sigma_m);
    private_nh.param("physical_residual_gate_m",
                     config->measurement.physical_residual_gate_m,
                     config->measurement.physical_residual_gate_m);
    private_nh.param("innovation_chi2_gate", config->measurement.innovation_chi2_gate,
                     config->measurement.innovation_chi2_gate);
    private_nh.param("innovation_minimum_sigma_m",
                     config->measurement.innovation_minimum_sigma_m,
                     config->measurement.innovation_minimum_sigma_m);
    private_nh.param("innovation_drift_sigma_per_sqrt_m",
                     config->measurement.innovation_drift_sigma_per_sqrt_m,
                     config->measurement.innovation_drift_sigma_per_sqrt_m);
    private_nh.param("innovation_random_walk_m_per_sqrt_s",
                     config->measurement.innovation_random_walk_m_per_sqrt_s,
                     config->measurement.innovation_random_walk_m_per_sqrt_s);
    private_nh.param("metric_predictor_anchor_max_innovation_m",
                     config->measurement.metric_predictor_anchor_max_innovation_m,
                     config->measurement.metric_predictor_anchor_max_innovation_m);
    private_nh.param("odom_history_sec", config->measurement.odometry_history_sec,
                     config->measurement.odometry_history_sec);
    private_nh.param("same_tile_min_interval_sec",
                     config->measurement.same_tile_min_interval_sec,
                     config->measurement.same_tile_min_interval_sec);
    private_nh.param("same_tile_covariance_inflation",
                     config->measurement.same_tile_covariance_inflation,
                     config->measurement.same_tile_covariance_inflation);
    private_nh.param("same_tile_factor_covariance_inflation",
                     config->measurement.same_tile_factor_covariance_inflation,
                     config->measurement.same_tile_factor_covariance_inflation);
    private_nh.param("adaptive_same_tile_min_inflation",
                     config->measurement.adaptive_same_tile_min_inflation,
                     config->measurement.adaptive_same_tile_min_inflation);
    private_nh.param("adaptive_same_tile_inflation_enabled",
                     config->measurement.adaptive_same_tile_inflation_enabled,
                     config->measurement.adaptive_same_tile_inflation_enabled);
    private_nh.param("quality_evidence_enabled",
                     config->measurement.quality_evidence_enabled,
                     config->measurement.quality_evidence_enabled);
    private_nh.param("weak_principal_support_factor_covariance_inflation",
                     config->measurement.weak_principal_support_factor_covariance_inflation,
                     config->measurement.weak_principal_support_factor_covariance_inflation);
    private_nh.param("allow_global_tracking_factor",
                     config->measurement.allow_global_tracking_factor,
                     config->measurement.allow_global_tracking_factor);
    private_nh.param("global_tracking_factor_min_inlier_count",
                     config->measurement.global_tracking_factor_min_inlier_count,
                     config->measurement.global_tracking_factor_min_inlier_count);
    private_nh.param("global_tracking_factor_min_raw_match_count",
                     config->measurement.global_tracking_factor_min_raw_match_count,
                     config->measurement.global_tracking_factor_min_raw_match_count);
    private_nh.param("global_tracking_factor_min_inlier_coverage",
                     config->measurement.global_tracking_factor_min_inlier_coverage,
                     config->measurement.global_tracking_factor_min_inlier_coverage);
    private_nh.param("measurement_queue_size", config->measurement.queue_size,
                     config->measurement.queue_size);

    private_nh.param("recovery_max_seconds_without_absolute",
                     config->recovery.max_seconds_without_absolute,
                     config->recovery.max_seconds_without_absolute);
    private_nh.param("recovery_max_distance_without_absolute_m",
                     config->recovery.max_distance_without_absolute_m,
                     config->recovery.max_distance_without_absolute_m);
    checkRetiredRecoveryParameters(private_nh);
    private_nh.param("recovery_min_sample_separation_m",
                     config->recovery.min_sample_separation_m,
                     config->recovery.min_sample_separation_m);
    private_nh.param("recovery_min_pair_baseline_m",
                     config->recovery.min_pair_baseline_m,
                     config->recovery.min_pair_baseline_m);
    private_nh.param("recovery_min_baseline_m",
                     config->recovery.min_baseline_m,
                     config->recovery.min_baseline_m);
    private_nh.param("recovery_min_samples",
                     config->recovery.min_samples,
                     config->recovery.min_samples);
    private_nh.param("local_recovery_min_samples",
                     config->recovery.local_min_samples,
                     config->recovery.min_samples);

    private_nh.param("vio_relative_translation_sigma_m",
                     config->pose_graph.vio_relative_translation_sigma_m,
                     config->pose_graph.vio_relative_translation_sigma_m);
    private_nh.param("vio_translation_scale_min",
                     config->pose_graph.vio_translation_scale_min,
                     config->pose_graph.vio_translation_scale_min);
    private_nh.param("vio_translation_scale_max",
                     config->pose_graph.vio_translation_scale_max,
                     config->pose_graph.vio_translation_scale_max);
    private_nh.param("vio_relative_translation_sigma_per_meter",
                     config->pose_graph.vio_relative_translation_sigma_per_meter,
                     config->pose_graph.vio_relative_translation_sigma_per_meter);
    private_nh.param("vio_relative_yaw_sigma_deg",
                     config->pose_graph.vio_relative_yaw_sigma_deg,
                     config->pose_graph.vio_relative_yaw_sigma_deg);
    private_nh.param("vio_relative_yaw_sigma_per_meter_deg",
                     config->pose_graph.vio_relative_yaw_sigma_per_meter_deg,
                     config->pose_graph.vio_relative_yaw_sigma_per_meter_deg);
    private_nh.param("vio_log_scale_random_walk_per_sqrt_s",
                     config->pose_graph.vio_log_scale_random_walk_per_sqrt_s,
                     config->pose_graph.vio_log_scale_random_walk_per_sqrt_s);
    private_nh.param("vio_initial_log_scale_sigma",
                     config->pose_graph.vio_initial_log_scale_sigma,
                     config->pose_graph.vio_initial_log_scale_sigma);
    private_nh.param("local_scale_propagation_enabled",
                     config->pose_graph.local_scale_propagation_enabled,
                     config->pose_graph.local_scale_propagation_enabled);
    private_nh.param("se2_only_graph_enabled",
                     config->pose_graph.se2_only_graph_enabled,
                     config->pose_graph.se2_only_graph_enabled);
    private_nh.param("window_scale_optimization_enabled",
                     config->pose_graph.window_scale_optimization_enabled,
                     config->pose_graph.window_scale_optimization_enabled);
    private_nh.param("routine_window_scale_optimization_enabled",
                     config->pose_graph.routine_window_scale_optimization_enabled,
                     config->pose_graph.routine_window_scale_optimization_enabled);
    private_nh.param("window_log_scale_random_walk_per_sqrt_s",
                     config->pose_graph.window_log_scale_random_walk_per_sqrt_s,
                     config->pose_graph.window_log_scale_random_walk_per_sqrt_s);
    private_nh.param("tracking_commit_max_translation_m",
                     config->pose_graph.tracking_commit_max_translation_m,
                     config->pose_graph.tracking_commit_max_translation_m);
    private_nh.param("se2_only_max_propagation_log_scale_step",
                     config->pose_graph.se2_only_max_propagation_log_scale_step,
                     config->pose_graph.se2_only_max_propagation_log_scale_step);
    private_nh.param("local_pair_scale_prediction_enabled",
                     config->pose_graph.local_pair_scale_prediction_enabled,
                     config->pose_graph.local_pair_scale_prediction_enabled);
    private_nh.param("local_pair_scale_min_samples",
                     config->pose_graph.local_pair_scale_min_samples,
                     config->pose_graph.local_pair_scale_min_samples);
    private_nh.param("local_pair_scale_history_size",
                     config->pose_graph.local_pair_scale_history_size,
                     config->pose_graph.local_pair_scale_history_size);
    private_nh.param("local_pair_scale_min_vio_delta_m",
                     config->pose_graph.local_pair_scale_min_vio_delta_m,
                     config->pose_graph.local_pair_scale_min_vio_delta_m);
    private_nh.param("local_pair_scale_min_map_delta_m",
                     config->pose_graph.local_pair_scale_min_map_delta_m,
                     config->pose_graph.local_pair_scale_min_map_delta_m);
    private_nh.param("local_pair_scale_min_baseline_sigma",
                     config->pose_graph.local_pair_scale_min_baseline_sigma,
                     config->pose_graph.local_pair_scale_min_baseline_sigma);
    private_nh.param("local_pair_scale_max_log_mad",
                     config->pose_graph.local_pair_scale_max_log_mad,
                     config->pose_graph.local_pair_scale_max_log_mad);
    private_nh.param("local_pair_scale_max_step_log",
                     config->pose_graph.local_pair_scale_max_step_log,
                     config->pose_graph.local_pair_scale_max_step_log);
    private_nh.param("local_scale_shadow_max_path_length_m",
                     config->pose_graph.local_scale_shadow_max_path_length_m,
                     config->pose_graph.local_scale_shadow_max_path_length_m);
    private_nh.param("local_scale_shadow_min_baseline_m",
                     config->pose_graph.local_scale_shadow_min_baseline_m,
                     config->pose_graph.local_scale_shadow_min_baseline_m);
    private_nh.param("local_scale_jump_detection_enabled",
                     config->pose_graph.local_scale_jump_detection_enabled,
                     config->pose_graph.local_scale_jump_detection_enabled);
    private_nh.param("local_scale_jump_min_witnesses",
                     config->pose_graph.local_scale_jump_min_witnesses,
                     config->pose_graph.local_scale_jump_min_witnesses);
    private_nh.param("local_scale_jump_min_baseline_m",
                     config->pose_graph.local_scale_jump_min_baseline_m,
                     config->pose_graph.local_scale_jump_min_baseline_m);
    private_nh.param("local_scale_jump_min_log_change",
                     config->pose_graph.local_scale_jump_min_log_change,
                     config->pose_graph.local_scale_jump_min_log_change);
    private_nh.param("local_scale_jump_max_raw_posterior_log_gap",
                     config->pose_graph.local_scale_jump_max_raw_posterior_log_gap,
                     config->pose_graph.local_scale_jump_max_raw_posterior_log_gap);
    private_nh.param("local_scale_jump_max_log_mad",
                     config->pose_graph.local_scale_jump_max_log_mad,
                     config->pose_graph.local_scale_jump_max_log_mad);
    private_nh.param("local_scale_jump_repeat_log_tolerance",
                     config->pose_graph.local_scale_jump_repeat_log_tolerance,
                     config->pose_graph.local_scale_jump_repeat_log_tolerance);
    private_nh.param("tracking_scale_prior_override_min_log_pull",
                     config->pose_graph.tracking_scale_prior_override_min_log_pull,
                     config->pose_graph.tracking_scale_prior_override_min_log_pull);
    private_nh.param("adaptive_sim2_tracking_enabled",
                     config->pose_graph.adaptive_sim2_tracking_enabled,
                     config->pose_graph.adaptive_sim2_tracking_enabled);
    private_nh.param("adaptive_sim2_min_witnesses",
                     config->pose_graph.adaptive_sim2_min_witnesses,
                     config->pose_graph.adaptive_sim2_min_witnesses);
    private_nh.param("adaptive_sim2_min_baseline_m",
                     config->pose_graph.adaptive_sim2_min_baseline_m,
                     config->pose_graph.adaptive_sim2_min_baseline_m);
    private_nh.param("adaptive_sim2_min_log_scale_change",
                     config->pose_graph.adaptive_sim2_min_log_scale_change,
                     config->pose_graph.adaptive_sim2_min_log_scale_change);
    private_nh.param("adaptive_sim2_log_scale_random_walk_per_sqrt_s",
                     config->pose_graph.adaptive_sim2_log_scale_random_walk_per_sqrt_s,
                     config->pose_graph.adaptive_sim2_log_scale_random_walk_per_sqrt_s);
    private_nh.param("pose_graph_huber_delta", config->pose_graph.huber_delta,
                     config->pose_graph.huber_delta);
    private_nh.param("pose_graph_max_iterations", config->pose_graph.max_iterations,
                     config->pose_graph.max_iterations);
    private_nh.param("pose_graph_max_solver_time_sec",
                     config->pose_graph.max_solver_time_sec,
                     config->pose_graph.max_solver_time_sec);
    private_nh.param("pose_graph_max_nodes", config->pose_graph.max_nodes,
                     config->pose_graph.max_nodes);

    private_nh.param("bootstrap_scale_min", config->bootstrap.scale_min,
                     config->bootstrap.scale_min);
    private_nh.param("bootstrap_scale_max", config->bootstrap.scale_max,
                     config->bootstrap.scale_max);
    private_nh.param("bootstrap_min_samples", config->bootstrap.min_samples,
                     config->bootstrap.min_samples);
    private_nh.param("bootstrap_min_unique_tiles", config->bootstrap.min_unique_tiles,
                     config->bootstrap.min_unique_tiles);
    private_nh.param("bootstrap_max_samples", config->bootstrap.max_samples,
                     config->bootstrap.max_samples);
    private_nh.param("bootstrap_min_sample_separation_m",
                     config->bootstrap.min_sample_separation_m,
                     config->bootstrap.min_sample_separation_m);
    private_nh.param("bootstrap_min_pair_baseline_m",
                     config->bootstrap.min_pair_baseline_m,
                     config->bootstrap.min_pair_baseline_m);
    private_nh.param("bootstrap_min_baseline_m", config->bootstrap.min_baseline_m,
                     config->bootstrap.min_baseline_m);
    private_nh.param("bootstrap_ransac_threshold_m",
                     config->bootstrap.ransac_threshold_m,
                     config->bootstrap.ransac_threshold_m);
    private_nh.param("bootstrap_max_rmse_m", config->bootstrap.max_rmse_m,
                     config->bootstrap.max_rmse_m);
    private_nh.param("bootstrap_translation_sigma_floor_m",
                     config->bootstrap.translation_sigma_floor_m,
                     config->bootstrap.translation_sigma_floor_m);
    private_nh.param("bootstrap_yaw_sigma_floor_deg",
                     config->bootstrap.yaw_sigma_floor_deg,
                     config->bootstrap.yaw_sigma_floor_deg);

    private_nh.param<std::string>("vio_odom_topic", config->topics.vio_odometry,
                                  config->topics.vio_odometry);
    private_nh.param<std::string>("query_topic", config->topics.query,
                                  config->topics.query);
    private_nh.param<std::string>("measurement_topic", config->topics.measurement,
                                  config->topics.measurement);
    private_nh.param<std::string>("fused_odometry_topic", config->topics.fused_odometry,
                                  config->topics.fused_odometry);
    private_nh.param<std::string>("fused_path_topic", config->topics.fused_path,
                                  config->topics.fused_path);
    private_nh.param<std::string>("internal_odometry_topic",
                                  config->topics.internal_odometry,
                                  config->topics.internal_odometry);
    private_nh.param<std::string>("internal_path_topic", config->topics.internal_path,
                                  config->topics.internal_path);
    private_nh.param<std::string>("alignment_topic", config->topics.alignment,
                                  config->topics.alignment);
    private_nh.param<std::string>("status_topic", config->topics.status,
                                  config->topics.status);
    private_nh.param<std::string>("gt_path_topic", config->topics.ground_truth_path,
                                  config->topics.ground_truth_path);
    private_nh.param<std::string>("map_origin_topic", config->topics.map_origin,
                                  config->topics.map_origin);

    private_nh.param("vertical_output_sigma_m", config->output.vertical_sigma_m,
                     config->output.vertical_sigma_m);
    private_nh.param("output_smoothing_time_constant_sec",
                     config->output.smoothing_time_constant_sec,
                     config->output.smoothing_time_constant_sec);
    private_nh.param("fused_path_max_poses", config->output.path_max_poses,
                     config->output.path_max_poses);
    private_nh.param<std::string>("fused_result_file", config->output.fused_result_file,
                                  config->output.fused_result_file);
    private_nh.param<std::string>("internal_result_file",
                                  config->output.internal_result_file,
                                  config->output.internal_result_file);
    private_nh.param<std::string>("diagnostics_file", config->output.diagnostics_file,
                                  config->output.diagnostics_file);
}

void validateParameters(const FusionConfig& config)
{
    requireFinite(config.geodesy.origin_longitude_deg,
                  "map_origin_longitude_deg");
    requireParameter(config.geodesy.origin_longitude_deg >= -180.0 &&
                         config.geodesy.origin_longitude_deg <= 180.0,
                     "map_origin_longitude_deg", "must be within [-180, 180]");
    requireFinite(config.geodesy.origin_latitude_deg, "map_origin_latitude_deg");
    requireParameter(std::abs(config.geodesy.origin_latitude_deg) < 89.999,
                     "map_origin_latitude_deg", "must be within (-89.999, 89.999)");
    requireFinite(config.geodesy.origin_altitude_m, "map_origin_altitude_m");
    requireFinite(config.geodesy.vertical_offset_m, "map_vertical_offset_m");

    requireNonEmpty(config.frames.map_frame, "map_frame");
    requireNonEmpty(config.frames.vins_frame, "vins_frame");
    requireParameter(!config.frames.publish_alignment_tf ||
                         config.frames.map_frame != config.frames.vins_frame,
                     "publish_alignment_tf",
                     "requires different ~map_frame and ~vins_frame values");

    requireNonEmpty(config.topics.vio_odometry, "vio_odom_topic");
    requireNonEmpty(config.topics.query, "query_topic");
    requireNonEmpty(config.topics.measurement, "measurement_topic");
    requireNonEmpty(config.topics.fused_odometry, "fused_odometry_topic");
    requireNonEmpty(config.topics.fused_path, "fused_path_topic");
    requireNonEmpty(config.topics.internal_odometry, "internal_odometry_topic");
    requireNonEmpty(config.topics.internal_path, "internal_path_topic");
    requireNonEmpty(config.topics.alignment, "alignment_topic");
    requireNonEmpty(config.topics.status, "status_topic");
    requireNonEmpty(config.topics.ground_truth_path, "gt_path_topic");
    requireNonEmpty(config.topics.map_origin, "map_origin_topic");
    requireParameter(config.topics.fused_odometry != config.topics.internal_odometry,
                     "internal_odometry_topic",
                     "must differ from ~fused_odometry_topic");
    requireParameter(config.topics.fused_path != config.topics.internal_path,
                     "internal_path_topic", "must differ from ~fused_path_topic");

    requireFinite(config.measurement.minimum_sigma_m,
                  "minimum_measurement_sigma_m");
    requireParameter(config.measurement.minimum_sigma_m > 0.0,
                     "minimum_measurement_sigma_m", "must be greater than zero");
    requireFinite(config.measurement.pose_graph_factor_sigma_m,
                  "pose_graph_factor_sigma_m");
    requireParameter(config.measurement.pose_graph_factor_sigma_m >= 0.0,
                     "pose_graph_factor_sigma_m", "must not be negative");
    requireFinite(config.measurement.physical_residual_gate_m,
                  "physical_residual_gate_m");
    requireParameter(config.measurement.physical_residual_gate_m > 0.0,
                     "physical_residual_gate_m", "must be greater than zero");
    requireFinite(config.measurement.innovation_chi2_gate, "innovation_chi2_gate");
    requireParameter(config.measurement.innovation_chi2_gate > 0.0,
                     "innovation_chi2_gate", "must be greater than zero");
    requireFinite(config.measurement.innovation_minimum_sigma_m,
                  "innovation_minimum_sigma_m");
    requireParameter(config.measurement.innovation_minimum_sigma_m > 0.0,
                     "innovation_minimum_sigma_m", "must be greater than zero");
    requireFinite(config.measurement.innovation_drift_sigma_per_sqrt_m,
                  "innovation_drift_sigma_per_sqrt_m");
    requireParameter(config.measurement.innovation_drift_sigma_per_sqrt_m >= 0.0,
                     "innovation_drift_sigma_per_sqrt_m", "must not be negative");
    requireFinite(config.measurement.innovation_random_walk_m_per_sqrt_s,
                  "innovation_random_walk_m_per_sqrt_s");
    requireParameter(config.measurement.innovation_random_walk_m_per_sqrt_s >= 0.0,
                     "innovation_random_walk_m_per_sqrt_s", "must not be negative");
    requireFinite(config.measurement.metric_predictor_anchor_max_innovation_m,
                  "metric_predictor_anchor_max_innovation_m");
    requireParameter(config.measurement.metric_predictor_anchor_max_innovation_m > 0.0,
                     "metric_predictor_anchor_max_innovation_m",
                     "must be greater than zero");
    requireFinite(config.measurement.odometry_history_sec, "odom_history_sec");
    requireParameter(config.measurement.odometry_history_sec > 0.0,
                     "odom_history_sec", "must be greater than zero");
    requireFinite(config.measurement.same_tile_min_interval_sec,
                  "same_tile_min_interval_sec");
    requireParameter(config.measurement.same_tile_min_interval_sec >= 0.0,
                     "same_tile_min_interval_sec", "must not be negative");
    requireFinite(config.measurement.same_tile_covariance_inflation,
                  "same_tile_covariance_inflation");
    requireParameter(config.measurement.same_tile_covariance_inflation >= 1.0,
                     "same_tile_covariance_inflation", "must be at least 1.0");
    requireFinite(config.measurement.same_tile_factor_covariance_inflation,
                  "same_tile_factor_covariance_inflation");
    requireParameter(config.measurement.same_tile_factor_covariance_inflation >= 0.0,
                     "same_tile_factor_covariance_inflation",
                     "must be zero (fallback) or at least 1.0");
    requireParameter(
        config.measurement.same_tile_factor_covariance_inflation == 0.0 ||
            config.measurement.same_tile_factor_covariance_inflation >= 1.0,
        "same_tile_factor_covariance_inflation",
        "must be zero (fallback) or at least 1.0");
    requireFinite(config.measurement.adaptive_same_tile_min_inflation,
                  "adaptive_same_tile_min_inflation");
    requireParameter(config.measurement.adaptive_same_tile_min_inflation >= 1.0,
                     "adaptive_same_tile_min_inflation",
                     "must be at least 1.0");
    requireParameter(
        config.measurement.adaptive_same_tile_min_inflation <=
            config.measurement.same_tile_covariance_inflation,
        "adaptive_same_tile_min_inflation",
        "must not exceed same_tile_covariance_inflation");
    requireParameter(config.measurement.queue_size >= 1,
                     "measurement_queue_size", "must be at least 1");
    requireFinite(config.measurement.weak_principal_support_factor_covariance_inflation,
                  "weak_principal_support_factor_covariance_inflation");
    requireParameter(
        config.measurement.weak_principal_support_factor_covariance_inflation >= 1.0,
        "weak_principal_support_factor_covariance_inflation",
        "must be at least 1.0");

    requireFinite(config.recovery.max_seconds_without_absolute,
                  "recovery_max_seconds_without_absolute");
    requireParameter(config.recovery.max_seconds_without_absolute > 0.0,
                     "recovery_max_seconds_without_absolute",
                     "must be greater than zero");
    requireFinite(config.recovery.max_distance_without_absolute_m,
                  "recovery_max_distance_without_absolute_m");
    requireParameter(config.recovery.max_distance_without_absolute_m > 0.0,
                     "recovery_max_distance_without_absolute_m",
                     "must be greater than zero");
    requireFinite(config.recovery.min_sample_separation_m,
                  "recovery_min_sample_separation_m");
    requireParameter(config.recovery.min_sample_separation_m >= 0.0,
                     "recovery_min_sample_separation_m",
                     "must not be negative");
    requireFinite(config.recovery.min_pair_baseline_m,
                  "recovery_min_pair_baseline_m");
    requireParameter(config.recovery.min_pair_baseline_m > 0.0,
                     "recovery_min_pair_baseline_m",
                     "must be greater than zero");
    requireFinite(config.recovery.min_baseline_m,
                  "recovery_min_baseline_m");
    requireParameter(config.recovery.min_baseline_m > 0.0,
                     "recovery_min_baseline_m",
                     "must be greater than zero");
    requireParameter(config.recovery.min_samples >= 3,
                     "recovery_min_samples", "must be at least 3");
    requireParameter(config.recovery.local_min_samples >= 3,
                     "local_recovery_min_samples", "must be at least 3");

    requireFinite(config.pose_graph.vio_relative_translation_sigma_m,
                  "vio_relative_translation_sigma_m");
    requireParameter(config.pose_graph.vio_relative_translation_sigma_m > 0.0,
                     "vio_relative_translation_sigma_m", "must be greater than zero");
    requireFinite(config.pose_graph.vio_relative_translation_sigma_per_meter,
                  "vio_relative_translation_sigma_per_meter");
    requireParameter(config.pose_graph.vio_relative_translation_sigma_per_meter >= 0.0,
                     "vio_relative_translation_sigma_per_meter", "must not be negative");
    requireFinite(config.pose_graph.vio_relative_yaw_sigma_deg,
                  "vio_relative_yaw_sigma_deg");
    requireParameter(config.pose_graph.vio_relative_yaw_sigma_deg > 0.0,
                     "vio_relative_yaw_sigma_deg", "must be greater than zero");
    requireFinite(config.pose_graph.vio_relative_yaw_sigma_per_meter_deg,
                  "vio_relative_yaw_sigma_per_meter_deg");
    requireParameter(config.pose_graph.vio_relative_yaw_sigma_per_meter_deg >= 0.0,
                     "vio_relative_yaw_sigma_per_meter_deg", "must not be negative");
    requireFinite(config.pose_graph.vio_log_scale_random_walk_per_sqrt_s,
                  "vio_log_scale_random_walk_per_sqrt_s");
    requireParameter(config.pose_graph.vio_log_scale_random_walk_per_sqrt_s > 0.0,
                     "vio_log_scale_random_walk_per_sqrt_s", "must be greater than zero");
    requireParameter(config.pose_graph.adaptive_sim2_min_witnesses >= 3,
                     "adaptive_sim2_min_witnesses",
                     "must be at least 3");
    requireFinite(config.pose_graph.adaptive_sim2_min_baseline_m,
                  "adaptive_sim2_min_baseline_m");
    requireParameter(config.pose_graph.adaptive_sim2_min_baseline_m > 0.0,
                     "adaptive_sim2_min_baseline_m",
                     "must be greater than zero");
    requireFinite(config.pose_graph.adaptive_sim2_min_log_scale_change,
                  "adaptive_sim2_min_log_scale_change");
    requireParameter(config.pose_graph.adaptive_sim2_min_log_scale_change > 0.0,
                     "adaptive_sim2_min_log_scale_change",
                     "must be greater than zero");
    requireFinite(config.pose_graph.adaptive_sim2_log_scale_random_walk_per_sqrt_s,
                  "adaptive_sim2_log_scale_random_walk_per_sqrt_s");
    requireParameter(
        config.pose_graph.adaptive_sim2_log_scale_random_walk_per_sqrt_s > 0.0,
        "adaptive_sim2_log_scale_random_walk_per_sqrt_s",
        "must be greater than zero");
    requireFinite(config.pose_graph.vio_initial_log_scale_sigma,
                  "vio_initial_log_scale_sigma");
    requireParameter(config.pose_graph.vio_initial_log_scale_sigma > 0.0,
                     "vio_initial_log_scale_sigma", "must be greater than zero");
    requireFinite(config.pose_graph.window_log_scale_random_walk_per_sqrt_s,
                  "window_log_scale_random_walk_per_sqrt_s");
    requireParameter(config.pose_graph.window_log_scale_random_walk_per_sqrt_s > 0.0,
                     "window_log_scale_random_walk_per_sqrt_s", "must be greater than zero");
    requireFinite(config.pose_graph.tracking_commit_max_translation_m,
                  "tracking_commit_max_translation_m");
    requireParameter(config.pose_graph.tracking_commit_max_translation_m >= 0.0,
                     "tracking_commit_max_translation_m", "must be nonnegative");
    requireParameter(config.pose_graph.window_scale_optimization_enabled,
                     "window_scale_optimization_enabled",
                     "must be true: legacy recovery models were removed; use routine_window_scale_optimization_enabled=false only for the routine-tracking scale ablation");
    requireParameter(!config.pose_graph.window_scale_optimization_enabled ||
                         !config.pose_graph.adaptive_sim2_tracking_enabled,
                     "window_scale_optimization_enabled",
                     "cannot be combined with adaptive_sim2_tracking_enabled");
    requireFinite(config.pose_graph.se2_only_max_propagation_log_scale_step,
                  "se2_only_max_propagation_log_scale_step");
    requireParameter(
        config.pose_graph.se2_only_max_propagation_log_scale_step > 0.0,
        "se2_only_max_propagation_log_scale_step",
        "must be greater than zero");
    requireParameter(config.pose_graph.local_pair_scale_min_samples >= 3,
                     "local_pair_scale_min_samples", "must be at least 3");
    requireParameter(config.pose_graph.local_pair_scale_history_size >=
                         config.pose_graph.local_pair_scale_min_samples,
                     "local_pair_scale_history_size",
                     "must be at least local_pair_scale_min_samples");
    requireFinite(config.pose_graph.local_pair_scale_min_vio_delta_m,
                  "local_pair_scale_min_vio_delta_m");
    requireParameter(config.pose_graph.local_pair_scale_min_vio_delta_m > 0.0,
                     "local_pair_scale_min_vio_delta_m",
                     "must be greater than zero");
    requireFinite(config.pose_graph.local_pair_scale_min_map_delta_m,
                  "local_pair_scale_min_map_delta_m");
    requireParameter(config.pose_graph.local_pair_scale_min_map_delta_m > 0.0,
                     "local_pair_scale_min_map_delta_m",
                     "must be greater than zero");
    requireFinite(config.pose_graph.local_pair_scale_min_baseline_sigma,
                  "local_pair_scale_min_baseline_sigma");
    requireParameter(config.pose_graph.local_pair_scale_min_baseline_sigma > 0.0,
                     "local_pair_scale_min_baseline_sigma",
                     "must be greater than zero");
    requireFinite(config.pose_graph.local_pair_scale_max_log_mad,
                  "local_pair_scale_max_log_mad");
    requireParameter(config.pose_graph.local_pair_scale_max_log_mad > 0.0,
                     "local_pair_scale_max_log_mad",
                     "must be greater than zero");
    requireFinite(config.pose_graph.local_pair_scale_max_step_log,
                  "local_pair_scale_max_step_log");
    requireParameter(config.pose_graph.local_pair_scale_max_step_log > 0.0,
                     "local_pair_scale_max_step_log",
                     "must be greater than zero");
    requireFinite(config.pose_graph.local_scale_shadow_max_path_length_m,
                  "local_scale_shadow_max_path_length_m");
    requireParameter(config.pose_graph.local_scale_shadow_max_path_length_m >= 0.0,
                     "local_scale_shadow_max_path_length_m",
                     "must be non-negative (zero selects the default)");
    requireFinite(config.pose_graph.local_scale_shadow_min_baseline_m,
                  "local_scale_shadow_min_baseline_m");
    requireParameter(config.pose_graph.local_scale_shadow_min_baseline_m >= 0.0,
                     "local_scale_shadow_min_baseline_m",
                     "must be non-negative (zero selects the default)");
    requireParameter(config.pose_graph.local_scale_jump_min_witnesses >= 3,
                     "local_scale_jump_min_witnesses",
                     "must be at least 3");
    requireFinite(config.pose_graph.local_scale_jump_min_baseline_m,
                  "local_scale_jump_min_baseline_m");
    requireParameter(config.pose_graph.local_scale_jump_min_baseline_m > 0.0,
                     "local_scale_jump_min_baseline_m",
                     "must be greater than zero");
    requireFinite(config.pose_graph.local_scale_jump_min_log_change,
                  "local_scale_jump_min_log_change");
    requireParameter(config.pose_graph.local_scale_jump_min_log_change > 0.0,
                     "local_scale_jump_min_log_change",
                     "must be greater than zero");
    requireFinite(config.pose_graph.local_scale_jump_max_raw_posterior_log_gap,
                  "local_scale_jump_max_raw_posterior_log_gap");
    requireParameter(
        config.pose_graph.local_scale_jump_max_raw_posterior_log_gap > 0.0,
        "local_scale_jump_max_raw_posterior_log_gap",
        "must be greater than zero");
    requireFinite(config.pose_graph.local_scale_jump_max_log_mad,
                  "local_scale_jump_max_log_mad");
    requireParameter(config.pose_graph.local_scale_jump_max_log_mad > 0.0,
                     "local_scale_jump_max_log_mad",
                     "must be greater than zero");
    requireFinite(config.pose_graph.local_scale_jump_repeat_log_tolerance,
                  "local_scale_jump_repeat_log_tolerance");
    requireParameter(
        config.pose_graph.local_scale_jump_repeat_log_tolerance > 0.0,
        "local_scale_jump_repeat_log_tolerance",
        "must be greater than zero");
    requireFinite(config.pose_graph.tracking_scale_prior_override_min_log_pull,
                  "tracking_scale_prior_override_min_log_pull");
    requireParameter(
        config.pose_graph.tracking_scale_prior_override_min_log_pull > 0.0,
        "tracking_scale_prior_override_min_log_pull",
        "must be greater than zero");
    requireFinite(config.pose_graph.huber_delta, "pose_graph_huber_delta");
    requireParameter(config.pose_graph.huber_delta > 0.0,
                     "pose_graph_huber_delta", "must be greater than zero");
    requireParameter(config.pose_graph.max_iterations >= 1,
                     "pose_graph_max_iterations", "must be at least 1");
    requireFinite(config.pose_graph.max_solver_time_sec,
                  "pose_graph_max_solver_time_sec");
    requireParameter(config.pose_graph.max_solver_time_sec > 0.0,
                     "pose_graph_max_solver_time_sec", "must be greater than zero");
    requireParameter(config.pose_graph.max_nodes >= 10,
                     "pose_graph_max_nodes", "must be at least 10");
    requireFinite(config.pose_graph.vio_translation_scale_min,
                  "vio_translation_scale_min");
    requireFinite(config.pose_graph.vio_translation_scale_max,
                  "vio_translation_scale_max");
    requireParameter(config.pose_graph.vio_translation_scale_min > 0.0,
                     "vio_translation_scale_min", "must be greater than zero");
    requireParameter(config.pose_graph.vio_translation_scale_max >
                         config.pose_graph.vio_translation_scale_min,
                     "vio_translation_scale_max",
                     "must be greater than vio_translation_scale_min");

    requireParameter(config.bootstrap.min_samples >= 3,
                     "bootstrap_min_samples", "must be at least 3");
    requireFinite(config.bootstrap.scale_min, "bootstrap_scale_min");
    requireFinite(config.bootstrap.scale_max, "bootstrap_scale_max");
    requireParameter(config.bootstrap.scale_min > 0.0,
                     "bootstrap_scale_min", "must be greater than zero");
    requireParameter(config.bootstrap.scale_max > config.bootstrap.scale_min,
                     "bootstrap_scale_max",
                     "must be greater than bootstrap_scale_min");
    requireParameter(config.bootstrap.min_unique_tiles >= 1,
                     "bootstrap_min_unique_tiles", "must be at least 1");
    requireParameter(config.bootstrap.min_unique_tiles <= config.bootstrap.min_samples,
                     "bootstrap_min_unique_tiles",
                     "must not exceed ~bootstrap_min_samples");
    requireParameter(config.bootstrap.max_samples >= config.bootstrap.min_samples,
                     "bootstrap_max_samples",
                     "must be at least ~bootstrap_min_samples");
    requireFinite(config.bootstrap.min_sample_separation_m,
                  "bootstrap_min_sample_separation_m");
    requireParameter(config.bootstrap.min_sample_separation_m >= 0.0,
                     "bootstrap_min_sample_separation_m", "must not be negative");
    requireFinite(config.bootstrap.min_pair_baseline_m,
                  "bootstrap_min_pair_baseline_m");
    requireParameter(config.bootstrap.min_pair_baseline_m > 0.0,
                     "bootstrap_min_pair_baseline_m", "must be greater than zero");
    requireFinite(config.bootstrap.min_baseline_m, "bootstrap_min_baseline_m");
    requireParameter(config.bootstrap.min_baseline_m > 0.0,
                     "bootstrap_min_baseline_m", "must be greater than zero");
    requireFinite(config.bootstrap.ransac_threshold_m,
                  "bootstrap_ransac_threshold_m");
    requireParameter(config.bootstrap.ransac_threshold_m > 0.0,
                     "bootstrap_ransac_threshold_m", "must be greater than zero");
    requireFinite(config.bootstrap.max_rmse_m, "bootstrap_max_rmse_m");
    requireParameter(config.bootstrap.max_rmse_m > 0.0,
                     "bootstrap_max_rmse_m", "must be greater than zero");
    requireFinite(config.bootstrap.translation_sigma_floor_m,
                  "bootstrap_translation_sigma_floor_m");
    requireParameter(config.bootstrap.translation_sigma_floor_m > 0.0,
                     "bootstrap_translation_sigma_floor_m", "must be greater than zero");
    requireFinite(config.bootstrap.yaw_sigma_floor_deg,
                  "bootstrap_yaw_sigma_floor_deg");
    requireParameter(config.bootstrap.yaw_sigma_floor_deg > 0.0,
                     "bootstrap_yaw_sigma_floor_deg", "must be greater than zero");

    requireFinite(config.output.vertical_sigma_m, "vertical_output_sigma_m");
    requireParameter(config.output.vertical_sigma_m > 0.0,
                     "vertical_output_sigma_m", "must be greater than zero");
    requireFinite(config.output.smoothing_time_constant_sec,
                  "output_smoothing_time_constant_sec");
    requireParameter(config.output.smoothing_time_constant_sec > 0.0,
                     "output_smoothing_time_constant_sec", "must be greater than zero");
    requireParameter(config.output.path_max_poses >= 1,
                     "fused_path_max_poses", "must be at least 1");
}

}  // namespace

FusionConfig loadFusionConfig(rclcpp::Node& node)
{
    FusionConfig config;
    ParameterReader parameters(node);
    loadParameters(parameters, &config);
    validateParameters(config);
    return config;
}

}  // namespace loose_vpr_fusion
