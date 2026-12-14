#pragma once

#include <rclcpp/rclcpp.hpp>

#include <string>

namespace loose_vpr_fusion
{

struct FusionFrameConfig
{
    std::string map_frame = "loose_vpr_map";
    std::string vins_frame = "world";
    bool publish_alignment_tf = true;
};

struct FusionTopicConfig
{
    std::string vio_odometry = "/vins_estimator/odometry";
    std::string query = "/loose_vpr/query";
    std::string measurement = "/loose_vpr/measurement";
    std::string fused_odometry = "/loose_vpr/fusion/odometry";
    std::string fused_path = "/loose_vpr/fusion/path";
    std::string internal_odometry = "/loose_vpr/fusion/internal_odometry";
    std::string internal_path = "/loose_vpr/fusion/internal_path";
    std::string alignment = "/loose_vpr/fusion/alignment";
    std::string status = "/loose_vpr/fusion/status";
    std::string ground_truth_path = "/loose_vpr/fusion/gt_path";
    std::string map_origin = "/loose_vpr/fusion/map_origin";
};

struct FusionGeodesyConfig
{
    double origin_longitude_deg = 0.0;
    double origin_latitude_deg = 0.0;
    double origin_altitude_m = 0.0;
    double vertical_offset_m = 0.0;
    std::string ground_truth_file;
};

struct FusionMeasurementConfig
{
    // Added in quadrature to Matcher covariance; this is not a calibrated
    // replacement for its geometric uncertainty.
    double minimum_sigma_m = 5.0;
    // Optional covariance floor used only by accepted pose-graph factors.
    // Zero preserves the admission covariance floor above.
    double pose_graph_factor_sigma_m = 0.0;
    // Physical consistency threshold for admission, health monitoring and
    // recovery evidence. This is separate from geometric consensus gates.
    double physical_residual_gate_m = 12.0;
    double innovation_chi2_gate = 9.21;
    double innovation_minimum_sigma_m = 3.0;
    double innovation_drift_sigma_per_sqrt_m = 0.25;
    double innovation_random_walk_m_per_sqrt_s = 0.25;
    // Maximum innovation for refreshing the causal absolute-pose anchor.
    double metric_predictor_anchor_max_innovation_m = 6.0;
    double odometry_history_sec = 10.0;
    double same_tile_min_interval_sec = 0.5;
    double same_tile_covariance_inflation = 4.0;
    // Optional covariance inflation applied only to accepted pose-graph
    // factors from a previously constrained map tile.  Zero preserves the
    // historical behavior and reuses same_tile_covariance_inflation.  This
    // is deliberately separate from the admission/health covariance so an
    // A/B test can isolate graph-factor weighting without changing gating.
    double same_tile_factor_covariance_inflation = 2.0;
    // Lower safety bound used by the adaptive repeated-tile policy.  The
    // penalty remains at the maximum unless time, baseline and independent
    // map-tile support all indicate reduced correlation.
    double adaptive_same_tile_min_inflation = 3.5;
    bool adaptive_same_tile_inflation_enabled = true;
    // Record candidate-quality evidence for prediction measurements. When
    // enabled, apply only conservative factor covariance inflation; the
    // innovation/health covariance is never changed by this option.
    bool quality_evidence_enabled = false;
    // Optional soft penalty for geometrically valid observations with weak
    // principal-point support. Applied only to ordinary tracking graph factors;
    // 1 preserves existing behavior. Admission/health covariance is unchanged.
    double weak_principal_support_factor_covariance_inflation = 4.0;
    bool allow_global_tracking_factor = false;
    int global_tracking_factor_min_inlier_count = 32;
    int global_tracking_factor_min_raw_match_count = 50;
    double global_tracking_factor_min_inlier_coverage = 0.15;
    int queue_size = 32;
};

struct FusionRecoveryConfig
{
    double max_seconds_without_absolute = 30.0;
    double max_distance_without_absolute_m = 120.0;
    // Geometry gates used after bootstrap.  These are deliberately separate
    // from bootstrap_* so a weakly-scaled VIO can initialize early without
    // allowing short/poorly supported observations to drive recovery.
    double min_sample_separation_m = 2.5;
    double min_pair_baseline_m = 5.0;
    double min_baseline_m = 40.0;
    int min_samples = 8;
    int local_min_samples = 8;
};

struct FusionPoseGraphConfig
{
    // Match the supported bootstrap scale range so its seed is feasible in
    // the graph. Tighten these bounds for a dataset with known metric scale.
    double vio_translation_scale_min = 0.1;
    double vio_translation_scale_max = 8.0;
    double vio_relative_translation_sigma_m = 0.20;
    double vio_relative_translation_sigma_per_meter = 0.05;
    double vio_relative_yaw_sigma_deg = 0.25;
    double vio_relative_yaw_sigma_per_meter_deg = 0.03;
    double vio_log_scale_random_walk_per_sqrt_s = 0.01;
    double vio_initial_log_scale_sigma = 0.10;
    // Use a validated rolling local-scale posterior for future VIO edges.
    // The long-baseline scale belief remains a separate prior/recovery state;
    // enabling this option never commits the local posterior as global scale.
    bool local_scale_propagation_enabled = false;
    // Internal graph/research compatibility only. Production configuration
    // requires window_scale_optimization_enabled; no legacy recovery fallback.
    bool se2_only_graph_enabled = true;
    // Production configuration must keep this true. Jointly estimate a local
    // log-scale at each active node from the raw VIO
    // increments and absolute VPR factors. This mode owns the propagation
    // scale; pair-scale is diagnostic only and never adds a duplicate prior.
    bool window_scale_optimization_enabled = true;
    // Ablation control for routine tracking only. Initialization and recovery
    // keep their validated scale solve regardless of this setting.
    bool routine_window_scale_optimization_enabled = true;
    double window_log_scale_random_walk_per_sqrt_s = 0.12;
    // Routine optimization translation commit budget, independent of factor
    // noise and measurement gating. Zero preserves max(3 m, minimum sigma).
    double tracking_commit_max_translation_m = 0.0;
    // Maximum causal jump accepted by the external propagation predictor.
    // This is a generic continuity guard; it does not constrain graph poses.
    double se2_only_max_propagation_log_scale_step = 0.20;
    bool local_pair_scale_prediction_enabled = false;
    int local_pair_scale_min_samples = 3;
    int local_pair_scale_history_size = 5;
    double local_pair_scale_min_vio_delta_m = 0.5;
    double local_pair_scale_min_map_delta_m = 2.0;
    // Reject map-displacement pairs whose projected baseline is too uncertain.
    double local_pair_scale_min_baseline_sigma = 1.5;
    double local_pair_scale_max_log_mad = 0.20;
    double local_pair_scale_max_step_log = 0.20;
    // Maximum VIO path length used by the causal local-scale shadow. Zero
    // preserves the health-budget-derived horizon.
    double local_scale_shadow_max_path_length_m = 0.0;
    // Minimum endpoint baseline required before the causal local-scale shadow
    // is trusted. Zero preserves the historical runtime-scale baseline.
    double local_scale_shadow_min_baseline_m = 0.0;
    // Detect rapid local scale changes from short, mutually consistent
    // VPR/odometry witnesses. This only updates future propagation edges.
    bool local_scale_jump_detection_enabled = false;
    int local_scale_jump_min_witnesses = 3;
    double local_scale_jump_min_baseline_m = 20.0;
    double local_scale_jump_min_log_change = 0.06;
    // Reject a local jump when the unconstrained raw solve and the
    // current-scale posterior disagree by more than this log-scale gap.
    double local_scale_jump_max_raw_posterior_log_gap = 0.08;
    double local_scale_jump_max_log_mad = 0.10;
    // Do not re-trigger the jump guard for the same persistent scale mode.
    double local_scale_jump_repeat_log_tolerance = 0.10;
    // If raw scale agrees with independent local evidence, do not let the
    // stale long-term prior suppress a material change point.
    double tracking_scale_prior_override_min_log_pull = 0.06;
    // Legacy adaptive Sim(2) switch. When enabled, persistent and
    // spatially separated local-scale evidence may activate a bounded scale
    // transition for the suffix of the fixed-lag graph.  It is deliberately
    // incompatible with the default per-node window-scale graph.
    bool adaptive_sim2_tracking_enabled = false;
    int adaptive_sim2_min_witnesses = 3;
    double adaptive_sim2_min_baseline_m = 40.0;
    // Minimum absolute log-scale change against the active scale before the
    // persistent local trend can activate a transition. This is separate
    // from the stricter recovery change-point significance test.
    double adaptive_sim2_min_log_scale_change = 0.08;
    double adaptive_sim2_log_scale_random_walk_per_sqrt_s = 0.03;
    double huber_delta = 2.0;
    int max_iterations = 10;
    double max_solver_time_sec = 0.08;
    int max_nodes = 600;
};

struct FusionBootstrapConfig
{
    // Bounds used while solving the bootstrap Sim(2) and by the subsequent
    // scale-aware runtime. Kept configurable because early VIO scale can be
    // far outside the nominal range on weakly observable sequences.
    // Startup VIO can be substantially mis-scaled on weakly observable
    // sequences; these are bootstrap bounds, not a prior that pulls stable
    // datasets away from scale 1.
    double scale_min = 0.1;
    double scale_max = 8.0;
    int min_samples = 8;
    int min_unique_tiles = 3;
    int max_samples = 80;
    double min_sample_separation_m = 2.5;
    double min_pair_baseline_m = 5.0;
    double min_baseline_m = 100.0;
    double ransac_threshold_m = 8.0;
    double max_rmse_m = 5.0;
    double translation_sigma_floor_m = 3.0;
    double yaw_sigma_floor_deg = 3.0;
};

struct FusionOutputConfig
{
    double vertical_sigma_m = 1000.0;
    double smoothing_time_constant_sec = 3.0;
    int path_max_poses = 10000;
    std::string fused_result_file;
    std::string internal_result_file;
    std::string diagnostics_file;
    bool record_diagnostics = false;
};

struct FusionConfig
{
    FusionFrameConfig frames;
    FusionTopicConfig topics;
    FusionGeodesyConfig geodesy;
    FusionMeasurementConfig measurement;
    FusionRecoveryConfig recovery;
    FusionPoseGraphConfig pose_graph;
    FusionBootstrapConfig bootstrap;
    FusionOutputConfig output;
};

FusionConfig loadFusionConfig(rclcpp::Node& node);

// Runtime scale tracking uses two independently observable evidence sets. The
// per-set baseline is shorter than epoch bootstrap but remains tied to the
// absolute-position health budget.
double runtimeScaleBaselineM(const FusionConfig& config);

// Returns the covariance multiplier for a repeated-tile factor.  Reduction
// from the maximum requires joint temporal, spatial and independent-map-tile
// evidence and is bounded by adaptive_same_tile_min_inflation.
double adaptiveSameTileCovarianceInflation(
    const FusionMeasurementConfig& config,
    double same_tile_delta_sec,
    double same_tile_baseline_m,
    std::size_t independent_tile_count,
    double baseline_reference_m = 20.0);

}  // namespace loose_vpr_fusion
