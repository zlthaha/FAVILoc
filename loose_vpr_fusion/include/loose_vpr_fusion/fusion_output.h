#pragma once

#include "loose_vpr_fusion/fusion_config.h"

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>

namespace loose_vpr_fusion
{

// Covariance layers and residual for one measurement. The innovation path is
// also used by the health gates; the factor path is kept separate so optional
// evidence weighting cannot change admission or recovery decisions.
struct FusionInnovationDiagnostic
{
    bool valid = false;
    Eigen::Vector2d residual_en = Eigen::Vector2d::Zero();
    // Raw Matcher covariance after rotation into the Fusion ENU origin.
    Eigen::Matrix2d matcher_measurement_covariance_en =
        Eigen::Matrix2d::Zero();
    // Fusion covariance after its floor and repeated-tile inflation.
    Eigen::Matrix2d effective_measurement_covariance_en =
        Eigen::Matrix2d::Zero();
    Eigen::Matrix2d innovation_covariance_en = Eigen::Matrix2d::Zero();
    double covariance_inflation = 1.0;
    double factor_covariance_inflation = 1.0;
    double process_variance = 0.0;
    // Timestamp uncertainty is disabled until the input contract carries a
    // calibrated exposure-time uncertainty; processing latency is not this term.
    double delay_variance_m2 = 0.0;
    Eigen::Matrix2d delay_covariance_en = Eigen::Matrix2d::Zero();
    bool alignment_covariance_in_gate = false;
    std::string odometry_association_mode = "exact";
    double gate_threshold = 0.0;
    int degrees_of_freedom = 2;
};

struct FusionDiagnosticRecord
{
    double timestamp = std::numeric_limits<double>::quiet_NaN();
    uint64_t query_id = 0;
    uint8_t source = 0;
    std::string observation_role = "unknown";
    uint8_t matcher_status = 0;
    std::string tile_id;
    bool prediction_valid = false;
    double predicted_east_m = std::numeric_limits<double>::quiet_NaN();
    double predicted_north_m = std::numeric_limits<double>::quiet_NaN();
    std::string predicted_tile_id;
    double predicted_tile_distance_m = std::numeric_limits<double>::quiet_NaN();
    double measurement_east_m = std::numeric_limits<double>::quiet_NaN();
    double measurement_north_m = std::numeric_limits<double>::quiet_NaN();
    double innovation_m = std::numeric_limits<double>::quiet_NaN();
    double innovation_chi2 = std::numeric_limits<double>::quiet_NaN();
    double innovation_east_m = std::numeric_limits<double>::quiet_NaN();
    double innovation_north_m = std::numeric_limits<double>::quiet_NaN();
    // On-disk "reported" columns retain their historical names, but contain
    // the raw Matcher covariance in the Fusion ENU origin (no Fusion floor).
    double reported_covariance_ee_m2 = std::numeric_limits<double>::quiet_NaN();
    double reported_covariance_en_m2 = std::numeric_limits<double>::quiet_NaN();
    double reported_covariance_nn_m2 = std::numeric_limits<double>::quiet_NaN();
    double effective_covariance_ee_m2 = std::numeric_limits<double>::quiet_NaN();
    double effective_covariance_en_m2 = std::numeric_limits<double>::quiet_NaN();
    double effective_covariance_nn_m2 = std::numeric_limits<double>::quiet_NaN();
    double innovation_covariance_ee_m2 = std::numeric_limits<double>::quiet_NaN();
    double innovation_covariance_en_m2 = std::numeric_limits<double>::quiet_NaN();
    double innovation_covariance_nn_m2 = std::numeric_limits<double>::quiet_NaN();
    double covariance_inflation = std::numeric_limits<double>::quiet_NaN();
    double factor_covariance_inflation = std::numeric_limits<double>::quiet_NaN();
    double innovation_process_variance_m2 = std::numeric_limits<double>::quiet_NaN();
    double innovation_gate_threshold = std::numeric_limits<double>::quiet_NaN();
    int innovation_degrees_of_freedom = 2;
    // Version 2 separates raw Matcher covariance from Fusion-side floors.
    uint8_t covariance_semantics_version = 2;
    uint8_t covariance_type = 0;
    double retrieval_score = std::numeric_limits<double>::quiet_NaN();
    double retrieval_margin = std::numeric_limits<double>::quiet_NaN();
    uint32_t candidate_count = 0;
    uint32_t raw_match_count = 0;
    uint32_t inlier_count = 0;
    double inlier_ratio = std::numeric_limits<double>::quiet_NaN();
    double reprojection_rmse_px = std::numeric_limits<double>::quiet_NaN();
    double inlier_coverage = std::numeric_limits<double>::quiet_NaN();
    double camera_tilt_deg = std::numeric_limits<double>::quiet_NaN();
    double matcher_processing_sec = std::numeric_limits<double>::quiet_NaN();
    // This is Matcher pipeline duration, not end-to-end exposure-to-receipt age.
    double timestamp_uncertainty_sec = 0.0;
    double delay_variance_m2 = 0.0;
    double delay_covariance_ee_m2 = 0.0;
    double delay_covariance_en_m2 = 0.0;
    double delay_covariance_nn_m2 = 0.0;
    double associated_odometry_stamp =
        std::numeric_limits<double>::quiet_NaN();
    double applied_time_offset_sec = 0.0;
    double interpolation_fraction =
        std::numeric_limits<double>::quiet_NaN();
    double interpolation_bracket_sec =
        std::numeric_limits<double>::quiet_NaN();
    bool alignment_covariance_in_gate = false;
    bool alignment_covariance_in_graph_prior = true;
    std::string odometry_association_mode = "none";
    bool accepted = false;
    bool recovery_required = false;
    bool global_probe_active = false;
    std::size_t global_probe_sample_count = 0;
    std::size_t recovery_hint_count = 0;
    std::size_t recovery_hint_best_support_count = 0;
    double recovery_hint_best_east_correction_m =
        std::numeric_limits<double>::quiet_NaN();
    double recovery_hint_best_north_correction_m =
        std::numeric_limits<double>::quiet_NaN();
    double recovery_hint_best_baseline_m =
        std::numeric_limits<double>::quiet_NaN();
    double recovery_hint_best_rmse_m =
        std::numeric_limits<double>::quiet_NaN();
    bool recovery_output_convergence_active = false;
    bool local_recovery_proposal_valid = false;
    std::string local_recovery_model = "none";
    std::size_t local_recovery_sample_count = 0;
    std::size_t local_recovery_validation_count = 0;
    std::size_t local_recovery_contradiction_count = 0;
    double local_recovery_baseline_m = std::numeric_limits<double>::quiet_NaN();
    double local_recovery_rmse_m = std::numeric_limits<double>::quiet_NaN();
    bool local_model_selection_evaluated = false;
    std::string local_model_selection_choice = "none";
    std::string local_model_selection_reason = "not_evaluated";
    std::size_t local_validation_sample_count = 0;
    std::size_t local_validation_unique_tile_count = 0;
    double local_validation_effective_tile_count =
        std::numeric_limits<double>::quiet_NaN();
    bool local_translation_validation_valid = false;
    double local_translation_validation_chi2_sum =
        std::numeric_limits<double>::quiet_NaN();
    double local_translation_validation_mean_chi2 =
        std::numeric_limits<double>::quiet_NaN();
    double local_translation_validation_nll =
        std::numeric_limits<double>::quiet_NaN();
    bool local_se2_validation_valid = false;
    double local_se2_validation_chi2_sum =
        std::numeric_limits<double>::quiet_NaN();
    double local_se2_validation_mean_chi2 =
        std::numeric_limits<double>::quiet_NaN();
    double local_se2_validation_nll =
        std::numeric_limits<double>::quiet_NaN();
    double local_se2_yaw_deg = std::numeric_limits<double>::quiet_NaN();
    double local_se2_yaw_sigma_raw_deg =
        std::numeric_limits<double>::quiet_NaN();
    double local_se2_yaw_sigma_final_deg =
        std::numeric_limits<double>::quiet_NaN();
    bool local_se2_yaw_significant = false;
    double local_se2_rmse_improvement_m =
        std::numeric_limits<double>::quiet_NaN();
    double local_se2_required_rmse_improvement_m =
        std::numeric_limits<double>::quiet_NaN();
    bool local_se2_rmse_margin_met = false;
    double vio_translation_scale = 1.0;
    bool tracking_scale_proposal_valid = false;
    std::size_t tracking_scale_sample_count = 0;
    std::size_t tracking_scale_validation_count = 0;
    std::size_t tracking_scale_contradiction_count = 0;
    double tracking_scale_proposal_scale = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_raw_scale = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_raw_sigma = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_prior = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_prior_sigma = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_posterior_sigma = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_baseline_m = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_rmse_m = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_first_stamp = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_last_stamp = std::numeric_limits<double>::quiet_NaN();
    bool tracking_scale_local_shadow_evaluated = false;
    bool tracking_scale_local_shadow_valid = false;
    std::size_t tracking_scale_local_shadow_sample_count = 0;
    std::size_t tracking_scale_local_shadow_unique_tile_count = 0;
    double tracking_scale_local_shadow_scale =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_raw_scale =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_raw_log_scale_sigma =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_posterior_sigma =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_baseline_m =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_path_length_m =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_time_span_sec =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_rmse_m =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_maximum_path_length_m =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_source_baseline_m =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_source_path_length_m =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_vs_source_drift_m =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_local_shadow_latest_observation_residual_m =
        std::numeric_limits<double>::quiet_NaN();
    bool tracking_scale_local_shadow_latest_observation_inlier = false;
    bool local_pair_scale_evaluated = false;
    bool local_pair_scale_valid = false;
    std::size_t local_pair_scale_geometric_pair_count = 0;
    std::size_t local_pair_scale_covariance_rejected_count = 0;
    std::size_t local_pair_scale_sample_count = 0;
    double local_pair_scale_median = std::numeric_limits<double>::quiet_NaN();
    double local_pair_scale_log_mad = std::numeric_limits<double>::quiet_NaN();
    double local_pair_scale_minimum_baseline_sigma =
        std::numeric_limits<double>::quiet_NaN();
    double local_pair_scale_propagated = std::numeric_limits<double>::quiet_NaN();
    bool tracking_scale_commit_valid = false;
    double tracking_scale_previous_committed = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_latest_committed = std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_commit_stamp = std::numeric_limits<double>::quiet_NaN();
    double recovery_scale_prior = std::numeric_limits<double>::quiet_NaN();
    double recovery_scale_prior_sigma = std::numeric_limits<double>::quiet_NaN();
    double recovery_raw_scale = std::numeric_limits<double>::quiet_NaN();
    double recovery_raw_scale_sigma = std::numeric_limits<double>::quiet_NaN();
    double recovery_posterior_scale = std::numeric_limits<double>::quiet_NaN();
    double recovery_posterior_scale_sigma = std::numeric_limits<double>::quiet_NaN();
    std::string routine_graph_mode;
    double global_g_east_m = std::numeric_limits<double>::quiet_NaN();
    double global_g_north_m = std::numeric_limits<double>::quiet_NaN();
    double global_g_yaw_deg = std::numeric_limits<double>::quiet_NaN();
    double local_c_east_m = std::numeric_limits<double>::quiet_NaN();
    double local_c_north_m = std::numeric_limits<double>::quiet_NaN();
    double local_c_yaw_deg = std::numeric_limits<double>::quiet_NaN();
    std::string detail;
    // Positive chi2 difference favors the pending candidate scale.
    double tracking_scale_confirmation_chi2_delta =
        std::numeric_limits<double>::quiet_NaN();
    std::size_t tracking_scale_confirmation_sample_count = 0;
    std::size_t tracking_scale_confirmation_candidate_support_count = 0;
    std::size_t tracking_scale_confirmation_current_support_count = 0;
    // Bootstrap diagnostics are populated while the current epoch is
    // collecting global observations; they do not affect fusion decisions.
    std::string bootstrap_reason = "not_applicable";
    std::size_t bootstrap_candidate_inlier_count = 0;
    std::size_t bootstrap_candidate_unique_tile_count = 0;
    double bootstrap_candidate_baseline_m = std::numeric_limits<double>::quiet_NaN();
    double bootstrap_candidate_rmse_m = std::numeric_limits<double>::quiet_NaN();
    bool bootstrap_current_sample_inlier_valid = false;
    bool bootstrap_current_sample_inlier = false;
    double bootstrap_translation_delta_m = std::numeric_limits<double>::quiet_NaN();
    double bootstrap_yaw_delta_deg = std::numeric_limits<double>::quiet_NaN();
    int bootstrap_stable_confirmation_count = 0;
    // Graph-independent displacement consistency against the previous trusted
    // absolute factor; diagnostic-only.
    bool temporal_consistency_evaluated = false;
    bool temporal_reference_valid = false;
    uint64_t temporal_reference_query_id = 0;
    double temporal_reference_stamp = std::numeric_limits<double>::quiet_NaN();
    double temporal_baseline_m = std::numeric_limits<double>::quiet_NaN();
    bool temporal_baseline_sufficient = false;
    double temporal_residual_east_m = std::numeric_limits<double>::quiet_NaN();
    double temporal_residual_north_m = std::numeric_limits<double>::quiet_NaN();
    double temporal_residual_m = std::numeric_limits<double>::quiet_NaN();
    double temporal_chi2 = std::numeric_limits<double>::quiet_NaN();
    bool temporal_consistent = false;
    bool quality_evidence_evaluated = false;
    bool quality_evidence_pass = true;
    int quality_evidence_score = 0;
    int quality_evidence_primary_votes = 0;
    bool principal_support_evaluated = false;
    bool principal_support_strong = false;
};

class FusionOutput
{
public:
    FusionOutput() = default;
    ~FusionOutput();

    FusionOutput(const FusionOutput&) = delete;
    FusionOutput& operator=(const FusionOutput&) = delete;

    void initialize(const FusionOutputConfig& config);
    bool hasDiagnosticsFile() const;
    void writeResultPose(const geometry_msgs::msg::PoseStamped& pose);
    void writeInternalResultPose(const geometry_msgs::msg::PoseStamped& pose);
    void flushResult();
    void writeDiagnostic(const FusionDiagnosticRecord& record);

private:
    static const char* sourceName(uint8_t source);
    static void writeTumPose(
        std::ofstream* stream, const geometry_msgs::msg::PoseStamped& pose);

    std::ofstream fused_result_stream_;
    std::ofstream internal_result_stream_;
    bool detailed_ = false;
    std::ofstream diagnostics_stream_;
};

}  // namespace loose_vpr_fusion
