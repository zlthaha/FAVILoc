#include "loose_vpr_fusion/fusion_output.h"

#include "loose_vpr_fusion/fusion_types.h"
#include "loose_vpr_fusion/ros2_logging.h"
#include <vpr_loose_msgs/msg/loose_vpr_measurement.hpp>

#include <algorithm>
#include <iomanip>
#include <limits>
#include <stdexcept>

namespace loose_vpr_fusion
{

FusionOutput::~FusionOutput()
{
    if (fused_result_stream_.is_open()) fused_result_stream_.flush();
    if (internal_result_stream_.is_open()) internal_result_stream_.flush();
    if (diagnostics_stream_.is_open()) diagnostics_stream_.flush();
}

void FusionOutput::initialize(const FusionOutputConfig& config)
{
    if (!config.fused_result_file.empty())
    {
        fused_result_stream_.open(config.fused_result_file.c_str(),
                                  std::ios::out | std::ios::trunc);
        if (!fused_result_stream_.is_open())
            throw std::runtime_error("failed to open fused result file: " +
                                     config.fused_result_file);
        fused_result_stream_ << "# timestamp tx ty tz qx qy qz qw\n";
        fused_result_stream_.flush();
        FUSION_INFO("[LooseVprFusion] saving fused trajectory to %s",
                 config.fused_result_file.c_str());
    }

    if (!config.internal_result_file.empty())
    {
        internal_result_stream_.open(config.internal_result_file.c_str(),
                                     std::ios::out | std::ios::trunc);
        if (!internal_result_stream_.is_open())
            throw std::runtime_error("failed to open internal result file: " +
                                     config.internal_result_file);
        internal_result_stream_ << "# timestamp tx ty tz qx qy qz qw\n";
        internal_result_stream_.flush();
        FUSION_INFO("[LooseVprFusion] saving internal trajectory to %s",
                 config.internal_result_file.c_str());
    }

    if (!config.diagnostics_file.empty())
    {
        diagnostics_stream_.open(config.diagnostics_file.c_str(),
                                 std::ios::out | std::ios::trunc);
        if (!diagnostics_stream_.is_open())
            throw std::runtime_error("failed to open fusion diagnostics file: " +
                                     config.diagnostics_file);
        detailed_ = config.record_diagnostics;
        if (!detailed_)
        {
            diagnostics_stream_ <<
                "# timestamp\tquery_id\tsource\tobservation_role\tmatcher_status\ttile_id"
                "\tmeasurement_east_m\tmeasurement_north_m\tinnovation_m\tinnovation_chi2"
                "\taccepted\trecovery_required\tglobal_probe_active\troutine_graph_mode"
                "\tbootstrap_reason\tdetail\n";
        }
        else
            diagnostics_stream_ <<
            "# timestamp\tquery_id\tsource\tobservation_role\tmatcher_status\ttile_id\tprediction_valid"
            "\tpredicted_east_m\tpredicted_north_m\tpredicted_tile_id"
            "\tpredicted_tile_distance_m\tmeasurement_east_m\tmeasurement_north_m"
            "\tinnovation_m\tinnovation_chi2\tinnovation_east_m"
            "\tinnovation_north_m\treported_covariance_ee_m2"
            "\treported_covariance_en_m2\treported_covariance_nn_m2"
            "\teffective_covariance_ee_m2\teffective_covariance_en_m2"
            "\teffective_covariance_nn_m2\tinnovation_covariance_ee_m2"
            "\tinnovation_covariance_en_m2\tinnovation_covariance_nn_m2"
            "\tcovariance_inflation\tfactor_covariance_inflation"
            "\tinnovation_process_variance_m2"
            "\tinnovation_gate_threshold\tinnovation_degrees_of_freedom"
            "\tcovariance_semantics_version\tcovariance_type"
            "\tretrieval_score\tretrieval_margin"
            "\tcandidate_count\traw_match_count\tinlier_count\tinlier_ratio"
            "\treprojection_rmse_px\tinlier_coverage\tcamera_tilt_deg"
            "\tmatcher_processing_sec\tassociated_odometry_stamp"
            "\tapplied_time_offset_sec\ttimestamp_uncertainty_sec"
            "\tinterpolation_fraction\tinterpolation_bracket_sec"
            "\tdelay_variance_m2\tdelay_covariance_ee_m2"
            "\tdelay_covariance_en_m2\tdelay_covariance_nn_m2"
            "\talignment_covariance_in_gate\talignment_covariance_in_graph_prior"
            "\todometry_association_mode\taccepted\trecovery_required"
            "\tglobal_probe_active\tglobal_probe_sample_count"
            "\trecovery_hint_count\trecovery_hint_best_support_count"
            "\trecovery_hint_best_east_correction_m"
            "\trecovery_hint_best_north_correction_m"
            "\trecovery_hint_best_baseline_m\trecovery_hint_best_rmse_m"
            "\trecovery_output_convergence_active"
            "\tlocal_recovery_proposal_valid\tlocal_recovery_model"
            "\tlocal_recovery_sample_count\tlocal_recovery_validation_count"
            "\tlocal_recovery_contradiction_count\tlocal_recovery_baseline_m"
            "\tlocal_recovery_rmse_m"
            "\tlocal_model_selection_evaluated\tlocal_model_selection_choice"
            "\tlocal_model_selection_reason\tlocal_validation_sample_count"
            "\tlocal_validation_unique_tile_count"
            "\tlocal_validation_effective_tile_count"
            "\tlocal_translation_validation_valid"
            "\tlocal_translation_validation_chi2_sum"
            "\tlocal_translation_validation_mean_chi2"
            "\tlocal_translation_validation_nll"
            "\tlocal_se2_validation_valid\tlocal_se2_validation_chi2_sum"
            "\tlocal_se2_validation_mean_chi2\tlocal_se2_validation_nll"
            "\tlocal_se2_yaw_deg\tlocal_se2_yaw_sigma_raw_deg"
            "\tlocal_se2_yaw_sigma_final_deg\tlocal_se2_yaw_significant"
            "\tlocal_se2_rmse_improvement_m"
            "\tlocal_se2_required_rmse_improvement_m"
            "\tlocal_se2_rmse_margin_met"
            "\tvio_translation_scale\ttracking_scale_proposal_valid"
            "\ttracking_scale_sample_count\ttracking_scale_validation_count"
            "\ttracking_scale_contradiction_count\ttracking_scale_proposal_scale"
            "\ttracking_scale_raw_scale\ttracking_scale_raw_sigma"
            "\ttracking_scale_prior\ttracking_scale_prior_sigma"
            "\ttracking_scale_posterior_sigma\ttracking_scale_proposal_baseline_m"
            "\ttracking_scale_proposal_rmse_m\ttracking_scale_proposal_first_stamp"
            "\ttracking_scale_proposal_last_stamp"
            "\ttracking_scale_local_shadow_evaluated"
            "\ttracking_scale_local_shadow_valid"
            "\ttracking_scale_local_shadow_sample_count"
            "\ttracking_scale_local_shadow_unique_tile_count"
            "\ttracking_scale_local_shadow_scale"
            "\ttracking_scale_local_shadow_raw_scale"
            "\ttracking_scale_local_shadow_raw_log_scale_sigma"
            "\ttracking_scale_local_shadow_posterior_sigma"
            "\ttracking_scale_local_shadow_baseline_m"
            "\ttracking_scale_local_shadow_path_length_m"
            "\ttracking_scale_local_shadow_time_span_sec"
            "\ttracking_scale_local_shadow_rmse_m"
            "\ttracking_scale_local_shadow_maximum_path_length_m"
            "\ttracking_scale_local_shadow_source_baseline_m"
            "\ttracking_scale_local_shadow_source_path_length_m"
            "\ttracking_scale_local_shadow_vs_source_drift_m"
            "\ttracking_scale_local_shadow_latest_observation_residual_m"
            "\ttracking_scale_local_shadow_latest_observation_inlier"
            "\tlocal_pair_scale_evaluated\tlocal_pair_scale_valid"
            "\tlocal_pair_scale_geometric_pair_count"
            "\tlocal_pair_scale_covariance_rejected_count"
            "\tlocal_pair_scale_sample_count\tlocal_pair_scale_median"
            "\tlocal_pair_scale_log_mad\tlocal_pair_scale_minimum_baseline_sigma"
            "\tlocal_pair_scale_propagated"
            "\ttracking_scale_commit_valid\ttracking_scale_previous_committed"
            "\ttracking_scale_latest_committed\ttracking_scale_commit_stamp"
            "\trecovery_scale_prior\trecovery_scale_prior_sigma"
            "\trecovery_raw_scale\trecovery_raw_scale_sigma"
            "\trecovery_posterior_scale\trecovery_posterior_scale_sigma"
            "\troutine_graph_mode"
            "\tglobal_g_east_m\tglobal_g_north_m\tglobal_g_yaw_deg"
            "\tlocal_c_east_m\tlocal_c_north_m\tlocal_c_yaw_deg\tdetail"
            "\ttracking_scale_confirmation_chi2_delta"
            "\ttracking_scale_confirmation_sample_count"
            "\ttracking_scale_confirmation_candidate_support_count"
            "\ttracking_scale_confirmation_current_support_count"
            "\tbootstrap_reason\tbootstrap_candidate_inlier_count"
            "\tbootstrap_candidate_unique_tile_count"
            "\tbootstrap_candidate_baseline_m\tbootstrap_candidate_rmse_m"
            "\tbootstrap_current_sample_inlier_valid"
            "\tbootstrap_current_sample_inlier"
            "\tbootstrap_translation_delta_m\tbootstrap_yaw_delta_deg"
            "\tbootstrap_stable_confirmation_count"
            "\ttemporal_consistency_evaluated\ttemporal_reference_valid"
            "\ttemporal_reference_query_id\ttemporal_reference_stamp"
            "\ttemporal_baseline_m\ttemporal_baseline_sufficient"
            "\ttemporal_residual_east_m"
            "\ttemporal_residual_north_m\ttemporal_residual_m"
            "\ttemporal_chi2\ttemporal_consistent"
            "\tquality_evidence_evaluated\tquality_evidence_pass"
            "\tquality_evidence_score\tquality_evidence_primary_votes"
            "\tprincipal_support_evaluated\tprincipal_support_strong\n";
        diagnostics_stream_.flush();
        FUSION_INFO("[LooseVprFusion] saving per-query diagnostics to %s",
                 config.diagnostics_file.c_str());
    }
}

bool FusionOutput::hasDiagnosticsFile() const
{
    return diagnostics_stream_.is_open();
}

void FusionOutput::writeResultPose(const geometry_msgs::msg::PoseStamped& pose)
{
    writeTumPose(&fused_result_stream_, pose);
}

void FusionOutput::writeInternalResultPose(const geometry_msgs::msg::PoseStamped& pose)
{
    writeTumPose(&internal_result_stream_, pose);
}

void FusionOutput::writeTumPose(
    std::ofstream* stream, const geometry_msgs::msg::PoseStamped& pose)
{
    if (!stream || !stream->is_open()) return;
    *stream << std::fixed << std::setprecision(9)
            << fusionSeconds(pose.header.stamp) << ' '
            << pose.pose.position.x << ' '
            << pose.pose.position.y << ' '
            << pose.pose.position.z << ' '
            << pose.pose.orientation.x << ' '
            << pose.pose.orientation.y << ' '
            << pose.pose.orientation.z << ' '
            << pose.pose.orientation.w << '\n';
}

void FusionOutput::flushResult()
{
    if (fused_result_stream_.is_open()) fused_result_stream_.flush();
    if (internal_result_stream_.is_open()) internal_result_stream_.flush();
}

const char* FusionOutput::sourceName(uint8_t source)
{
    if (source == vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
        return "global";
    if (source == vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION)
        return "prediction";
    return "unknown";
}

void FusionOutput::writeDiagnostic(const FusionDiagnosticRecord& record)
{
    if (!diagnostics_stream_.is_open()) return;
    std::string safe_detail = record.detail;
    std::replace(safe_detail.begin(), safe_detail.end(), '\t', ' ');
    std::replace(safe_detail.begin(), safe_detail.end(), '\n', ' ');
    if (!detailed_)
    {
        diagnostics_stream_ << std::fixed << std::setprecision(9)
            << record.timestamp << '\t' << record.query_id << '\t'
            << sourceName(record.source) << '\t' << record.observation_role << '\t'
            << static_cast<int>(record.matcher_status) << '\t' << record.tile_id << '\t'
            << record.measurement_east_m << '\t' << record.measurement_north_m << '\t'
            << record.innovation_m << '\t' << record.innovation_chi2 << '\t'
            << record.accepted << '\t' << record.recovery_required << '\t'
            << record.global_probe_active << '\t' << record.routine_graph_mode << '\t'
            << record.bootstrap_reason << '\t' << safe_detail << std::endl;
        return;
    }
    diagnostics_stream_ << std::fixed << std::setprecision(9)
        << record.timestamp << '\t' << record.query_id << '\t'
        << sourceName(record.source) << '\t'
        << record.observation_role << '\t'
        << static_cast<int>(record.matcher_status) << '\t' << record.tile_id << '\t'
        << (record.prediction_valid ? 1 : 0) << '\t'
        << record.predicted_east_m << '\t' << record.predicted_north_m << '\t'
        << record.predicted_tile_id << '\t' << record.predicted_tile_distance_m << '\t'
        << record.measurement_east_m << '\t' << record.measurement_north_m << '\t'
        << record.innovation_m << '\t' << record.innovation_chi2 << '\t'
        << record.innovation_east_m << '\t' << record.innovation_north_m << '\t'
        << record.reported_covariance_ee_m2 << '\t'
        << record.reported_covariance_en_m2 << '\t'
        << record.reported_covariance_nn_m2 << '\t'
        << record.effective_covariance_ee_m2 << '\t'
        << record.effective_covariance_en_m2 << '\t'
        << record.effective_covariance_nn_m2 << '\t'
        << record.innovation_covariance_ee_m2 << '\t'
        << record.innovation_covariance_en_m2 << '\t'
        << record.innovation_covariance_nn_m2 << '\t'
        << record.covariance_inflation << '\t'
        << record.factor_covariance_inflation << '\t'
        << record.innovation_process_variance_m2 << '\t'
        << record.innovation_gate_threshold << '\t'
        << record.innovation_degrees_of_freedom << '\t'
        << static_cast<int>(record.covariance_semantics_version) << '\t'
        << static_cast<int>(record.covariance_type) << '\t'
        << record.retrieval_score << '\t' << record.retrieval_margin << '\t'
        << record.candidate_count << '\t' << record.raw_match_count << '\t'
        << record.inlier_count << '\t' << record.inlier_ratio << '\t'
        << record.reprojection_rmse_px << '\t' << record.inlier_coverage << '\t'
        << record.camera_tilt_deg << '\t' << record.matcher_processing_sec << '\t'
        << record.associated_odometry_stamp << '\t'
        << record.applied_time_offset_sec << '\t'
        << record.timestamp_uncertainty_sec << '\t'
        << record.interpolation_fraction << '\t'
        << record.interpolation_bracket_sec << '\t'
        << record.delay_variance_m2 << '\t'
        << record.delay_covariance_ee_m2 << '\t'
        << record.delay_covariance_en_m2 << '\t'
        << record.delay_covariance_nn_m2 << '\t'
        << (record.alignment_covariance_in_gate ? 1 : 0) << '\t'
        << (record.alignment_covariance_in_graph_prior ? 1 : 0) << '\t'
        << record.odometry_association_mode << '\t'
        << (record.accepted ? 1 : 0) << '\t'
        << (record.recovery_required ? 1 : 0) << '\t'
        << (record.global_probe_active ? 1 : 0) << '\t'
        << record.global_probe_sample_count << '\t'
        << record.recovery_hint_count << '\t'
        << record.recovery_hint_best_support_count << '\t'
        << record.recovery_hint_best_east_correction_m << '\t'
        << record.recovery_hint_best_north_correction_m << '\t'
        << record.recovery_hint_best_baseline_m << '\t'
        << record.recovery_hint_best_rmse_m << '\t'
        << (record.recovery_output_convergence_active ? 1 : 0) << '\t'
        << (record.local_recovery_proposal_valid ? 1 : 0) << '\t'
        << record.local_recovery_model << '\t'
        << record.local_recovery_sample_count << '\t'
        << record.local_recovery_validation_count << '\t'
        << record.local_recovery_contradiction_count << '\t'
        << record.local_recovery_baseline_m << '\t'
        << record.local_recovery_rmse_m << '\t'
        << (record.local_model_selection_evaluated ? 1 : 0) << '\t'
        << record.local_model_selection_choice << '\t'
        << record.local_model_selection_reason << '\t'
        << record.local_validation_sample_count << '\t'
        << record.local_validation_unique_tile_count << '\t'
        << record.local_validation_effective_tile_count << '\t'
        << (record.local_translation_validation_valid ? 1 : 0) << '\t'
        << record.local_translation_validation_chi2_sum << '\t'
        << record.local_translation_validation_mean_chi2 << '\t'
        << record.local_translation_validation_nll << '\t'
        << (record.local_se2_validation_valid ? 1 : 0) << '\t'
        << record.local_se2_validation_chi2_sum << '\t'
        << record.local_se2_validation_mean_chi2 << '\t'
        << record.local_se2_validation_nll << '\t'
        << record.local_se2_yaw_deg << '\t'
        << record.local_se2_yaw_sigma_raw_deg << '\t'
        << record.local_se2_yaw_sigma_final_deg << '\t'
        << (record.local_se2_yaw_significant ? 1 : 0) << '\t'
        << record.local_se2_rmse_improvement_m << '\t'
        << record.local_se2_required_rmse_improvement_m << '\t'
        << (record.local_se2_rmse_margin_met ? 1 : 0) << '\t'
        << record.vio_translation_scale << '\t'
        << (record.tracking_scale_proposal_valid ? 1 : 0) << '\t'
        << record.tracking_scale_sample_count << '\t'
        << record.tracking_scale_validation_count << '\t'
        << record.tracking_scale_contradiction_count << '\t'
        << record.tracking_scale_proposal_scale << '\t'
        << record.tracking_scale_raw_scale << '\t'
        << record.tracking_scale_raw_sigma << '\t'
        << record.tracking_scale_prior << '\t'
        << record.tracking_scale_prior_sigma << '\t'
        << record.tracking_scale_posterior_sigma << '\t'
        << record.tracking_scale_proposal_baseline_m << '\t'
        << record.tracking_scale_proposal_rmse_m << '\t'
        << record.tracking_scale_proposal_first_stamp << '\t'
        << record.tracking_scale_proposal_last_stamp << '\t'
        << (record.tracking_scale_local_shadow_evaluated ? 1 : 0) << '\t'
        << (record.tracking_scale_local_shadow_valid ? 1 : 0) << '\t'
        << record.tracking_scale_local_shadow_sample_count << '\t'
        << record.tracking_scale_local_shadow_unique_tile_count << '\t'
        << record.tracking_scale_local_shadow_scale << '\t'
        << record.tracking_scale_local_shadow_raw_scale << '\t'
        << record.tracking_scale_local_shadow_raw_log_scale_sigma << '\t'
        << record.tracking_scale_local_shadow_posterior_sigma << '\t'
        << record.tracking_scale_local_shadow_baseline_m << '\t'
        << record.tracking_scale_local_shadow_path_length_m << '\t'
        << record.tracking_scale_local_shadow_time_span_sec << '\t'
        << record.tracking_scale_local_shadow_rmse_m << '\t'
        << record.tracking_scale_local_shadow_maximum_path_length_m << '\t'
        << record.tracking_scale_local_shadow_source_baseline_m << '\t'
        << record.tracking_scale_local_shadow_source_path_length_m << '\t'
        << record.tracking_scale_local_shadow_vs_source_drift_m << '\t'
        << record.tracking_scale_local_shadow_latest_observation_residual_m << '\t'
        << (record.tracking_scale_local_shadow_latest_observation_inlier ? 1 : 0) << '\t'
        << (record.local_pair_scale_evaluated ? 1 : 0) << '\t'
        << (record.local_pair_scale_valid ? 1 : 0) << '\t'
        << record.local_pair_scale_geometric_pair_count << '\t'
        << record.local_pair_scale_covariance_rejected_count << '\t'
        << record.local_pair_scale_sample_count << '\t'
        << record.local_pair_scale_median << '\t'
        << record.local_pair_scale_log_mad << '\t'
        << record.local_pair_scale_minimum_baseline_sigma << '\t'
        << record.local_pair_scale_propagated << '\t'
        << (record.tracking_scale_commit_valid ? 1 : 0) << '\t'
        << record.tracking_scale_previous_committed << '\t'
        << record.tracking_scale_latest_committed << '\t'
        << record.tracking_scale_commit_stamp << '\t'
        << record.recovery_scale_prior << '\t'
        << record.recovery_scale_prior_sigma << '\t'
        << record.recovery_raw_scale << '\t'
        << record.recovery_raw_scale_sigma << '\t'
        << record.recovery_posterior_scale << '\t'
        << record.recovery_posterior_scale_sigma << '\t'
        << record.routine_graph_mode << '\t'
        << record.global_g_east_m << '\t' << record.global_g_north_m << '\t'
        << record.global_g_yaw_deg << '\t'
        << record.local_c_east_m << '\t' << record.local_c_north_m << '\t'
        << record.local_c_yaw_deg << '\t' << safe_detail << '\t'
        << record.tracking_scale_confirmation_chi2_delta << '\t'
        << record.tracking_scale_confirmation_sample_count << '\t'
        << record.tracking_scale_confirmation_candidate_support_count << '\t'
        << record.tracking_scale_confirmation_current_support_count << '\t'
        << record.bootstrap_reason << '\t'
        << record.bootstrap_candidate_inlier_count << '\t'
        << record.bootstrap_candidate_unique_tile_count << '\t'
        << record.bootstrap_candidate_baseline_m << '\t'
        << record.bootstrap_candidate_rmse_m << '\t'
        << (record.bootstrap_current_sample_inlier_valid ? 1 : 0) << '\t'
        << (record.bootstrap_current_sample_inlier ? 1 : 0) << '\t'
        << record.bootstrap_translation_delta_m << '\t'
        << record.bootstrap_yaw_delta_deg << '\t'
        << record.bootstrap_stable_confirmation_count << '\t'
        << (record.temporal_consistency_evaluated ? 1 : 0) << '\t'
        << (record.temporal_reference_valid ? 1 : 0) << '\t'
        << record.temporal_reference_query_id << '\t'
        << record.temporal_reference_stamp << '\t'
        << record.temporal_baseline_m << '\t'
        << (record.temporal_baseline_sufficient ? 1 : 0) << '\t'
        << record.temporal_residual_east_m << '\t'
        << record.temporal_residual_north_m << '\t'
        << record.temporal_residual_m << '\t'
        << record.temporal_chi2 << '\t'
        << (record.temporal_consistent ? 1 : 0) << '\t'
        << (record.quality_evidence_evaluated ? 1 : 0) << '\t'
        << (record.quality_evidence_pass ? 1 : 0) << '\t'
        << record.quality_evidence_score << '\t'
        << record.quality_evidence_primary_votes << '\t'
        << (record.principal_support_evaluated ? 1 : 0) << '\t'
        << (record.principal_support_strong ? 1 : 0) << '\n';
    diagnostics_stream_.flush();
}

}  // namespace loose_vpr_fusion
