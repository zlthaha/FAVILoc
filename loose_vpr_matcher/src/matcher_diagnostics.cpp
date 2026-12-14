#include "loose_vpr_matcher/loose_vpr_matcher_core.h"

#include <algorithm>
#include <cmath>
#include <iomanip>

namespace loose_vpr_matcher
{

bool LooseVprMatcherCore::openDiagnostics(std::string* error)
{
    if (!config_.candidate_diagnostics_file.empty())
    {
        candidate_diagnostics_stream_.open(
            config_.candidate_diagnostics_file, std::ios::out | std::ios::trunc);
        if (!candidate_diagnostics_stream_.is_open())
        {
            if (error) *error = "failed to open candidate diagnostics file: " +
                config_.candidate_diagnostics_file;
            return false;
        }
        candidate_diagnostics_stream_
            << "# timestamp\tvio_epoch\tquery_id\tsource\tretrieval_rank\ttile_id"
            << "\tretrieval_score\tretrieval_margin\tquery_north_rotation_applied"
            << "\tapplied_rotation_deg\tselected\tstatus"
            << "\traw_matches\tinliers\tinlier_ratio\treprojection_rmse_px"
            << "\tinlier_coverage\tquery_width\tquery_height\tvalid_mask_ratio"
            << "\tprincipal_inside_inlier_hull\tprincipal_hull_signed_distance_px"
            << "\tprincipal_nearest_inlier_distance_px\tprincipal_local_inlier_count"
            << "\tprincipal_local_radius_px\tprincipal_support_strong"
            << "\tprincipal_support_sigma_m\tlegacy_sigma_m"
            << "\tprincipal_resampling_evaluated\tprincipal_resampling_valid"
            << "\tprincipal_resampling_successful_samples\tprincipal_resampling_p95_px"
            << "\tprincipal_model_disagreement_px"
            << "\tprincipal_model_disagreement_m\tprincipal_extrapolation_gate_rejected"
            << "\treprojection_mean_px\treprojection_median_px"
            << "\treprojection_p95_px\treprojection_max_px"
            << "\thomography_jacobian_00_px_per_px"
            << "\thomography_jacobian_01_px_per_px"
            << "\thomography_jacobian_10_px_per_px"
            << "\thomography_jacobian_11_px_per_px"
            << "\tpixel_to_enu_jacobian_ee_m_per_px"
            << "\tpixel_to_enu_jacobian_en_m_per_px"
            << "\tpixel_to_enu_jacobian_ne_m_per_px"
            << "\tpixel_to_enu_jacobian_nn_m_per_px"
            << "\tquery_to_enu_jacobian_ee_m_per_px"
            << "\tquery_to_enu_jacobian_en_m_per_px"
            << "\tquery_to_enu_jacobian_ne_m_per_px"
            << "\tquery_to_enu_jacobian_nn_m_per_px"
            << "\tprojection_covariance_px_ee_m2"
            << "\tprojection_covariance_px_en_m2"
            << "\tprojection_covariance_px_nn_m2"
            << "\tlongitude_deg\tlatitude_deg\tsigma_m"
            << "\tprojection_covariance_valid\tcovariance_fallback_used"
            << "\tsigma_minor_m\tcovariance_ee_m2\tcovariance_en_m2\tcovariance_nn_m2"
            << "\tcluster_valid_candidate_count\tcandidate_cluster_count"
            << "\tselected_cluster_size\tselected_cluster_spread_m"
            << "\tnearest_competing_cluster_distance_m"
            << "\tcluster_added_covariance_ee_m2"
            << "\tcluster_added_covariance_en_m2"
            << "\tcluster_added_covariance_nn_m2"
            << "\tselected_clustered_sigma_m"
            << "\tyaw_estimate_valid\tyaw_correction_deg\tyaw_affine_rmse_px"
            << "\tqueue_wait_ms\tpreprocess_ms\tsuperpoint_ms\ttile_load_ms"
            << "\tfeature_normalization_ms\tlightglue_ms\tgeometry_ms\ttask_total_ms"
            << "\ttask_queue_depth\tcandidate_count\trotation_count\tcache_hit"
            << "\teffective_lightglue_threshold\n";
        candidate_diagnostics_stream_.flush();
        ROS_INFO("[LooseVprMatcher] Candidate diagnostics: %s",
                 config_.candidate_diagnostics_file.c_str());
    }
    // Raw point diagnostics are optional and independent from candidate TSV.
    if (!config_.raw_match_diagnostics_file.empty())
    {
        raw_match_diagnostics_stream_.open(
            config_.raw_match_diagnostics_file, std::ios::out | std::ios::trunc);
        if (!raw_match_diagnostics_stream_.is_open())
        {
            if (error) *error = "failed to open raw match diagnostics file: " +
                config_.raw_match_diagnostics_file;
            return false;
        }
        raw_match_diagnostics_stream_
            << "timestamp\tvio_epoch\tquery_id\tsource\tretrieval_rank"
            << "\ttile_id\tcandidate_evaluation_index\tapplied_rotation_deg"
            << "\tselected\tstatus\tmatch_index\tquery_feature_index"
            << "\tsatellite_feature_index\tlightglue_score\tquery_x_px"
            << "\tquery_y_px\tsatellite_x_px\tsatellite_y_px\ttransformed_x_px"
            << "\ttransformed_y_px\tresidual_x_px\tresidual_y_px\tresidual_norm_px"
            << "\ttransformed_inlier\tquery_principal_x_px\tquery_principal_y_px"
            << "\tmapped_principal_x_px\tmapped_principal_y_px\tsatellite_width"
            << "\tsatellite_height\tquery_width\tquery_height\th00\th01\th02"
            << "\th10\th11\th12\th20\th21\th22"
            << "\tpixel_to_enu_00_m_per_px\tpixel_to_enu_01_m_per_px"
            << "\tpixel_to_enu_10_m_per_px\tpixel_to_enu_11_m_per_px"
            << "\tlongitude_deg\tlatitude_deg\thomography_valid\ttransformed_valid\n";
        raw_match_diagnostics_stream_.flush();
        ROS_INFO("[LooseVprMatcher] Raw match diagnostics: %s",
                 config_.raw_match_diagnostics_file.c_str());
    }
    return true;
}

void LooseVprMatcherCore::closeDiagnostics()
{
    if (candidate_diagnostics_stream_.is_open())
    {
        candidate_diagnostics_stream_.flush();
        candidate_diagnostics_stream_.close();
    }
    if (raw_match_diagnostics_stream_.is_open())
    {
        raw_match_diagnostics_stream_.flush();
        raw_match_diagnostics_stream_.close();
    }
}

void LooseVprMatcherCore::recordPerformance(const TaskPerformance& performance)
{
    PerformanceSummary& summary = performance_summary_;
    ++summary.task_count;
    summary.queue_wait_ms += performance.queue_wait_ms;
    summary.preprocess_ms += performance.preprocess_ms;
    summary.superpoint_ms += performance.superpoint_ms;
    summary.tile_load_ms += performance.tile_load_ms;
    summary.feature_normalization_ms += performance.feature_normalization_ms;
    summary.lightglue_ms += performance.lightglue_ms;
    summary.geometry_ms += performance.geometry_ms;
    summary.task_total_ms += performance.task_total_ms;
    summary.max_queue_wait_ms = std::max(summary.max_queue_wait_ms, performance.queue_wait_ms);
    summary.max_task_total_ms = std::max(summary.max_task_total_ms, performance.task_total_ms);
    summary.max_task_queue_depth = std::max(summary.max_task_queue_depth,
                                             performance.task_queue_depth);
    summary.candidate_count += static_cast<size_t>(std::max(0, performance.candidate_count));
    summary.rotation_count += static_cast<size_t>(std::max(0, performance.rotation_count));
    summary.tile_load_count += performance.tile_load_count;
    summary.cache_hit_count += performance.cache_hit_count;
    logPerformanceSummary(false);
}

void LooseVprMatcherCore::logPerformanceSummary(bool force)
{
    const ros::SteadyTime now = ros::SteadyTime::now();
    if (performance_summary_.task_count == 0) return;
    if (last_performance_log_.isZero())
    {
        last_performance_log_ = now;
        if (!force) return;
    }
    if (!force && (now - last_performance_log_).toSec() < 10.0) return;

    const PerformanceSummary& summary = performance_summary_;
    const double count = static_cast<double>(summary.task_count);
    const double cache_hit_percent = summary.tile_load_count > 0
        ? 100.0 * static_cast<double>(summary.cache_hit_count) /
          static_cast<double>(summary.tile_load_count)
        : 0.0;
    ROS_DEBUG("[LooseVprMatcher][Perf] n=%zu avg_ms(queue=%.2f preprocess=%.2f "
             "superpoint=%.2f tile_load=%.2f normalization=%.2f lightglue=%.2f "
             "geometry=%.2f task=%.2f) max_ms(queue=%.2f task=%.2f) "
             "max_queue_depth=%zu avg_candidates=%.2f avg_rotations=%.2f "
             "cache_hits=%zu/%zu(%.1f%%)",
             summary.task_count,
             summary.queue_wait_ms / count, summary.preprocess_ms / count,
             summary.superpoint_ms / count, summary.tile_load_ms / count,
             summary.feature_normalization_ms / count, summary.lightglue_ms / count,
             summary.geometry_ms / count, summary.task_total_ms / count,
             summary.max_queue_wait_ms, summary.max_task_total_ms,
             summary.max_task_queue_depth,
             static_cast<double>(summary.candidate_count) / count,
             static_cast<double>(summary.rotation_count) / count,
             summary.cache_hit_count, summary.tile_load_count, cache_hit_percent);
    performance_summary_ = PerformanceSummary{};
    last_performance_log_ = now;
}

void LooseVprMatcherCore::writeDiagnostics(
    const vpr_loose_msgs::LooseVprQuery& query,
    const vpr_loose_msgs::LooseVprRetrieval& retrieval,
    const std::vector<CandidateDiagnostic>& candidate_diagnostics,
    size_t best_diagnostic_index,
    const CandidateClusterSummary& candidate_cluster_summary,
    const TaskPerformance& performance, float lightglue_threshold)
{
    if (candidate_diagnostics_stream_.is_open())
    {
        const float retrieval_margin = retrieval.scores.size() > 1
            ? std::max(0.0F, retrieval.scores[0] - retrieval.scores[1])
            : std::numeric_limits<float>::quiet_NaN();
        for (size_t index = 0; index < candidate_diagnostics.size(); ++index)
        {
            const CandidateDiagnostic& diagnostic = candidate_diagnostics[index];
            const CandidateEvaluation& candidate = diagnostic.evaluation;
            const double sigma_m = candidate.covariance_sigma_major_m;
            candidate_diagnostics_stream_ << std::fixed << std::setprecision(9)
                << query.header.stamp.toSec() << '\t'
                << query.vio_epoch << '\t' << query.query_id << '\t'
                << static_cast<int>(retrieval.candidate_source) << '\t'
                << (candidate.retrieval_index + 1) << '\t' << candidate.tile_id << '\t'
                << diagnostic.retrieval_score << '\t' << retrieval_margin << '\t'
                << (query.north_rotation_applied ? 1 : 0) << '\t'
                << diagnostic.applied_rotation_deg << '\t'
                << (index == best_diagnostic_index ? 1 : 0) << '\t'
                << static_cast<int>(candidate.status) << '\t'
                << candidate.raw_matches << '\t' << candidate.inliers << '\t'
                << candidate.ratio << '\t' << candidate.rmse_px << '\t'
                << candidate.coverage << '\t' << diagnostic.query_width << '\t'
                << diagnostic.query_height << '\t' << diagnostic.valid_mask_ratio << '\t'
                << candidate.principal_inside_inlier_hull << '\t'
                << candidate.principal_hull_signed_distance_px << '\t'
                << candidate.principal_nearest_inlier_distance_px << '\t'
                << candidate.principal_local_inlier_count << '\t'
                << candidate.principal_local_radius_px << '\t'
                << (candidate.principal_support_strong ? 1 : 0) << '\t'
                << candidate.principal_support_sigma_m << '\t'
                << candidate.legacy_covariance_sigma_m << '\t'
                << (candidate.principal_resampling.evaluated ? 1 : 0) << '\t'
                << (candidate.principal_resampling.valid ? 1 : 0) << '\t'
                << candidate.principal_resampling.successful_samples << '\t'
                << candidate.principal_resampling.displacement_p95_px << '\t'
                << candidate.principal_model_disagreement_px << '\t'
                << candidate.principal_model_disagreement_m << '\t'
                << (candidate.principal_extrapolation_gate_rejected ? 1 : 0) << '\t'
                << candidate.reprojection_mean_px << '\t'
                << candidate.reprojection_median_px << '\t'
                << candidate.reprojection_p95_px << '\t'
                << candidate.reprojection_max_px << '\t'
                << candidate.homography_jacobian_px(0, 0) << '\t'
                << candidate.homography_jacobian_px(0, 1) << '\t'
                << candidate.homography_jacobian_px(1, 0) << '\t'
                << candidate.homography_jacobian_px(1, 1) << '\t'
                << candidate.pixel_to_enu_jacobian_m_per_px(0, 0) << '\t'
                << candidate.pixel_to_enu_jacobian_m_per_px(0, 1) << '\t'
                << candidate.pixel_to_enu_jacobian_m_per_px(1, 0) << '\t'
                << candidate.pixel_to_enu_jacobian_m_per_px(1, 1) << '\t'
                << candidate.query_to_enu_jacobian_m_per_px(0, 0) << '\t'
                << candidate.query_to_enu_jacobian_m_per_px(0, 1) << '\t'
                << candidate.query_to_enu_jacobian_m_per_px(1, 0) << '\t'
                << candidate.query_to_enu_jacobian_m_per_px(1, 1) << '\t'
                << candidate.projection_covariance_px(0, 0) << '\t'
                << candidate.projection_covariance_px(0, 1) << '\t'
                << candidate.projection_covariance_px(1, 1) << '\t'
                << candidate.lon << '\t'
                << candidate.lat << '\t' << sigma_m << '\t'
                << (candidate.projection_covariance_valid ? 1 : 0) << '\t'
                << (candidate.covariance_fallback_used ? 1 : 0) << '\t'
                << candidate.covariance_sigma_minor_m << '\t'
                << candidate.covariance_enu(0, 0) << '\t'
                << candidate.covariance_enu(0, 1) << '\t'
                << candidate.covariance_enu(1, 1) << '\t'
                << candidate_cluster_summary.valid_candidate_count << '\t'
                << candidate_cluster_summary.cluster_count << '\t'
                << candidate_cluster_summary.selected_cluster_size << '\t'
                << candidate_cluster_summary.selected_cluster_spread_m << '\t'
                << candidate_cluster_summary.nearest_competing_cluster_distance_m << '\t'
                << candidate_cluster_summary.added_covariance_enu(0, 0) << '\t'
                << candidate_cluster_summary.added_covariance_enu(0, 1) << '\t'
                << candidate_cluster_summary.added_covariance_enu(1, 1) << '\t'
                << candidate_cluster_summary.final_sigma_major_m << '\t'
                << (candidate.yaw_estimate_valid ? 1 : 0) << '\t'
                << candidate.yaw_correction_deg << '\t'
                << candidate.yaw_affine_rmse_px << '\t'
                << performance.queue_wait_ms << '\t'
                << performance.preprocess_ms << '\t'
                << performance.superpoint_ms << '\t'
                << diagnostic.tile_load_ms << '\t'
                << diagnostic.feature_normalization_ms << '\t'
                << diagnostic.lightglue_ms << '\t'
                << diagnostic.geometry_ms << '\t'
                << performance.task_total_ms << '\t'
                << performance.task_queue_depth << '\t'
                << performance.candidate_count << '\t'
                << performance.rotation_count << '\t'
                << (diagnostic.cache_hit ? 1 : 0) << '\t'
                << lightglue_threshold << '\n';
            ++candidate_diagnostics_pending_rows_;
        }
        // Keep file I/O away from the critical path: a normal shutdown still
        // flushes the tail, while long runs persist diagnostics in small
        // bounded batches.
        if (candidate_diagnostics_pending_rows_ >= 64)
        {
            candidate_diagnostics_stream_.flush();
            candidate_diagnostics_pending_rows_ = 0;
        }
    }
    if (raw_match_diagnostics_stream_.is_open())
    {
        for (size_t index = 0; index < candidate_diagnostics.size(); ++index)
        {
            const CandidateDiagnostic& diagnostic = candidate_diagnostics[index];
            const CandidateEvaluation& candidate = diagnostic.evaluation;
            const CandidatePointDiagnostics& points = diagnostic.point_diagnostics;
            for (const MatchPointDiagnostic& point : points.matches)
            {
                const bool projected_valid =
                    std::isfinite(point.projected_satellite_point_px.x) &&
                    std::isfinite(point.projected_satellite_point_px.y);
                raw_match_diagnostics_stream_ << std::fixed << std::setprecision(9)
                    << query.header.stamp.toSec() << '\t'
                    << query.vio_epoch << '\t' << query.query_id << '\t'
                    << static_cast<int>(retrieval.candidate_source) << '\t'
                    << (candidate.retrieval_index + 1) << '\t'
                    << candidate.tile_id << '\t' << index << '\t'
                    << diagnostic.applied_rotation_deg << '\t'
                    << (index == best_diagnostic_index ? 1 : 0) << '\t'
                    << static_cast<int>(candidate.status) << '\t'
                    << point.match_index << '\t' << point.query_feature_index << '\t'
                    << point.satellite_feature_index << '\t' << point.lightglue_score << '\t'
                    << point.query_point_px.x << '\t' << point.query_point_px.y << '\t'
                    << point.satellite_point_px.x << '\t' << point.satellite_point_px.y << '\t'
                    << point.projected_satellite_point_px.x << '\t'
                    << point.projected_satellite_point_px.y << '\t'
                    << point.residual_px.x << '\t' << point.residual_px.y << '\t'
                    << point.residual_norm_px << '\t' << (point.ransac_inlier ? 1 : 0) << '\t'
                    << points.query_principal_point_px.x << '\t'
                    << points.query_principal_point_px.y << '\t'
                    << points.mapped_principal_point_px.x << '\t'
                    << points.mapped_principal_point_px.y << '\t'
                    << points.satellite_width << '\t' << points.satellite_height << '\t'
                    << diagnostic.query_width << '\t' << diagnostic.query_height << '\t'
                    << points.homography(0, 0) << '\t' << points.homography(0, 1) << '\t'
                    << points.homography(0, 2) << '\t' << points.homography(1, 0) << '\t'
                    << points.homography(1, 1) << '\t' << points.homography(1, 2) << '\t'
                    << points.homography(2, 0) << '\t' << points.homography(2, 1) << '\t'
                    << points.homography(2, 2) << '\t'
                    << candidate.pixel_to_enu_jacobian_m_per_px(0, 0) << '\t'
                    << candidate.pixel_to_enu_jacobian_m_per_px(0, 1) << '\t'
                    << candidate.pixel_to_enu_jacobian_m_per_px(1, 0) << '\t'
                    << candidate.pixel_to_enu_jacobian_m_per_px(1, 1) << '\t'
                    << candidate.lon << '\t' << candidate.lat << '\t'
                    << (points.homography_valid ? 1 : 0) << '\t'
                    << (projected_valid ? 1 : 0) << '\n';
                ++raw_match_diagnostics_pending_rows_;
            }
        }
        if (raw_match_diagnostics_pending_rows_ >= 512)
        {
            raw_match_diagnostics_stream_.flush();
            raw_match_diagnostics_pending_rows_ = 0;
        }
    }
}

}  // namespace loose_vpr_matcher
