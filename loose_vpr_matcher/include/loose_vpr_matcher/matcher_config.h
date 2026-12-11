#pragma once

#include "loose_vpr_matcher/dpl_backend.h"

#include <cstddef>
#include <string>

namespace loose_vpr_matcher
{

struct MatcherConfig
{
    std::string database_id;
    std::string satellite_cache_index;
    std::string satellite_metadata;
    // Optional per-candidate TSV used to diagnose global-retrieval ambiguity.
    // Empty disables file output without changing matcher behaviour.
    std::string candidate_diagnostics_file;
    // Optional one-row-per-LightGlue-match TSV for offline point-level model
    // comparison. Empty avoids retaining point diagnostics or writing them.
    std::string raw_match_diagnostics_file;
    size_t association_cache_size = 64;
    size_t task_queue_size = 4;
    size_t completed_queue_size = 32;
    // Maximum number of decoded satellite .sfc feature tiles retained in the
    // CPU-memory LRU cache. This does not limit the number of candidates that
    // are loaded and matched for a query.
    size_t satellite_lru_size = 2;
    // Seconds to keep unmatched Query/Retrieval associations before expiring.
    double association_ttl_sec = 2.0;
    double extrinsic_history_sec = 10.0;
    bool query_clahe_enabled = false;
    // Diagnostic-only path for rectified raw-camera images. Never enable in
    // production: reported principal-point positions assume virtual nadir.
    bool allow_raw_query_diagnostics = false;
    bool yaw_init_sweep_enabled = true;
    int yaw_init_fast_accept_inliers = 15;
    double yaw_init_fast_accept_ratio = 0.45;
    int yaw_init_min_inliers = 15;
    double yaw_init_min_inlier_ratio = 0.40;
    double yaw_init_max_affine_rmse_px = 10.0;
    int yaw_init_required_consistent = 2;
    double yaw_init_max_angle_difference_deg = 10.0;
    int match_candidate_limit = 3;
    int global_match_candidate_limit = 3;
    int min_raw_matches = 12;
    int min_inliers = 8;
    double min_inlier_ratio = 0.25;
    double max_reprojection_rmse_px = 8.0;
    double ransac_reprojection_px = 5.0;
    double min_inlier_coverage = 0.02;
    double map_registration_sigma_m = 2.0;
    double minimum_sigma_m = 2.0;
    // Opt-in conditional resampling envelope at H * principal. It supplements
    // the linearized covariance without changing the position estimate.
    bool principal_resampling_enabled = false;
    int principal_resampling_samples = 64;
    bool principal_model_disagreement_enabled = false;
    // Opt-in joint validity check. Weak support alone is not a rejection;
    // the principal must be substantially outside the hull and H/affine
    // predictions must disagree in metric map coordinates.
    bool principal_extrapolation_gate_enabled = false;
    double principal_extrapolation_gate_min_distance_ratio = 0.25;
    double principal_extrapolation_gate_max_model_disagreement_m = 4.0;
    DplBackendConfig dpl;
};

}  // namespace loose_vpr_matcher
