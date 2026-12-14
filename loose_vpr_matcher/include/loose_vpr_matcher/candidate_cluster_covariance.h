#pragma once

#include "loose_vpr_matcher/match_geometry.h"

#include <opencv2/core.hpp>

#include <cstddef>
#include <limits>
#include <vector>

namespace loose_vpr_matcher
{

struct CandidateClusterSummary
{
    std::size_t valid_candidate_count = 0;
    std::size_t cluster_count = 0;
    std::size_t selected_cluster_size = 0;
    double selected_cluster_spread_m =
        std::numeric_limits<double>::quiet_NaN();
    double nearest_competing_cluster_distance_m =
        std::numeric_limits<double>::quiet_NaN();
    cv::Matx22d added_covariance_enu = cv::Matx22d::zeros();
    double final_sigma_minor_m = std::numeric_limits<double>::quiet_NaN();
    double final_sigma_major_m = std::numeric_limits<double>::quiet_NaN();
};

// Preserve the selected candidate position while adding uncertainty from
// mutually compatible candidates and spatially distinct competing clusters.
bool applyCandidateClusterCovariance(
    const std::vector<CandidateEvaluation>& candidates,
    std::size_t selected_index,
    CandidateEvaluation* selected,
    CandidateClusterSummary* summary);

}  // namespace loose_vpr_matcher
