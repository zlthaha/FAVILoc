#pragma once

#include "loose_vpr_fusion/fusion_config.h"
#include "loose_vpr_fusion/fusion_types.h"

#include <deque>

namespace loose_vpr_fusion
{

struct LocalPairScaleEstimate
{
    bool valid = false;
    std::size_t geometric_pair_count = 0;
    std::size_t covariance_rejected_count = 0;
    std::size_t sample_count = 0;
    double weighted_median_scale = std::numeric_limits<double>::quiet_NaN();
    double log_mad = std::numeric_limits<double>::quiet_NaN();
    double minimum_baseline_sigma = std::numeric_limits<double>::quiet_NaN();
};

LocalPairScaleEstimate estimateLocalPairScale(
    const Observation& current,
    const std::deque<Observation>& history,
    const PairScaleDiagnosticConfig& config,
    double scale_min,
    double scale_max);

}  // namespace loose_vpr_fusion
