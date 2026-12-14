#include "loose_vpr_fusion/fusion_pair_scale.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace loose_vpr_fusion
{
namespace
{

struct WeightedValue
{
    double value;
    double weight;
};

double weightedMedian(std::vector<WeightedValue> values)
{
    std::sort(values.begin(), values.end(),
              [](const WeightedValue& lhs, const WeightedValue& rhs) {
                  return lhs.value < rhs.value;
              });
    double total_weight = 0.0;
    for (const WeightedValue& value : values) total_weight += value.weight;
    if (!(total_weight > 0.0) || !std::isfinite(total_weight))
        return std::numeric_limits<double>::quiet_NaN();

    double accumulated_weight = 0.0;
    for (const WeightedValue& value : values)
    {
        accumulated_weight += value.weight;
        if (accumulated_weight >= 0.5 * total_weight) return value.value;
    }
    return values.back().value;
}

}  // namespace

LocalPairScaleEstimate estimateLocalPairScale(
    const Observation& current,
    const std::deque<Observation>& history,
    const PairScaleDiagnosticConfig& config,
    double scale_min,
    double scale_max)
{
    LocalPairScaleEstimate result;
    std::vector<WeightedValue> log_scales;
    log_scales.reserve(std::min(
        history.size(), static_cast<size_t>(config.local_pair_scale_history_size)));
    double minimum_baseline_sigma = std::numeric_limits<double>::infinity();

    for (auto it = history.rbegin(); it != history.rend(); ++it)
    {
        const double vio_delta =
            (current.camera_position_v - it->camera_position_v).norm();
        const Eigen::Vector2d map_displacement =
            current.map_position_en - it->map_position_en;
        const double map_delta = map_displacement.norm();
        if (!std::isfinite(vio_delta) || !std::isfinite(map_delta) ||
            vio_delta < config.local_pair_scale_min_vio_delta_m ||
            map_delta < config.local_pair_scale_min_map_delta_m)
        {
            continue;
        }
        ++result.geometric_pair_count;

        if (!current.matcher_covariance_en.allFinite() ||
            !it->matcher_covariance_en.allFinite())
        {
            ++result.covariance_rejected_count;
            continue;
        }

        const Eigen::Vector2d direction = map_displacement / map_delta;
        const Eigen::Matrix2d displacement_covariance =
            current.matcher_covariance_en + it->matcher_covariance_en;
        const double projected_variance =
            direction.dot(displacement_covariance * direction);
        if (!std::isfinite(projected_variance) || projected_variance <= 0.0)
        {
            ++result.covariance_rejected_count;
            continue;
        }

        const double baseline_sigma = map_delta / std::sqrt(projected_variance);
        if (!std::isfinite(baseline_sigma) ||
            baseline_sigma < config.local_pair_scale_min_baseline_sigma)
        {
            ++result.covariance_rejected_count;
            continue;
        }

        const double scale = map_delta / vio_delta;
        if (!std::isfinite(scale) || scale < scale_min || scale > scale_max)
            continue;

        minimum_baseline_sigma = std::min(minimum_baseline_sigma, baseline_sigma);
        // Delta-method variance of log(map baseline); its inverse is the
        // information weight for this pair's log-scale estimate.
        const double weight = baseline_sigma * baseline_sigma;
        if (!std::isfinite(weight) || weight <= 0.0) continue;
        log_scales.push_back({std::log(scale), weight});
        if (log_scales.size() >=
            static_cast<size_t>(config.local_pair_scale_history_size))
        {
            break;
        }
    }

    result.sample_count = log_scales.size();
    if (!log_scales.empty()) result.minimum_baseline_sigma = minimum_baseline_sigma;
    if (log_scales.size() <
        static_cast<size_t>(config.local_pair_scale_min_samples))
    {
        return result;
    }

    const double median = weightedMedian(log_scales);
    if (!std::isfinite(median)) return result;

    std::vector<double> absolute_deviations;
    absolute_deviations.reserve(log_scales.size());
    for (const WeightedValue& value : log_scales)
        absolute_deviations.push_back(std::abs(value.value - median));
    std::sort(absolute_deviations.begin(), absolute_deviations.end());
    const double log_mad = absolute_deviations[absolute_deviations.size() / 2];
    result.weighted_median_scale = std::exp(median);
    result.log_mad = log_mad;
    result.valid = std::isfinite(log_mad) &&
        log_mad <= config.local_pair_scale_max_log_mad;
    return result;
}

}  // namespace loose_vpr_fusion
