#pragma once

#include "loose_vpr_fusion/fusion_config.h"
#include "loose_vpr_fusion/fusion_types.h"

#include <deque>
#include <vector>

namespace loose_vpr_fusion
{

// Pure long-baseline observation-set estimator. The ROS/state-machine layer
// owns sample admission and decides when a valid solution may lock G_EV.
class FusionBootstrapEstimator
{
public:
    explicit FusionBootstrapEstimator(const FusionConfig& config);

    size_t uniqueTileCount(
        const std::deque<Observation>& observations,
        const std::vector<size_t>* indices = nullptr) const;

    double baseline(
        const std::deque<Observation>& observations,
        const std::vector<size_t>& indices) const;

    // Metric baseline measured directly in the VPR/map frame.
    double mapBaseline(
        const std::deque<Observation>& observations,
        const std::vector<size_t>& indices) const;

    // Conservative metric baseline for a Sim(2) hypothesis. The map and
    // scaled-VIO baselines must agree; taking the minimum prevents either
    // side from satisfying the gate by itself when the scale fit is poor.
    double hybridBaseline(
        const std::deque<Observation>& observations,
        const std::vector<size_t>& indices,
        double scale) const;

    std::vector<size_t> inliers(
        const std::deque<Observation>& observations,
        const Eigen::Vector4d& state, double* rmse_m) const;

    BootstrapSolution solve(
        const std::deque<Observation>& observations,
        bool allow_scale,
        size_t minimum_unique_tiles_override = 0) const;

    bool applyLogScalePrior(
        const std::deque<Observation>& observations,
        double prior_log_scale, double prior_log_scale_variance,
        BootstrapSolution* solution) const;

    bool independentScaleEstimatesConsistent(
        const BootstrapSolution& first,
        const BootstrapSolution& second) const;

    bool scaleDifferenceFitsGeometryBudget(
        double first_scale, double second_scale,
        double baseline_m) const;

    bool independentScaleEvidenceSupportsRollback(
        const BootstrapSolution& evidence,
        double previous_scale, double committed_scale) const;

    std::deque<Observation> recentObservableInlierSubset(
        const std::deque<Observation>& observations,
        const std::vector<size_t>& inliers,
        double required_baseline_m,
        size_t minimum_unique_tiles_override = 0) const;

    // Fit the newest observable inlier suffix for a recovery proposal. Keep
    // the rolling input unchanged on failure; the newest sample must remain
    // an inlier. Independent held-out validation is still owned by runtime.
    BootstrapSolution solveRecentObservableProposal(
        std::deque<Observation>* observations,
        size_t minimum_unique_tiles_override = 0) const;

    double pathLength(
        const std::deque<Observation>& observations) const;

    std::deque<Observation> recentPathLimitedSubset(
        const std::deque<Observation>& observations,
        double maximum_path_length_m) const;

private:
    bool refine(
        const std::deque<Observation>& observations,
        const std::vector<size_t>& inliers, bool allow_scale,
        Alignment* alignment, double* estimated_scale,
        double* log_scale_variance) const;

    FusionBootstrapConfig bootstrap_config_;
};

}  // namespace loose_vpr_fusion
