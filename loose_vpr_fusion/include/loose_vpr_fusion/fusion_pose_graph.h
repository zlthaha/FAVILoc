#pragma once

#include "loose_vpr_fusion/fusion_config.h"
#include "loose_vpr_fusion/fusion_types.h"

#include <deque>
#include <limits>
#include <vector>

namespace loose_vpr_fusion
{

inline PoseGraphOptimizationMode routinePoseGraphMode(
    const FusionPoseGraphConfig& config)
{
    if (config.window_scale_optimization_enabled)
        return config.routine_window_scale_optimization_enabled ?
            PoseGraphOptimizationMode::kLocalScale :
            PoseGraphOptimizationMode::kSe2;
    return config.se2_only_graph_enabled ?
        PoseGraphOptimizationMode::kSe2FixedEdges :
        PoseGraphOptimizationMode::kSe2;
}

class FusionPoseGraph
{
public:
    explicit FusionPoseGraph(const FusionConfig& config);

    bool initializeMarginalizationPrior(
        const GraphNode& node, const Alignment& alignment,
        double initial_log_scale_variance,
        MarginalizationPrior* prior) const;

    // Marginalizes the first active state and returns the removed node so the
    // ROS/output layer can append it to the frozen public history.
    bool marginalizeOldest(
        std::deque<GraphNode>* graph_nodes,
        std::vector<AbsoluteConstraint>* absolute_constraints,
        MarginalizationPrior* prior,
        GraphNode* marginalized_node) const;

    bool propagateNode(const GraphNode& previous, const OdomSample& odometry,
                       GraphNode* propagated) const;

    // Inserts an exact-timestamp state between active nodes and preserves
    // every absolute constraint's reference to its original graph state.
    bool insertNode(
        std::deque<GraphNode>* graph_nodes,
        std::vector<AbsoluteConstraint>* absolute_constraints,
        const OdomSample& odometry,
        size_t* inserted_index) const;

    // Installs one validated scale over the still-active part of its evidence
    // interval and snapshots every overwritten scale for a possible rollback.
    bool installScaleInterval(
        std::deque<GraphNode>* graph_nodes,
        const rclcpp::Time& evidence_first_stamp, double log_scale,
        std::vector<TrackingScaleNodeSnapshot>* previous_node_scales,
        rclcpp::Time* active_first_stamp, rclcpp::Time* installed_through_stamp,
        bool* evidence_start_truncated) const;

    // Initializes a validated scale change as a smooth transition from the
    // existing boundary scale to the new terminal estimate. The optimizer
    // subsequently refines this seed under the VIO scale random-walk model.
    bool installScaleTransitionInterval(
        std::deque<GraphNode>* graph_nodes,
        const rclcpp::Time& evidence_first_stamp, double terminal_log_scale,
        std::vector<TrackingScaleNodeSnapshot>* previous_node_scales,
        rclcpp::Time* active_first_stamp, rclcpp::Time* installed_through_stamp,
        bool* evidence_start_truncated) const;

    // Restores surviving committed nodes from their snapshots and assigns the
    // previous scale to nodes propagated after the original transaction.
    bool restoreScaleInterval(
        std::deque<GraphNode>* graph_nodes,
        const std::vector<TrackingScaleNodeSnapshot>& previous_node_scales,
        const rclcpp::Time& active_first_stamp,
        const rclcpp::Time& installed_through_stamp,
        double fallback_log_scale, size_t* restored_snapshot_count,
        size_t* restored_future_count) const;

    bool solve(
        std::deque<GraphNode>* graph_nodes,
        const std::vector<AbsoluteConstraint>& absolute_constraints,
        const MarginalizationPrior& marginalization_prior,
        PoseGraphOptimizationMode optimization_mode,
        double latest_log_scale_prior =
            std::numeric_limits<double>::quiet_NaN(),
        double latest_log_scale_sigma =
            std::numeric_limits<double>::quiet_NaN(),
        const rclcpp::Time& scale_transition_first_stamp = fusionTimeFromSeconds(0),
        double scale_transition_random_walk_per_sqrt_s =
            std::numeric_limits<double>::quiet_NaN(),
        const rclcpp::Time& recovery_active_first_stamp = fusionTimeFromSeconds(0),
        bool initialization_sim2_window = false) const;

    bool trackingSnapshotWithinCommitBudget(
        const std::deque<GraphNode>& current_nodes,
        const PoseGraphOptimizationSnapshot& snapshot,
        double* maximum_translation_change_m,
        double* maximum_yaw_change_deg) const;

    // Merges only timestamp-matched optimized states and propagates live nodes
    // that arrived after the snapshot. Epoch/generation/mode validation remains
    // the responsibility of the caller before this function is invoked.
    bool mergeOptimizedSnapshot(
        const PoseGraphOptimizationSnapshot& snapshot,
        std::deque<GraphNode>* current_nodes) const;

private:
    FusionPoseGraphConfig graph_config_;
    FusionMeasurementConfig measurement_config_;
};

}  // namespace loose_vpr_fusion
