#pragma once

#include "loose_vpr_fusion/fusion_config.h"
#include "loose_vpr_fusion/fusion_types.h"

#include <geometry_msgs/msg/pose_with_covariance.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

#include <array>
#include <deque>

namespace loose_vpr_fusion
{

// Coordinate conversion and causal trajectory presentation. It contains no
// publishers and does not own the graph or fusion state machine.
class FusionTrajectory
{
public:
    explicit FusionTrajectory(const FusionConfig& config);

    void fillAlignmentPose(
        geometry_msgs::msg::PoseWithCovariance* pose,
        const Alignment& alignment, bool valid) const;

    Alignment alignmentFromGlobalPose(
        const OdomSample& odometry,
        const std::array<double, kGraphStateSize>& global_pose,
        const Alignment& global_alignment, bool global_alignment_valid,
        const Alignment& fallback_alignment) const;

    Alignment localCorrectionFromGlobalPose(
        const OdomSample& odometry,
        const std::array<double, kGraphStateSize>& global_pose,
        const Alignment& global_alignment,
        bool global_alignment_valid) const;

    geometry_msgs::msg::PoseStamped graphNodePose(const GraphNode& node) const;

    void rebuildInternalPath(
        const nav_msgs::msg::Path& frozen_path,
        const std::deque<GraphNode>& graph_nodes,
        nav_msgs::msg::Path* internal_path) const;

    nav_msgs::msg::Odometry transformedOdometry(
        const nav_msgs::msg::Odometry& input, const Alignment& alignment,
        double vio_translation_scale,
        const Eigen::Vector2d& metric_position_en = Eigen::Vector2d::Zero(),
        bool metric_position_valid = false) const;

    Alignment updateSmoothedOutput(
        const OdomSample& current, const GraphNode& target_node,
        double target_scale, const Alignment& global_alignment,
        bool global_alignment_valid, const Alignment& fallback_alignment,
        double smoothing_time_constant_scale,
        SmoothedOutputState* state) const;

    void appendPathPose(
        nav_msgs::msg::Path* path,
        const nav_msgs::msg::Odometry& odometry) const;

private:
    FusionFrameConfig frame_config_;
    FusionGeodesyConfig geodesy_config_;
    FusionOutputConfig output_config_;
};

}  // namespace loose_vpr_fusion
