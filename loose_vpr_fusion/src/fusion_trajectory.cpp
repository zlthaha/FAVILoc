#include "loose_vpr_fusion/fusion_trajectory.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>

namespace loose_vpr_fusion
{

namespace
{
constexpr char kFusionBodyFrame[] = "loose_vpr_body";
}  // namespace

FusionTrajectory::FusionTrajectory(const FusionConfig& config)
    : frame_config_(config.frames), geodesy_config_(config.geodesy),
      output_config_(config.output)
{
}

void FusionTrajectory::fillAlignmentPose(
    geometry_msgs::msg::PoseWithCovariance* pose,
    const Alignment& alignment, bool valid) const
{
    if (!pose) return;
    pose->pose.position.x = alignment.state(0);
    pose->pose.position.y = alignment.state(1);
    pose->pose.position.z = geodesy_config_.vertical_offset_m;
    pose->pose.orientation.z = std::sin(alignment.state(2) / 2.0);
    pose->pose.orientation.w = std::cos(alignment.state(2) / 2.0);
    if (!valid)
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        std::fill(pose->covariance.begin(), pose->covariance.end(), nan);
        return;
    }
    pose->covariance[0] = alignment.covariance(0, 0);
    pose->covariance[1] = alignment.covariance(0, 1);
    pose->covariance[5] = alignment.covariance(0, 2);
    pose->covariance[6] = alignment.covariance(1, 0);
    pose->covariance[7] = alignment.covariance(1, 1);
    pose->covariance[11] = alignment.covariance(1, 2);
    pose->covariance[14] =
        output_config_.vertical_sigma_m * output_config_.vertical_sigma_m;
    pose->covariance[30] = alignment.covariance(2, 0);
    pose->covariance[31] = alignment.covariance(2, 1);
    pose->covariance[35] = alignment.covariance(2, 2);
}

Alignment FusionTrajectory::alignmentFromGlobalPose(
    const OdomSample& odometry,
    const std::array<double, kGraphStateSize>& global_pose,
    const Alignment& global_alignment, bool global_alignment_valid,
    const Alignment& fallback_alignment) const
{
    Alignment alignment =
        global_alignment_valid ? global_alignment : fallback_alignment;
    alignment.state(2) = loose_vpr_common::normalizeAngleRadians(
        global_pose[2] - loose_vpr_common::quaternionYawRadians(odometry.orientation_vb));
    alignment.state.head<2>() =
        Eigen::Vector2d(global_pose[0], global_pose[1]) -
        loose_vpr_common::rotationMatrix2d(alignment.state(2)) * odometry.position_v.head<2>();
    return alignment;
}

Alignment FusionTrajectory::localCorrectionFromGlobalPose(
    const OdomSample& odometry,
    const std::array<double, kGraphStateSize>& global_pose,
    const Alignment& global_alignment,
    bool global_alignment_valid) const
{
    Alignment correction;
    if (!global_alignment_valid) return correction;

    const double base_yaw = loose_vpr_common::normalizeAngleRadians(
        global_alignment.state(2) +
        loose_vpr_common::quaternionYawRadians(odometry.orientation_vb));
    const Eigen::Vector2d base_position =
        loose_vpr_common::rotationMatrix2d(global_alignment.state(2)) *
            odometry.position_v.head<2>() +
        global_alignment.state.head<2>();
    correction.state(2) = loose_vpr_common::normalizeAngleRadians(global_pose[2] - base_yaw);
    correction.state.head<2>() =
        Eigen::Vector2d(global_pose[0], global_pose[1]) -
        loose_vpr_common::rotationMatrix2d(correction.state(2)) * base_position;
    return correction;
}

// Build map pose from optimized XY/yaw and VIO Z/attitude.
geometry_msgs::msg::PoseStamped FusionTrajectory::graphNodePose(
    const GraphNode& node) const
{
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = node.odometry.stamp;
    pose.header.frame_id = frame_config_.map_frame;
    pose.pose.position.x = node.global_pose[0];
    pose.pose.position.y = node.global_pose[1];
    pose.pose.position.z =
        node.odometry.position_v.z() + geodesy_config_.vertical_offset_m;

    const double yaw_correction = loose_vpr_common::normalizeAngleRadians(
        node.global_pose[2] -
        loose_vpr_common::quaternionYawRadians(node.odometry.orientation_vb));
    Eigen::Quaterniond orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(yaw_correction, Eigen::Vector3d::UnitZ())) *
        node.odometry.orientation_vb;
    orientation.normalize();
    pose.pose.orientation.x = orientation.x();
    pose.pose.orientation.y = orientation.y();
    pose.pose.orientation.z = orientation.z();
    pose.pose.orientation.w = orientation.w();
    return pose;
}

void FusionTrajectory::rebuildInternalPath(
    const nav_msgs::msg::Path& frozen_path,
    const std::deque<GraphNode>& graph_nodes,
    nav_msgs::msg::Path* internal_path) const
{
    if (!internal_path) return;
    *internal_path = frozen_path;
    internal_path->header.frame_id = frame_config_.map_frame;
    for (const GraphNode& node : graph_nodes)
        internal_path->poses.push_back(graphNodePose(node));
    while (static_cast<int>(internal_path->poses.size()) >
           output_config_.path_max_poses)
    {
        internal_path->poses.erase(internal_path->poses.begin());
    }
    if (!internal_path->poses.empty())
        internal_path->header.stamp = internal_path->poses.back().header.stamp;
}

nav_msgs::msg::Odometry FusionTrajectory::transformedOdometry(
    const nav_msgs::msg::Odometry& input, const Alignment& alignment,
    double vio_translation_scale, const Eigen::Vector2d& metric_position_en,
    bool metric_position_valid) const
{
    nav_msgs::msg::Odometry output = input;
    output.header.frame_id = frame_config_.map_frame;
    output.child_frame_id = kFusionBodyFrame;

    const double cosine = std::cos(alignment.state(2));
    const double sine = std::sin(alignment.state(2));
    const double x_v = input.pose.pose.position.x;
    const double y_v = input.pose.pose.position.y;
    if (metric_position_valid && metric_position_en.allFinite())
    {
        // Do not reinsert the degenerate VIO scale between graph nodes.
        output.pose.pose.position.x = metric_position_en.x();
        output.pose.pose.position.y = metric_position_en.y();
    }
    else
    {
        output.pose.pose.position.x =
            cosine * x_v - sine * y_v + alignment.state(0);
        output.pose.pose.position.y =
            sine * x_v + cosine * y_v + alignment.state(1);
    }
    output.pose.pose.position.z =
        input.pose.pose.position.z + geodesy_config_.vertical_offset_m;

    Eigen::Quaterniond orientation_vb(
        input.pose.pose.orientation.w, input.pose.pose.orientation.x,
        input.pose.pose.orientation.y, input.pose.pose.orientation.z);
    const Eigen::Quaterniond orientation_mv(
        Eigen::AngleAxisd(alignment.state(2), Eigen::Vector3d::UnitZ()));
    orientation_vb = orientation_mv * orientation_vb;
    orientation_vb.normalize();
    output.pose.pose.orientation.x = orientation_vb.x();
    output.pose.pose.orientation.y = orientation_vb.y();
    output.pose.pose.orientation.z = orientation_vb.z();
    output.pose.pose.orientation.w = orientation_vb.w();

    output.twist.twist.linear.x = vio_translation_scale *
        (cosine * input.twist.twist.linear.x -
         sine * input.twist.twist.linear.y);
    output.twist.twist.linear.y = vio_translation_scale *
        (sine * input.twist.twist.linear.x +
         cosine * input.twist.twist.linear.y);
    output.twist.twist.angular.x =
        cosine * input.twist.twist.angular.x -
        sine * input.twist.twist.angular.y;
    output.twist.twist.angular.y =
        sine * input.twist.twist.angular.x +
        cosine * input.twist.twist.angular.y;

    Eigen::Matrix<double, 6, 6> input_covariance =
        Eigen::Matrix<double, 6, 6>::Zero();
    for (int row = 0; row < 6; ++row)
        for (int column = 0; column < 6; ++column)
            input_covariance(row, column) =
                input.pose.covariance[row * 6 + column];

    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    rotation(0, 0) = cosine;
    rotation(0, 1) = -sine;
    rotation(1, 0) = sine;
    rotation(1, 1) = cosine;
    Eigen::Matrix<double, 6, 6> source_jacobian =
        Eigen::Matrix<double, 6, 6>::Zero();
    source_jacobian.block<3, 3>(0, 0) = rotation;
    source_jacobian.block<3, 3>(3, 3) = rotation;
    Eigen::Matrix<double, 6, 6> covariance =
        source_jacobian * input_covariance * source_jacobian.transpose();
    Eigen::Matrix<double, 6, 3> alignment_jacobian =
        Eigen::Matrix<double, 6, 3>::Zero();
    alignment_jacobian(0, 0) = 1.0;
    alignment_jacobian(1, 1) = 1.0;
    if (!metric_position_valid)
    {
        alignment_jacobian(0, 2) = -sine * x_v - cosine * y_v;
        alignment_jacobian(1, 2) = cosine * x_v - sine * y_v;
    }
    alignment_jacobian(5, 2) = 1.0;
    covariance += alignment_jacobian * alignment.covariance *
        alignment_jacobian.transpose();
    covariance(2, 2) = std::max(
        covariance(2, 2),
        output_config_.vertical_sigma_m * output_config_.vertical_sigma_m);
    for (int row = 0; row < 6; ++row)
        for (int column = 0; column < 6; ++column)
            output.pose.covariance[row * 6 + column] = covariance(row, column);

    Eigen::Matrix<double, 6, 6> input_twist_covariance =
        Eigen::Matrix<double, 6, 6>::Zero();
    for (int row = 0; row < 6; ++row)
        for (int column = 0; column < 6; ++column)
            input_twist_covariance(row, column) =
                input.twist.covariance[row * 6 + column];
    Eigen::Matrix<double, 6, 6> output_twist_covariance;
    Eigen::Matrix<double, 6, 6> twist_jacobian = source_jacobian;
    twist_jacobian.block<2, 2>(0, 0) *= vio_translation_scale;
    output_twist_covariance =
        twist_jacobian * input_twist_covariance * twist_jacobian.transpose();
    for (int row = 0; row < 6; ++row)
        for (int column = 0; column < 6; ++column)
            output.twist.covariance[row * 6 + column] =
                output_twist_covariance(row, column);
    return output;
}

Alignment FusionTrajectory::updateSmoothedOutput(
    const OdomSample& current, const GraphNode& target_node,
    double target_scale, const Alignment& global_alignment,
    bool global_alignment_valid, const Alignment& fallback_alignment,
    double smoothing_time_constant_scale,
    SmoothedOutputState* state) const
{
    if (!state) return fallback_alignment;
    const Eigen::Vector2d target_position(
        target_node.global_pose[0], target_node.global_pose[1]);
    const double target_yaw = target_node.global_pose[2];

    if (!state->valid || current.stamp <= state->source_odometry.stamp)
    {
        state->valid = true;
        state->position_en = target_position;
        state->yaw_rad = target_yaw;
    }
    else
    {
        const OdomSample& previous = state->source_odometry;
        const double previous_vio_yaw =
            loose_vpr_common::quaternionYawRadians(previous.orientation_vb);
        const double current_vio_yaw =
            loose_vpr_common::quaternionYawRadians(current.orientation_vb);
        const Eigen::Vector2d relative_translation =
            loose_vpr_common::rotationMatrix2d(-previous_vio_yaw) *
            (current.position_v - previous.position_v).head<2>();
        Eigen::Vector2d propagated_position = state->position_en;
        if (target_scale > 0.0)
        {
            propagated_position +=
                state->vio_translation_scale *
                loose_vpr_common::rotationMatrix2d(state->yaw_rad) *
                relative_translation;
        }
        const double propagated_yaw = loose_vpr_common::normalizeAngleRadians(
            state->yaw_rad +
            loose_vpr_common::normalizeAngleRadians(current_vio_yaw - previous_vio_yaw));
        const double elapsed = (current.stamp - previous.stamp).seconds();
        const double effective_time_constant_sec =
            output_config_.smoothing_time_constant_sec *
            std::max(1e-3, smoothing_time_constant_scale);
        const double correction_fraction = -std::expm1(
            -elapsed / effective_time_constant_sec);
        state->position_en = propagated_position + correction_fraction *
            (target_position - propagated_position);
        state->yaw_rad = loose_vpr_common::normalizeAngleRadians(
            propagated_yaw + correction_fraction *
                loose_vpr_common::normalizeAngleRadians(target_yaw - propagated_yaw));
    }

    state->source_odometry = current;
    state->vio_translation_scale = target_scale;
    const std::array<double, kGraphStateSize> smoothed_pose{{
        state->position_en.x(), state->position_en.y(), state->yaw_rad,
        std::log(target_scale)}};
    return alignmentFromGlobalPose(
        current, smoothed_pose, global_alignment, global_alignment_valid,
        fallback_alignment);
}

void FusionTrajectory::appendPathPose(
    nav_msgs::msg::Path* path, const nav_msgs::msg::Odometry& odometry) const
{
    if (!path) return;
    if (!path->poses.empty() &&
        path->poses.back().header.stamp == odometry.header.stamp)
    {
        path->poses.back().pose = odometry.pose.pose;
    }
    else
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = odometry.header;
        pose.pose = odometry.pose.pose;
        path->poses.push_back(pose);
    }
    path->header = odometry.header;
    while (static_cast<int>(path->poses.size()) > output_config_.path_max_poses)
        path->poses.erase(path->poses.begin());
}

}  // namespace loose_vpr_fusion
