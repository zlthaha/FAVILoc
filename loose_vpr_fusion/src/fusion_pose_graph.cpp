#include "loose_vpr_fusion/fusion_pose_graph.h"

#include "fusion_pose_graph_factors.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <vpr_loose_msgs/msg/loose_vpr_measurement.hpp>

#include <Eigen/Dense>
#include <ceres/ceres.h>
#include "loose_vpr_fusion/ros2_logging.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <vector>

namespace loose_vpr_fusion
{

FusionPoseGraph::FusionPoseGraph(const FusionConfig& config)
    : graph_config_(config.pose_graph),
      measurement_config_(config.measurement)
{
}

bool FusionPoseGraph::initializeMarginalizationPrior(
    const GraphNode& node, const Alignment& alignment,
    double initial_log_scale_variance,
    MarginalizationPrior* prior) const
{
    if (!prior) return false;
    const double yaw = alignment.state(2);
    const double scale = std::exp(node.global_pose[3]);
    const double x_v = node.odometry.position_v.x();
    const double y_v = node.odometry.position_v.y();
    Eigen::Matrix3d jacobian = Eigen::Matrix3d::Identity();
    // First-node East/North derivatives with respect to alignment yaw.
    jacobian(0, 2) = scale * (-std::sin(yaw) * x_v - std::cos(yaw) * y_v);
    jacobian(1, 2) = scale * (std::cos(yaw) * x_v - std::sin(yaw) * y_v);
    Eigen::Matrix4d covariance = Eigen::Matrix4d::Zero();
    // Propagate alignment covariance to the first node's [E, N, yaw].
    covariance.topLeftCorner<3, 3>() =
        jacobian * alignment.covariance * jacobian.transpose();
    // Set the log-scale covariance to the configured initial uncertainty.
    covariance(3, 3) = std::max(
        initial_log_scale_variance,
        graph_config_.vio_initial_log_scale_sigma *
            graph_config_.vio_initial_log_scale_sigma);
    // Keep scale cross-covariances at zero.
    covariance = 0.5 * (covariance + covariance.transpose());
    // Apply LDLT decomposition to the covariance matrix.
    const Eigen::LDLT<Eigen::Matrix4d> covariance_solver(covariance);
    if (covariance_solver.info() != Eigen::Success ||
        !covariance_solver.isPositive())
    {
        return false;
    }

    prior->valid = true;
    prior->stamp = node.odometry.stamp;
    prior->linearization_point = Eigen::Vector4d(
        node.global_pose[0], node.global_pose[1],
        node.global_pose[2], node.global_pose[3]);
    prior->information = covariance_solver.solve(Eigen::Matrix4d::Identity());
    prior->information =
        0.5 * (prior->information + prior->information.transpose());
    prior->gradient.setZero();
    return prior->information.allFinite();
}

bool FusionPoseGraph::marginalizeOldest(
    std::deque<GraphNode>* graph_nodes,
    std::vector<AbsoluteConstraint>* absolute_constraints,
    MarginalizationPrior* prior, GraphNode* marginalized_node) const
{
    if (!graph_nodes || !absolute_constraints || !prior || !marginalized_node ||
        graph_nodes->size() < 2 || !prior->valid ||
        prior->stamp != graph_nodes->front().odometry.stamp)
    {
        return false;
    }

    const GraphNode& oldest = (*graph_nodes)[0];
    const GraphNode& next = (*graph_nodes)[1];
    const Eigen::Vector4d pose_old(
        oldest.global_pose[0], oldest.global_pose[1],
        oldest.global_pose[2], oldest.global_pose[3]);
    const Eigen::Vector4d pose_next(
        next.global_pose[0], next.global_pose[1],
        next.global_pose[2], next.global_pose[3]);
    Eigen::Matrix<double, 8, 8> hessian =
        Eigen::Matrix<double, 8, 8>::Zero();
    Eigen::Matrix<double, 8, 1> gradient =
        Eigen::Matrix<double, 8, 1>::Zero();

    Eigen::Vector4d prior_delta = pose_old - prior->linearization_point;
    prior_delta(2) = loose_vpr_common::normalizeAngleRadians(prior_delta(2));
    hessian.topLeftCorner<4, 4>() += prior->information;
    gradient.head<4>() += prior->information * prior_delta + prior->gradient;

    const double old_vio_yaw = loose_vpr_common::quaternionYawRadians(oldest.odometry.orientation_vb);
    const double next_vio_yaw = loose_vpr_common::quaternionYawRadians(next.odometry.orientation_vb);
    const Eigen::Vector2d relative_translation = loose_vpr_common::rotationMatrix2d(-old_vio_yaw) *
        (next.odometry.position_v - oldest.odometry.position_v).head<2>();
    const double distance = relative_translation.norm();
    const double translation_sigma =
        graph_config_.vio_relative_translation_sigma_m +
        graph_config_.vio_relative_translation_sigma_per_meter * distance;
    const double yaw_sigma = loose_vpr_common::degreesToRadians(
        graph_config_.vio_relative_yaw_sigma_deg +
        graph_config_.vio_relative_yaw_sigma_per_meter_deg * distance);
    const double delta_time = std::max(
        1e-3, (next.odometry.stamp - oldest.odometry.stamp).seconds());
    const double log_scale_random_walk_sigma =
        (graph_config_.window_scale_optimization_enabled ?
            graph_config_.window_log_scale_random_walk_per_sqrt_s :
            graph_config_.vio_log_scale_random_walk_per_sqrt_s) *
        std::sqrt(delta_time);

    const double delta_x = pose_next(0) - pose_old(0);
    const double delta_y = pose_next(1) - pose_old(1);
    const double cosine = std::cos(pose_old(2));
    const double sine = std::sin(pose_old(2));
    const bool fixed_edge = graph_config_.se2_only_graph_enabled &&
        !graph_config_.window_scale_optimization_enabled &&
        next.incoming_edge_valid;
    const Eigen::Vector2d metric_translation = fixed_edge ?
        next.incoming_translation_m :
        std::exp(pose_old(3)) * relative_translation;
    const double predicted_x = cosine * delta_x + sine * delta_y;
    const double predicted_y = -sine * delta_x + cosine * delta_y;
    const double yaw_error = loose_vpr_common::normalizeAngleRadians(
        pose_next(2) - pose_old(2) -
        loose_vpr_common::normalizeAngleRadians(next_vio_yaw - old_vio_yaw));
    Eigen::Vector4d relative_residual;
    relative_residual <<
        (predicted_x - metric_translation.x()) / translation_sigma,
        (predicted_y - metric_translation.y()) / translation_sigma,
        2.0 * std::sin(0.5 * yaw_error) / yaw_sigma,
        fixed_edge ? 0.0 :
            (pose_next(3) - pose_old(3)) / log_scale_random_walk_sigma;
    Eigen::Matrix<double, 4, 8> relative_jacobian =
        Eigen::Matrix<double, 4, 8>::Zero();
    relative_jacobian(0, 0) = -cosine / translation_sigma;
    relative_jacobian(0, 1) = -sine / translation_sigma;
    relative_jacobian(0, 2) = predicted_y / translation_sigma;
    relative_jacobian(0, 3) = fixed_edge ? 0.0 :
        -std::exp(pose_old(3)) * relative_translation.x() / translation_sigma;
    relative_jacobian(0, 4) = cosine / translation_sigma;
    relative_jacobian(0, 5) = sine / translation_sigma;
    relative_jacobian(1, 0) = sine / translation_sigma;
    relative_jacobian(1, 1) = -cosine / translation_sigma;
    relative_jacobian(1, 2) = -predicted_x / translation_sigma;
    relative_jacobian(1, 3) = fixed_edge ? 0.0 :
        -std::exp(pose_old(3)) * relative_translation.y() / translation_sigma;
    relative_jacobian(1, 4) = -sine / translation_sigma;
    relative_jacobian(1, 5) = cosine / translation_sigma;
    const double yaw_jacobian = std::cos(0.5 * yaw_error) / yaw_sigma;
    relative_jacobian(2, 2) = -yaw_jacobian;
    relative_jacobian(2, 6) = yaw_jacobian;
    if (!fixed_edge)
    {
        relative_jacobian(3, 3) = -1.0 / log_scale_random_walk_sigma;
        relative_jacobian(3, 7) = 1.0 / log_scale_random_walk_sigma;
    }
    hessian += relative_jacobian.transpose() * relative_jacobian;
    gradient += relative_jacobian.transpose() * relative_residual;

    // Only independently validated global constraints are retained in the
    // marginalized prior. Position-predicted factors are forgotten outside
    // the active window so recovery can remove a closed-loop map hypothesis.
    for (const AbsoluteConstraint& constraint : *absolute_constraints)
    {
        if (constraint.node_index != 0 ||
            constraint.candidate_source !=
                vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
        {
            continue;
        }
        const Eigen::LDLT<Eigen::Matrix2d> covariance_solver(
            constraint.covariance_en);
        if (covariance_solver.info() != Eigen::Success ||
            !covariance_solver.isPositive())
        {
            return false;
        }
        const Eigen::Matrix2d information =
            covariance_solver.solve(Eigen::Matrix2d::Identity());
        const Eigen::Vector2d rotated_offset =
            loose_vpr_common::rotationMatrix2d(pose_old(2)) * constraint.camera_offset_body_heading;
        const Eigen::Vector2d residual =
            pose_old.head<2>() + rotated_offset - constraint.map_position_en;
        // Freeze the same first-order robust weight used by the active
        // absolute factor. Otherwise marginalization would restore the full
        // information of an observation already downweighted by the solve.
        ceres::HuberLoss absolute_loss(graph_config_.huber_delta);
        double rho[3];
        absolute_loss.Evaluate(residual.dot(information * residual), rho);
        const Eigen::Matrix2d robust_information = rho[1] * information;
        Eigen::Matrix<double, 2, 4> jacobian;
        jacobian << 1.0, 0.0, -rotated_offset.y(), 0.0,
                    0.0, 1.0,  rotated_offset.x(), 0.0;
        hessian.topLeftCorner<4, 4>() +=
            jacobian.transpose() * robust_information * jacobian;
        gradient.head<4>() +=
            jacobian.transpose() * robust_information * residual;
    }

    hessian = 0.5 * (hessian + hessian.transpose());
    Eigen::Matrix4d marginalized_block = hessian.topLeftCorner<4, 4>();
    marginalized_block.diagonal().array() += 1e-9;
    const Eigen::LDLT<Eigen::Matrix4d> marginalized_solver(marginalized_block);
    if (marginalized_solver.info() != Eigen::Success ||
        !marginalized_solver.isPositive())
    {
        return false;
    }

    const Eigen::Matrix4d cross = hessian.topRightCorner<4, 4>();
    Eigen::Matrix4d next_information =
        hessian.bottomRightCorner<4, 4>() -
        cross.transpose() * marginalized_solver.solve(cross);
    Eigen::Vector4d next_gradient = gradient.tail<4>() -
        cross.transpose() * marginalized_solver.solve(gradient.head<4>());
    next_information = 0.5 *
        (next_information + next_information.transpose());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eigensolver(
        next_information);
    if (eigensolver.info() != Eigen::Success) return false;
    Eigen::Vector4d eigenvalues = eigensolver.eigenvalues();
    Eigen::Vector4d projected_gradient =
        eigensolver.eigenvectors().transpose() * next_gradient;
    for (int index = 0; index < 4; ++index)
    {
        if (eigenvalues(index) < 1e-10)
        {
            eigenvalues(index) = 0.0;
            projected_gradient(index) = 0.0;
        }
    }
    next_information = eigensolver.eigenvectors() *
        eigenvalues.asDiagonal() * eigensolver.eigenvectors().transpose();
    next_gradient = eigensolver.eigenvectors() * projected_gradient;
    if (!next_information.allFinite() || !next_gradient.allFinite()) return false;

    MarginalizationPrior next_prior;
    next_prior.valid = true;
    next_prior.stamp = next.odometry.stamp;
    next_prior.linearization_point = pose_next;
    next_prior.information = next_information;
    next_prior.gradient = next_gradient;

    *marginalized_node = oldest;
    graph_nodes->pop_front();
    for (auto iterator = absolute_constraints->begin();
         iterator != absolute_constraints->end();)
    {
        if (iterator->node_index == 0)
            iterator = absolute_constraints->erase(iterator);
        else
        {
            --iterator->node_index;
            ++iterator;
        }
    }
    *prior = next_prior;
    return true;
}

/*This is a 2D trajectory propagation with scale, as opposed to an EKF, and it does not propagate covariance.
The resulting predictions are subsequently passed to a Ceres-based graph optimization.*/
bool FusionPoseGraph::propagateNode(const GraphNode& previous,
                                    const OdomSample& odometry,
                                    GraphNode* propagated) const
{
    if (!propagated || odometry.stamp <= previous.odometry.stamp) return false;
    const double previous_vio_yaw = loose_vpr_common::quaternionYawRadians(previous.odometry.orientation_vb);
    const double current_vio_yaw = loose_vpr_common::quaternionYawRadians(odometry.orientation_vb);

    const Eigen::Vector2d relative_translation =
        loose_vpr_common::rotationMatrix2d(-previous_vio_yaw) *
        (odometry.position_v - previous.odometry.position_v).head<2>();
    const Eigen::Vector2d global_position(
        previous.global_pose[0], previous.global_pose[1]);
    const double scale = std::exp(previous.global_pose[3]);
    const Eigen::Vector2d propagated_position = global_position +
        scale * loose_vpr_common::rotationMatrix2d(previous.global_pose[2]) * relative_translation;

    propagated->odometry = odometry;
    propagated->global_pose = {{
        propagated_position.x(), propagated_position.y(),
        loose_vpr_common::normalizeAngleRadians(previous.global_pose[2] +
            loose_vpr_common::normalizeAngleRadians(current_vio_yaw - previous_vio_yaw)),
        previous.global_pose[3]}};
    propagated->incoming_translation_m =
        scale * relative_translation;
    propagated->incoming_edge_valid = true;
    propagated->cumulative_distance_m = previous.cumulative_distance_m +
        (graph_config_.window_scale_optimization_enabled ? scale : 1.0) *
            relative_translation.norm();
    return true;
}

bool FusionPoseGraph::insertNode(
    std::deque<GraphNode>* graph_nodes,
    std::vector<AbsoluteConstraint>* absolute_constraints,
    const OdomSample& odometry, size_t* inserted_index) const
{
    if (!graph_nodes || !absolute_constraints || !inserted_index ||
        graph_nodes->empty())
    {
        return false;
    }
    const auto upper = std::lower_bound(
        graph_nodes->begin(), graph_nodes->end(), odometry.stamp,
        [](const GraphNode& node, const rclcpp::Time& stamp) {
            return node.odometry.stamp < stamp;
        });
    if (upper != graph_nodes->end() &&
        upper->odometry.stamp == odometry.stamp)
    {
        *inserted_index =
            static_cast<size_t>(std::distance(graph_nodes->begin(), upper));
        return true;
    }
    if (upper == graph_nodes->begin() || upper == graph_nodes->end())
        return false;

    const size_t index =
        static_cast<size_t>(std::distance(graph_nodes->begin(), upper));
    GraphNode inserted;
    if (!propagateNode((*graph_nodes)[index - 1], odometry, &inserted))
        return false;
    graph_nodes->insert(upper, inserted);
    for (AbsoluteConstraint& constraint : *absolute_constraints)
    {
        if (constraint.node_index >= index) ++constraint.node_index;
    }
    *inserted_index = index;
    return true;
}

bool FusionPoseGraph::installScaleInterval(
    std::deque<GraphNode>* graph_nodes,
    const rclcpp::Time& evidence_first_stamp, double log_scale,
    std::vector<TrackingScaleNodeSnapshot>* previous_node_scales,
    rclcpp::Time* active_first_stamp, rclcpp::Time* installed_through_stamp,
    bool* evidence_start_truncated) const
{
    if (!graph_nodes || graph_nodes->empty() || evidence_first_stamp.nanoseconds() == 0 ||
        !std::isfinite(log_scale) || !previous_node_scales ||
        !active_first_stamp || !installed_through_stamp ||
        !evidence_start_truncated)
    {
        return false;
    }

    auto first = std::lower_bound(
        graph_nodes->begin(), graph_nodes->end(), evidence_first_stamp,
        [](const GraphNode& node, const rclcpp::Time& stamp) {
            return node.odometry.stamp < stamp;
        });
    if (first == graph_nodes->end()) return false;
    // The first active node is the fixed marginalization boundary. Keep its
    // complete state unchanged so the existing prior remains consistent; the
    // interval correction starts with the next outgoing edge.
    if (first == graph_nodes->begin())
    {
        if (graph_nodes->size() < 2) return false;
        ++first;
    }

    previous_node_scales->clear();
    previous_node_scales->reserve(
        static_cast<size_t>(std::distance(first, graph_nodes->end())));
    for (auto node = first; node != graph_nodes->end(); ++node)
    {
        previous_node_scales->push_back(
            {node->odometry.stamp, node->global_pose[3]});
        node->global_pose[3] = log_scale;
    }
    *active_first_stamp = first->odometry.stamp;
    *installed_through_stamp = graph_nodes->back().odometry.stamp;
    *evidence_start_truncated =
        graph_nodes->front().odometry.stamp > evidence_first_stamp;
    return !previous_node_scales->empty();
}

bool FusionPoseGraph::installScaleTransitionInterval(
    std::deque<GraphNode>* graph_nodes,
    const rclcpp::Time& evidence_first_stamp, double terminal_log_scale,
    std::vector<TrackingScaleNodeSnapshot>* previous_node_scales,
    rclcpp::Time* active_first_stamp, rclcpp::Time* installed_through_stamp,
    bool* evidence_start_truncated) const
{
    if (!graph_nodes || graph_nodes->empty() || evidence_first_stamp.nanoseconds() == 0 ||
        !std::isfinite(terminal_log_scale) || !previous_node_scales ||
        !active_first_stamp || !installed_through_stamp ||
        !evidence_start_truncated)
    {
        return false;
    }

    auto first = std::lower_bound(
        graph_nodes->begin(), graph_nodes->end(), evidence_first_stamp,
        [](const GraphNode& node, const rclcpp::Time& stamp) {
            return node.odometry.stamp < stamp;
        });
    if (first == graph_nodes->end()) return false;
    if (first == graph_nodes->begin())
    {
        if (graph_nodes->size() < 2) return false;
        ++first;
    }

    const auto boundary = std::prev(first);
    const double boundary_log_scale = boundary->global_pose[3];
    const double distance_span_m = std::max(
        0.0, graph_nodes->back().cumulative_distance_m -
                 boundary->cumulative_distance_m);
    const double time_span_sec = std::max(
        0.0, (graph_nodes->back().odometry.stamp -
              boundary->odometry.stamp).seconds());

    previous_node_scales->clear();
    previous_node_scales->reserve(
        static_cast<size_t>(std::distance(first, graph_nodes->end())));
    for (auto node = first; node != graph_nodes->end(); ++node)
    {
        previous_node_scales->push_back(
            {node->odometry.stamp, node->global_pose[3]});
        double fraction = 1.0;
        if (distance_span_m > 1e-6)
        {
            fraction = (node->cumulative_distance_m -
                        boundary->cumulative_distance_m) / distance_span_m;
        }
        else if (time_span_sec > 1e-6)
        {
            fraction = (node->odometry.stamp -
                        boundary->odometry.stamp).seconds() / time_span_sec;
        }
        fraction = std::max(0.0, std::min(1.0, fraction));
        node->global_pose[3] = boundary_log_scale +
            fraction * (terminal_log_scale - boundary_log_scale);
    }
    *active_first_stamp = first->odometry.stamp;
    *installed_through_stamp = graph_nodes->back().odometry.stamp;
    *evidence_start_truncated =
        graph_nodes->front().odometry.stamp > evidence_first_stamp;
    return !previous_node_scales->empty();
}

bool FusionPoseGraph::restoreScaleInterval(
    std::deque<GraphNode>* graph_nodes,
    const std::vector<TrackingScaleNodeSnapshot>& previous_node_scales,
    const rclcpp::Time& active_first_stamp,
    const rclcpp::Time& installed_through_stamp,
    double fallback_log_scale, size_t* restored_snapshot_count,
    size_t* restored_future_count) const
{
    if (!graph_nodes || graph_nodes->empty() || previous_node_scales.empty() ||
        active_first_stamp.nanoseconds() == 0 || installed_through_stamp.nanoseconds() == 0 ||
        !std::isfinite(fallback_log_scale) || !restored_snapshot_count ||
        !restored_future_count)
    {
        return false;
    }

    *restored_snapshot_count = 0;
    *restored_future_count = 0;
    size_t snapshot_index = 0;
    for (GraphNode& node : *graph_nodes)
    {
        if (node.odometry.stamp < active_first_stamp) continue;
        while (snapshot_index < previous_node_scales.size() &&
               previous_node_scales[snapshot_index].stamp <
                   node.odometry.stamp)
        {
            ++snapshot_index;
        }
        if (node.odometry.stamp <= installed_through_stamp)
        {
            if (snapshot_index >= previous_node_scales.size() ||
                previous_node_scales[snapshot_index].stamp !=
                    node.odometry.stamp)
            {
                return false;
            }
            node.global_pose[3] =
                previous_node_scales[snapshot_index].log_scale;
            ++snapshot_index;
            ++(*restored_snapshot_count);
        }
        else
        {
            node.global_pose[3] = fallback_log_scale;
            ++(*restored_future_count);
        }
    }
    return *restored_snapshot_count + *restored_future_count > 0;
}

bool FusionPoseGraph::solve(
    std::deque<GraphNode>* graph_nodes,
    const std::vector<AbsoluteConstraint>& absolute_constraints,
    const MarginalizationPrior& marginalization_prior,
    PoseGraphOptimizationMode optimization_mode,
    double latest_log_scale_prior,
    double latest_log_scale_sigma,
    const rclcpp::Time& scale_transition_first_stamp,
    double scale_transition_random_walk_per_sqrt_s,
    const rclcpp::Time& recovery_active_first_stamp,
    bool initialization_sim2_window) const
{
    if (!graph_nodes || graph_nodes->empty() || absolute_constraints.empty())
        return false;
    if (optimization_mode == PoseGraphOptimizationMode::kScaleTransition &&
        scale_transition_first_stamp.nanoseconds() == 0)
    {
        return false;
    }

    ceres::Problem problem;
    bool has_recovery_active_node = recovery_active_first_stamp.nanoseconds() == 0;
    for (GraphNode& node : *graph_nodes)
    {
        problem.AddParameterBlock(node.global_pose.data(), kGraphStateSize);
        // A recovery transaction is supported only by observations from a
        // bounded suffix of the active graph.  Keep the already committed
        // prefix rigid so a large absolute correction cannot be distributed
        // across old relative edges and bend reliable turns in the history.
        if (recovery_active_first_stamp.nanoseconds() != 0 &&
            node.odometry.stamp < recovery_active_first_stamp)
        {
            problem.SetParameterBlockConstant(node.global_pose.data());
            continue;
        }
        has_recovery_active_node = true;
        // Freeze yaw and/or log-scale according to the validated solve mode.
        if (optimization_mode == PoseGraphOptimizationMode::kTranslationOnly)
        {
            problem.SetParameterization(
                node.global_pose.data(),
                new ceres::SubsetParameterization(
                    kGraphStateSize, std::vector<int>{2, 3}));
        }
        else if (optimization_mode == PoseGraphOptimizationMode::kSe2 ||
                 optimization_mode ==
                     PoseGraphOptimizationMode::kSe2FixedEdges)
        {
            problem.SetParameterization(
                node.global_pose.data(),
                new ceres::SubsetParameterization(
                    kGraphStateSize, std::vector<int>{3}));
        }
        else if (optimization_mode ==
                     PoseGraphOptimizationMode::kScaleTransition)
        {
            const bool scale_is_active =
                node.odometry.stamp >= scale_transition_first_stamp;
            problem.SetParameterization(
                node.global_pose.data(),
                new ceres::SubsetParameterization(
                    kGraphStateSize,
                    scale_is_active ? std::vector<int>{2} :
                                      std::vector<int>{2, 3}));
        }
        problem.SetParameterLowerBound(
            node.global_pose.data(), 3,
            std::log(graph_config_.vio_translation_scale_min));
        problem.SetParameterUpperBound(
            node.global_pose.data(), 3,
            std::log(graph_config_.vio_translation_scale_max));
    }
    if (!has_recovery_active_node) return false;

    const bool has_matching_prior = marginalization_prior.valid &&
        marginalization_prior.stamp == graph_nodes->front().odometry.stamp;
    if (has_matching_prior)
    {
        ceres::CostFunction* prior_factor =
            detail::MarginalizationPriorError::Create(marginalization_prior);
        if (!prior_factor) return false;
        problem.AddResidualBlock(
            prior_factor, nullptr, graph_nodes->front().global_pose.data());
    }
    // Fix this window's first state to remove gauge freedom and protect
    // history. During the one-shot bootstrap Sim(2) solve, keep only x/y/yaw
    // fixed so the initial node scale can be estimated from the whole window.
    if (recovery_active_first_stamp.nanoseconds() == 0 &&
        ((optimization_mode == PoseGraphOptimizationMode::kSim2 &&
          initialization_sim2_window) ||
         optimization_mode == PoseGraphOptimizationMode::kLocalScale))
    {
        problem.SetParameterization(
            graph_nodes->front().global_pose.data(),
            new ceres::SubsetParameterization(
                kGraphStateSize, std::vector<int>{0, 1, 2}));
    }
    else
    {
        problem.SetParameterBlockConstant(
            graph_nodes->front().global_pose.data());
    }

    for (size_t index = 0; index + 1 < graph_nodes->size(); ++index)
    {
        const OdomSample& first = (*graph_nodes)[index].odometry;
        const OdomSample& second = (*graph_nodes)[index + 1].odometry;
        const double first_yaw = loose_vpr_common::quaternionYawRadians(first.orientation_vb);
        const double second_yaw = loose_vpr_common::quaternionYawRadians(second.orientation_vb);
        const Eigen::Vector2d relative_translation = loose_vpr_common::rotationMatrix2d(-first_yaw) *
            (second.position_v - first.position_v).head<2>();
        const double distance = relative_translation.norm();
        const double translation_sigma =
            graph_config_.vio_relative_translation_sigma_m +
            graph_config_.vio_relative_translation_sigma_per_meter * distance;
        const double yaw_sigma = loose_vpr_common::degreesToRadians(
            graph_config_.vio_relative_yaw_sigma_deg +
            graph_config_.vio_relative_yaw_sigma_per_meter_deg * distance);
        const double delta_time = std::max(
            1e-3, (second.stamp - first.stamp).seconds());
        double log_scale_random_walk_rate =
            graph_config_.window_scale_optimization_enabled ?
                graph_config_.window_log_scale_random_walk_per_sqrt_s :
                graph_config_.vio_log_scale_random_walk_per_sqrt_s;
        if (optimization_mode == PoseGraphOptimizationMode::kScaleTransition &&
            std::isfinite(scale_transition_random_walk_per_sqrt_s) &&
            scale_transition_random_walk_per_sqrt_s > 0.0)
        {
            log_scale_random_walk_rate = std::max(
                log_scale_random_walk_rate,
                scale_transition_random_walk_per_sqrt_s);
        }
        const double log_scale_random_walk_sigma =
            log_scale_random_walk_rate * std::sqrt(delta_time);
        if (optimization_mode == PoseGraphOptimizationMode::kSe2FixedEdges &&
            (*graph_nodes)[index + 1].incoming_edge_valid)
        {
            problem.AddResidualBlock(
                detail::RelativePose2dFixedEdgeError::Create(
                    (*graph_nodes)[index + 1].incoming_translation_m,
                    loose_vpr_common::normalizeAngleRadians(second_yaw - first_yaw),
                    translation_sigma, yaw_sigma),
                nullptr, (*graph_nodes)[index].global_pose.data(),
                (*graph_nodes)[index + 1].global_pose.data());
        }
        else
        {
            problem.AddResidualBlock(
                detail::RelativePoseAndScale2dError::Create(
                    relative_translation,
                    loose_vpr_common::normalizeAngleRadians(second_yaw - first_yaw),
                    translation_sigma, yaw_sigma,
                    log_scale_random_walk_sigma),
                nullptr, (*graph_nodes)[index].global_pose.data(),
                (*graph_nodes)[index + 1].global_pose.data());
        }
    }

    for (const AbsoluteConstraint& constraint : absolute_constraints)
    {
        if (constraint.node_index >= graph_nodes->size()) continue;
        // Retrieval source describes candidate generation, not measurement
        // correctness. Apply the same existing robust loss to every absolute
        // position factor, including retained global-retrieval observations.
        ceres::LossFunction* loss =
            new ceres::HuberLoss(graph_config_.huber_delta);
        problem.AddResidualBlock(
            detail::AbsoluteCameraPositionError::Create(
                constraint.camera_offset_body_heading,
                constraint.map_position_en, constraint.covariance_en),
            loss, (*graph_nodes)[constraint.node_index].global_pose.data());
    }

    // A recovery Sim(2) has passed independent multi-frame validation. Keep
    // its newest scale estimate from drifting to another local optimum.
    if ((optimization_mode == PoseGraphOptimizationMode::kSim2 ||
         optimization_mode == PoseGraphOptimizationMode::kLocalScale ||
         optimization_mode == PoseGraphOptimizationMode::kScaleTransition) &&
        std::isfinite(latest_log_scale_prior) &&
        std::isfinite(latest_log_scale_sigma) &&
        latest_log_scale_sigma > 0.0)
    {
        problem.AddResidualBlock(
            detail::LogScalePriorError::Create(
                latest_log_scale_prior, latest_log_scale_sigma),
            nullptr, graph_nodes->back().global_pose.data());
    }

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    options.max_num_iterations = graph_config_.max_iterations;
    options.max_solver_time_in_seconds = graph_config_.max_solver_time_sec;
    options.num_threads = 1;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (!summary.IsSolutionUsable())
    {
        FUSION_WARN("[LooseVprFusion] %s pose graph solve failed: %s",
                 poseGraphOptimizationModeName(optimization_mode),
                 summary.BriefReport().c_str());
        return false;
    }
    for (GraphNode& node : *graph_nodes)
    {
        node.global_pose[2] = loose_vpr_common::normalizeAngleRadians(node.global_pose[2]);
        node.global_pose[3] = std::max(
            std::log(graph_config_.vio_translation_scale_min),
            std::min(std::log(graph_config_.vio_translation_scale_max),
                     node.global_pose[3]));
    }
    return true;
}

bool FusionPoseGraph::trackingSnapshotWithinCommitBudget(
    const std::deque<GraphNode>& current_nodes,
    const PoseGraphOptimizationSnapshot& snapshot,
    double* maximum_translation_change_m,
    double* maximum_yaw_change_deg) const
{
    if (!maximum_translation_change_m || !maximum_yaw_change_deg) return false;
    *maximum_translation_change_m = 0.0;
    *maximum_yaw_change_deg = 0.0;
    size_t current_index = 0;
    size_t snapshot_index = 0;
    size_t matched_count = 0;
    while (current_index < current_nodes.size() &&
           snapshot_index < snapshot.graph_nodes.size())
    {
        const rclcpp::Time& current_stamp =
            current_nodes[current_index].odometry.stamp;
        const rclcpp::Time& snapshot_stamp =
            snapshot.graph_nodes[snapshot_index].odometry.stamp;
        if (current_stamp == snapshot_stamp)
        {
            const Eigen::Vector2d current_position(
                current_nodes[current_index].global_pose[0],
                current_nodes[current_index].global_pose[1]);
            const Eigen::Vector2d optimized_position(
                snapshot.graph_nodes[snapshot_index].global_pose[0],
                snapshot.graph_nodes[snapshot_index].global_pose[1]);
            *maximum_translation_change_m = std::max(
                *maximum_translation_change_m,
                (optimized_position - current_position).norm());
            *maximum_yaw_change_deg = std::max(
                *maximum_yaw_change_deg,
                std::abs(loose_vpr_common::normalizeAngleRadians(
                    snapshot.graph_nodes[snapshot_index].global_pose[2] -
                    current_nodes[current_index].global_pose[2])) *
                    180.0 / loose_vpr_common::kPi);
            ++matched_count;
            ++current_index;
            ++snapshot_index;
        }
        else if (current_stamp < snapshot_stamp)
            ++current_index;
        else
            ++snapshot_index;
    }
    if (matched_count == 0) return true;

    // A correction outside the commit budgets requires independent global
    // validation. The optional translation override does not alter noise or
    // observation gates; zero retains the historical noise-derived budget.
    const double translation_limit_m =
        graph_config_.tracking_commit_max_translation_m > 0.0
            ? graph_config_.tracking_commit_max_translation_m
            : std::max(3.0, measurement_config_.minimum_sigma_m);
    const double yaw_limit_deg =
        std::max(3.0, 6.0 * graph_config_.vio_relative_yaw_sigma_deg);
    return *maximum_translation_change_m <= translation_limit_m &&
           *maximum_yaw_change_deg <= yaw_limit_deg;
}

bool FusionPoseGraph::mergeOptimizedSnapshot(
    const PoseGraphOptimizationSnapshot& snapshot,
    std::deque<GraphNode>* current_nodes) const
{
    if (!current_nodes || current_nodes->empty() || snapshot.graph_nodes.empty() ||
        snapshot.graph_nodes.front().odometry.stamp !=
            current_nodes->front().odometry.stamp)
    {
        return false;
    }

    size_t current_index = 0;
    size_t snapshot_index = 0;
    size_t last_matched_index = current_nodes->size();
    while (current_index < current_nodes->size() &&
           snapshot_index < snapshot.graph_nodes.size())
    {
        const rclcpp::Time& current_stamp =
            (*current_nodes)[current_index].odometry.stamp;
        const rclcpp::Time& snapshot_stamp =
            snapshot.graph_nodes[snapshot_index].odometry.stamp;
        if (current_stamp == snapshot_stamp)
        {
            // Keep the live window's first common state as the commit anchor.
            if (current_index != 0)
            {
                (*current_nodes)[current_index].global_pose =
                    snapshot.graph_nodes[snapshot_index].global_pose;
            }
            else if (snapshot.optimization_mode ==
                     PoseGraphOptimizationMode::kLocalScale)
            {
                // The boundary pose protects frozen history; its outgoing
                // scale is still an active variable and must be committed.
                (*current_nodes)[current_index].global_pose[3] =
                    snapshot.graph_nodes[snapshot_index].global_pose[3];
            }
            last_matched_index = current_index;
            ++current_index;
            ++snapshot_index;
        }
        else if (current_stamp < snapshot_stamp)
            ++current_index;
        else
            ++snapshot_index;
    }
    if (last_matched_index == current_nodes->size()) return false;

    // VIO states may arrive while Ceres solves the snapshot. Propagate this
    // live suffix from the newest optimized timestamp-matched state.
    for (size_t index = last_matched_index + 1;
         index < current_nodes->size(); ++index)
    {
        const GraphNode& previous = (*current_nodes)[index - 1];
        GraphNode propagated;
        if (!propagateNode(previous, (*current_nodes)[index].odometry,
                           &propagated))
        {
            return false;
        }
        (*current_nodes)[index].global_pose = propagated.global_pose;
    }
    return true;
}

}  // namespace loose_vpr_fusion
