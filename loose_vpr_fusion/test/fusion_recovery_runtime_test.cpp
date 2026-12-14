#include "../src/loose_vpr_fusion.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>
#include <unistd.h>

namespace loose_vpr_fusion
{

// The peer exposes deterministic runtime transactions without changing the
// production ROS interface or bypassing construction of its algorithm objects.
class LooseVprFusionRuntimeTestPeer
{
public:
    struct Snapshot
    {
        std::deque<GraphNode> nodes;
        std::vector<AbsoluteConstraint> constraints;
        Alignment alignment;
        Alignment global_alignment;
        nav_msgs::msg::Path internal_path;
        nav_msgs::msg::Path frozen_path;
        SmoothedOutputState smoothed;
        bool propagation_valid;
        double propagation_log_scale;
        double propagation_variance;
        rclcpp::Time propagation_stamp{0, 0, RCL_ROS_TIME};
        uint64_t propagation_query_id;
        uint64_t generation;
        bool optimization_requested;
        bool global_recovery;
        bool scale_recovery;
        Eigen::Vector2d predictor_position;
        rclcpp::Time predictor_stamp{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_measurement_stamp{0, 0, RCL_ROS_TIME};
        MarginalizationPrior marginalization_prior;
        RecoverySearchReference recovery_search_reference;
        bool global_probe;
        bool health_monitor_armed;
        size_t healthy_count;
        size_t suspicious_count;
        rclcpp::Time last_absolute_constraint_stamp{0, 0, RCL_ROS_TIME};
        double last_absolute_constraint_distance;
        uint32_t accepted_count;
        TemporalConsistencyReference temporal_reference;
    };

    static void stopWorkers(LooseVprFusion* fusion)
    {
        fusion->work_timer_.reset();
        {
            std::lock_guard<std::mutex> lock(fusion->mutex_);
            fusion->optimization_shutdown_ = true;
            fusion->optimization_requested_ = false;
        }
        fusion->optimization_condition_.notify_all();
        if (fusion->optimization_thread_.joinable())
            fusion->optimization_thread_.join();
    }

    static std::vector<double> seedGraph(LooseVprFusion* fusion)
    {
        fusion->graph_nodes_.clear();
        fusion->absolute_constraints_.clear();
        fusion->window_recovery_candidates_.clear();
        fusion->marginalization_prior_ = MarginalizationPrior();
        fusion->frozen_boundary_node_valid_ = false;
        std::vector<double> truth;
        double true_x = 0.0;
        for (size_t index = 0; index < 24; ++index)
        {
            truth.push_back(true_x);
            GraphNode node;
            node.odometry.stamp = fusionTimeFromSeconds(100.0 + index);
            node.odometry.position_v = Eigen::Vector3d(10.0 * index, 0.0, 0.0);
            node.odometry.orientation_vb = Eigen::Quaterniond::Identity();
            node.global_pose = {{10.0 * index, 0.0, 0.0, 0.0}};
            node.cumulative_distance_m = 10.0 * index;
            fusion->graph_nodes_.push_back(node);
            const double outgoing_scale = index < 8 ? 0.8 + 0.05 * index : 1.2;
            true_x += 10.0 * outgoing_scale;
        }
        for (size_t index : std::vector<size_t>{0, 2, 4, 6, 8})
            addHistoryFactor(fusion, observation(fusion, truth, index),
                index == 2 ?
                    vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION :
                    vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL);
        fusion->initialized_ = true;
        fusion->global_alignment_valid_ = true;
        fusion->global_alignment_.state << 2.0, -1.0, 0.0;
        fusion->alignment_.state << 3.0, -2.0, 0.0;
        fusion->global_recovery_required_ = true;
        fusion->recovery_scale_required_ = true;
        fusion->local_propagation_scale_valid_ = true;
        fusion->local_propagation_log_scale_ = 0.0;
        fusion->local_propagation_log_scale_variance_ = 0.04;
        fusion->local_propagation_scale_stamp_ = fusionTimeFromSeconds(99.0);
        fusion->local_propagation_scale_query_id_ = 99;
        fusion->metric_predictor_last_absolute_position_en_ = Eigen::Vector2d(7.0, -4.0);
        fusion->metric_predictor_last_absolute_stamp_ = fusionTimeFromSeconds(98.0);
        fusion->last_measurement_stamp_ = fusionTimeFromSeconds(97.0);
        fusion->pose_graph_generation_ = 17;
        fusion->smoothed_output_state_.valid = true;
        fusion->smoothed_output_state_.position_en = Eigen::Vector2d(9.0, -2.0);
        fusion->frozen_path_.poses.resize(1);
        fusion->frozen_path_.poses.front().pose.position.x = -10.0;
        fusion->rebuildInternalPathLocked();
        return truth;
    }

    static Observation observation(
        const LooseVprFusion* fusion, const std::vector<double>& truth,
        size_t index, double error_x = 0.0)
    {
        Observation result;
        result.stamp = fusion->graph_nodes_[index].odometry.stamp;
        result.odometry_stamp = result.stamp;
        result.query_id = 1000 + index;
        result.tile_id = "tile_" + std::to_string(index / 4);
        result.camera_position_v =
            fusion->graph_nodes_[index].odometry.position_v.head<2>();
        result.map_position_en = Eigen::Vector2d(truth[index] + error_x, 0.0);
        result.camera_offset_body_heading.setZero();
        result.covariance_en = 0.25 * Eigen::Matrix2d::Identity();
        result.matcher_covariance_en = result.covariance_en;
        return result;
    }

    static void addHistoryFactor(
        LooseVprFusion* fusion, const Observation& observation,
        uint8_t source = vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
    {
        size_t node_index = 0;
        ASSERT_TRUE(fusion->findGraphNodeLocked(observation.stamp, &node_index));
        fusion->absolute_constraints_.push_back({node_index, observation.query_id,
            observation.tile_id, source, ObservationRole::kInstantVpr,
            observation.camera_offset_body_heading, observation.map_position_en,
            observation.covariance_en});
    }

    static void retainCandidates(
        LooseVprFusion* fusion, const std::vector<double>& truth,
        size_t first = 8, double held_out_error = 0.0,
        uint8_t source = vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL)
    {
        for (size_t index = first; index < truth.size(); ++index)
        {
            const Observation sample = observation(
                fusion, truth, index, index >= 16 ? held_out_error : 0.0);
            ASSERT_TRUE(fusion->retainWindowRecoveryCandidateLocked(sample,
                source, sample.covariance_en));
        }
    }

    static bool recover(LooseVprFusion* fusion, const Observation& current,
                        std::string* detail)
    {
        Alignment result;
        return fusion->tryConsistentRelocalizationLocked(current, &result, detail);
    }

    static void retainHighCovarianceTrainingOutlier(
        LooseVprFusion* fusion, const std::vector<double>& truth,
        double held_out_error = 0.0)
    {
        for (size_t index = 8; index < truth.size(); ++index)
        {
            Observation sample = observation(fusion, truth, index,
                index == 15 ? 30.0 : (index >= 16 ? held_out_error : 0.0));
            if (index >= 9 && index < 16)
                sample.covariance_en = 100.0 * Eigen::Matrix2d::Identity();
            ASSERT_TRUE(fusion->retainWindowRecoveryCandidateLocked(sample,
                vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
                sample.covariance_en));
        }
    }

    static double unrefinedTrainingHeldOutRmse(
        const LooseVprFusion& fusion, const std::vector<double>& truth)
    {
        std::deque<GraphNode> copy = fusion.graph_nodes_;
        std::vector<AbsoluteConstraint> constraints = fusion.absolute_constraints_;
        for (const auto& candidate : fusion.window_recovery_candidates_)
        {
            size_t index = 0;
            if (!fusion.findGraphNodeLocked(candidate.observation.stamp, &index) ||
                index >= 16) continue;
            const bool exists = std::any_of(constraints.begin(), constraints.end(),
                [&candidate](const AbsoluteConstraint& factor) {
                    return factor.query_id == candidate.observation.query_id;
                });
            if (!exists)
                constraints.push_back({index, candidate.observation.query_id,
                    candidate.observation.tile_id, candidate.candidate_source,
                    ObservationRole::kRecovery,
                    candidate.observation.camera_offset_body_heading,
                    candidate.observation.map_position_en,
                    candidate.observation.covariance_en});
        }
        if (!fusion.pose_graph_.solve(&copy, constraints,
                fusion.marginalization_prior_, PoseGraphOptimizationMode::kLocalScale))
            return std::numeric_limits<double>::infinity();
        double squared_error = 0.0;
        for (size_t index = 16; index < truth.size(); ++index)
            squared_error += std::pow(copy[index].global_pose[0] - truth[index], 2.0) +
                std::pow(copy[index].global_pose[1], 2.0);
        return std::sqrt(squared_error / (truth.size() - 16));
    }

    static void setRecoveryAuditDestination(
        LooseVprFusion* fusion, const std::string& destination)
    {
        fusion->config_.output.diagnostics_file = destination;
    }

    static void prepareNominalTracking(LooseVprFusion* fusion)
    {
        fusion->have_epoch_ = true;
        fusion->vio_epoch_ = 7;
        fusion->global_recovery_required_ = false;
        fusion->recovery_scale_required_ = false;
        // Report the map origin as the camera position below. Its innovation
        // against this already committed graph node is exactly nine metres.
        fusion->graph_nodes_.back().global_pose[0] = -9.0;
        fusion->graph_nodes_.back().global_pose[1] = 0.0;
        fusion->rebuildInternalPathLocked();
    }

    static void prepareQuarantinedPrediction(
        LooseVprFusion* fusion, bool probe, bool window_scale = true)
    {
        prepareNominalTracking(fusion);
        fusion->config_.pose_graph.window_scale_optimization_enabled = window_scale;
        fusion->global_alignment_.state.setZero();
        for (size_t index = 0; index < fusion->graph_nodes_.size(); ++index)
            fusion->graph_nodes_[index].global_pose =
                {{10.0 * index - 330.0, 0.0, 0.0, 0.0}};
        fusion->global_recovery_required_ = !probe;
        fusion->global_probe_active_ = probe;
        fusion->optimization_requested_ = false;
        fusion->optimization_request_nonlocal_commit_validated_ = false;
        fusion->last_absolute_constraint_stamp_ = fusionTimeFromSeconds(121.0);
        fusion->last_absolute_constraint_distance_m_ = 210.0;
        auto& reference = fusion->temporal_consistency_reference_;
        reference.valid = true;
        reference.observation.stamp = fusionTimeFromSeconds(122.0);
        reference.observation.query_id = 8999;
        reference.observation.camera_position_v = Eigen::Vector2d(220.0, 0.0);
        reference.observation.map_position_en = Eigen::Vector2d(-10.0, 0.0);
        reference.effective_covariance_en = 26.0 * Eigen::Matrix2d::Identity();
        reference.vio_translation_scale = 1.0;
        fusion->rebuildInternalPathLocked();
    }

    static bool predictionHasConsistentRelativeMotion(const LooseVprFusion& fusion)
    {
        Observation sample;
        sample.stamp = fusionTimeFromSeconds(123.0);
        sample.camera_position_v = Eigen::Vector2d(230.0, 0.0);
        sample.map_position_en.setZero();
        return fusion.measurement_adapter_.evaluateTemporalConsistency(
            fusion.temporal_consistency_reference_, sample,
            26.0 * Eigen::Matrix2d::Identity(), 0.0, 1.0).consistent;
    }

    static PoseGraphOptimizationSnapshot ordinarySnapshot(const LooseVprFusion& fusion)
    {
        PoseGraphOptimizationSnapshot result;
        result.graph_nodes = fusion.graph_nodes_;
        result.absolute_constraints = fusion.absolute_constraints_;
        result.marginalization_prior = fusion.marginalization_prior_;
        result.optimization_mode = fusion.routine_pose_graph_optimization_mode_;
        result.graph_generation = fusion.pose_graph_generation_;
        result.vio_epoch = fusion.vio_epoch_;
        result.nonlocal_commit_validated = true;
        result.graph_nodes.back().global_pose[0] += 100.0;
        return result;
    }

    static bool commitOrdinarySnapshot(
        LooseVprFusion* fusion, const PoseGraphOptimizationSnapshot& snapshot)
    {
        return fusion->commitOptimizedSnapshotLocked(snapshot);
    }

    static void requestOrdinarySnapshot(LooseVprFusion* fusion)
    {
        fusion->requestPoseGraphOptimizationLocked(
            fusionTimeFromSeconds(123.0), 9000, "delayed_prediction", true);
    }

    static bool optimizationHasNonlocalAuthorization(const LooseVprFusion& fusion)
    {
        return fusion.optimization_request_nonlocal_commit_validated_;
    }

    static void seedPendingOptimization(LooseVprFusion* fusion)
    {
        fusion->optimization_requested_ = true;
        fusion->optimization_request_nonlocal_commit_validated_ = true;
    }

    static bool startProbe(LooseVprFusion* fusion)
    {
        return fusion->startGlobalProbeLocked(fusionTimeFromSeconds(123.0));
    }

    static void cancelProbe(LooseVprFusion* fusion)
    {
        fusion->cancelGlobalProbeLocked(fusionTimeFromSeconds(124.0), "runtime test cancellation");
    }

    static void prepareScaleConfirmationTracking(LooseVprFusion* fusion)
    {
        prepareNominalTracking(fusion);
        fusion->config_.pose_graph.window_scale_optimization_enabled = false;
        fusion->routine_pose_graph_optimization_mode_ =
            PoseGraphOptimizationMode::kSe2;
        fusion->tracking_scale_global_anchor_valid_ = true;
        fusion->tracking_scale_global_anchor_scale_ = 1.0;
        for (GraphNode& node : fusion->graph_nodes_)
            node.global_pose = {{node.odometry.position_v.x(),
                                 node.odometry.position_v.y(), 0.0, 0.0}};
        fusion->rebuildInternalPathLocked();
    }

    static bool stageScaleConfirmationProbe(LooseVprFusion* fusion)
    {
        BootstrapSolution solution;
        solution.valid = true;
        solution.scale = 1.0;
        solution.raw_scale = 1.0;
        solution.alignment.state.setZero();
        std::deque<Observation> evidence;
        for (size_t index = 0; index < fusion->graph_nodes_.size(); ++index)
        {
            Observation sample;
            sample.stamp = fusion->graph_nodes_[index].odometry.stamp;
            sample.query_id = 7000 + index;
            sample.tile_id = "scale_confirmation_" + std::to_string(index);
            sample.camera_position_v =
                fusion->graph_nodes_[index].odometry.position_v.head<2>();
            sample.map_position_en = sample.camera_position_v;
            sample.camera_offset_body_heading.setZero();
            sample.covariance_en = 0.25 * Eigen::Matrix2d::Identity();
            evidence.push_back(sample);
            solution.inliers.push_back(index);
        }
        std::string detail;
        return fusion->stageTrackingScaleGlobalConfirmationLocked(
            solution, evidence, 1.0, 1.0, evidence.back(), &detail);
    }

    static bool hasScaleConfirmation(const LooseVprFusion& fusion)
    {
        return fusion.tracking_scale_global_confirmation_active_ &&
            fusion.pending_tracking_scale_confirmation_.valid;
    }

    static TrackingScaleConfirmationResult confirmAmbiguousGlobalObservation(
        LooseVprFusion* fusion)
    {
        const size_t index = fusion->graph_nodes_.size() - 1;
        Observation sample;
        sample.stamp = fusion->graph_nodes_[index].odometry.stamp;
        sample.query_id = 8000;
        sample.tile_id = "independent_confirmation";
        sample.camera_position_v =
            fusion->graph_nodes_[index].odometry.position_v.head<2>();
        sample.map_position_en = sample.camera_position_v;
        sample.camera_offset_body_heading.setZero();
        sample.covariance_en = 0.25 * Eigen::Matrix2d::Identity();
        std::string detail;
        return fusion->updateTrackingScaleGlobalConfirmationLocked(
            sample, sample.map_position_en, index, &detail);
    }

    static void processNineMetreInnovation(LooseVprFusion* fusion, uint8_t source)
    {
        const OdomSample& odometry = fusion->graph_nodes_.back().odometry;
        vpr_loose_msgs::msg::LooseVprMeasurement measurement;
        measurement.header.stamp = odometry.stamp;
        measurement.header.frame_id = "camera";
        measurement.contract_version = measurement.CONTRACT_VERSION;
        measurement.vio_epoch = fusion->vio_epoch_;
        measurement.query_id = 9000;
        measurement.tile_id = "tracking_gate_scope";
        measurement.status = measurement.STATUS_VALID;
        measurement.candidate_source = source;
        measurement.fused_prediction_valid = source ==
            measurement.SOURCE_FUSED_POSITION_PREDICTION;
        measurement.predicted_tile_id = measurement.tile_id;
        measurement.fused_prediction_east_m = -9.0;
        measurement.predicted_tile_distance_m = 9.0;
        measurement.extrinsic_valid = true;
        measurement.extrinsic_stamp = measurement.header.stamp;
        measurement.body_to_camera.rotation.w = 1.0;
        measurement.longitude_deg = fusion->config_.geodesy.origin_longitude_deg;
        measurement.latitude_deg = fusion->config_.geodesy.origin_latitude_deg;
        measurement.horizontal_covariance_enu = {{1.0, 0.0, 0.0, 1.0}};
        measurement.covariance_type = measurement.COVARIANCE_APPROXIMATED;
        measurement.raw_match_count = 100;
        measurement.inlier_count = 64;
        measurement.inlier_ratio = 0.64;
        measurement.reprojection_rmse_px = 1.0;
        measurement.inlier_coverage = 0.5;
        ASSERT_TRUE(fusion->measurement_adapter_.validPositionMeasurement(measurement));

        OdometryAssociation association;
        association.sample = odometry;
        association.mode = OdometryAssociationMode::kExact;
        association.exposure_stamp = measurement.header.stamp;
        association.target_stamp = measurement.header.stamp;
        Alignment result;
        // Ordinary acceptance queues a graph solve and therefore returns
        // false; inspect the resulting factors and counters instead.
        fusion->processMeasurement(measurement, association, 0, &result);
    }

    static uint32_t acceptedCount(const LooseVprFusion& fusion)
    {
        return fusion.accepted_measurement_count_;
    }

    static void setRecoverySearchReference(
        LooseVprFusion* fusion, const Observation& observation,
        const GraphNode& node, bool independently_validated = false)
    {
        fusion->updateRecoverySearchReferenceLocked(
            observation, node, independently_validated);
    }

    static void setRawSearchOdometry(LooseVprFusion* fusion,
                                      const OdomSample& current)
    {
        fusion->odometry_history_.clear();
        fusion->odometry_history_.push_back(current);
    }

    static void setRecoveryActive(LooseVprFusion* fusion)
    {
        fusion->global_recovery_required_ = true;
    }

    static vpr_loose_msgs::msg::LooseVprFusionStatus searchStatus(
        const LooseVprFusion& fusion)
    {
        vpr_loose_msgs::msg::LooseVprFusionStatus status;
        fusion.fillRecoverySearchStatusLocked(&status);
        return status;
    }

    static void expectNineMetresRemainsHealthy(const LooseVprFusion& fusion)
    {
        EXPECT_EQ(1u, fusion.tracking_health_healthy_observations_.size());
        EXPECT_TRUE(fusion.tracking_health_suspicious_observations_.empty());
    }

    static Snapshot snapshot(const LooseVprFusion& fusion)
    {
        return {fusion.graph_nodes_, fusion.absolute_constraints_,
            fusion.alignment_, fusion.global_alignment_, fusion.internal_path_,
            fusion.frozen_path_, fusion.smoothed_output_state_,
            fusion.local_propagation_scale_valid_,
            fusion.local_propagation_log_scale_,
            fusion.local_propagation_log_scale_variance_,
            fusion.local_propagation_scale_stamp_,
            fusion.local_propagation_scale_query_id_, fusion.pose_graph_generation_,
            fusion.optimization_requested_, fusion.global_recovery_required_,
            fusion.recovery_scale_required_,
            fusion.metric_predictor_last_absolute_position_en_,
            fusion.metric_predictor_last_absolute_stamp_, fusion.last_measurement_stamp_,
            fusion.marginalization_prior_, fusion.recovery_search_reference_,
            fusion.global_probe_active_, fusion.tracking_health_monitor_armed_,
            fusion.tracking_health_healthy_observations_.size(),
            fusion.tracking_health_suspicious_observations_.size(),
            fusion.last_absolute_constraint_stamp_,
            fusion.last_absolute_constraint_distance_m_,
            fusion.accepted_measurement_count_, fusion.temporal_consistency_reference_};
    }

    static void expectUnchanged(const Snapshot& before, const Snapshot& after)
    {
        ASSERT_EQ(before.nodes.size(), after.nodes.size());
        for (size_t index = 0; index < before.nodes.size(); ++index)
        {
            EXPECT_EQ(before.nodes[index].odometry.stamp,
                      after.nodes[index].odometry.stamp);
            EXPECT_EQ(before.nodes[index].global_pose, after.nodes[index].global_pose);
            EXPECT_TRUE(before.nodes[index].odometry.position_v.isApprox(
                after.nodes[index].odometry.position_v, 0.0));
        }
        ASSERT_EQ(before.constraints.size(), after.constraints.size());
        for (size_t index = 0; index < before.constraints.size(); ++index)
        {
            EXPECT_EQ(before.constraints[index].query_id, after.constraints[index].query_id);
            EXPECT_EQ(before.constraints[index].node_index, after.constraints[index].node_index);
            EXPECT_EQ(before.constraints[index].candidate_source,
                      after.constraints[index].candidate_source);
            EXPECT_TRUE(before.constraints[index].map_position_en.isApprox(
                after.constraints[index].map_position_en, 0.0));
            EXPECT_TRUE(before.constraints[index].covariance_en.isApprox(
                after.constraints[index].covariance_en, 0.0));
        }
        EXPECT_TRUE(before.alignment.state.isApprox(after.alignment.state, 0.0));
        EXPECT_TRUE(before.global_alignment.state.isApprox(after.global_alignment.state, 0.0));
        EXPECT_EQ(before.internal_path, after.internal_path);
        EXPECT_EQ(before.frozen_path, after.frozen_path);
        EXPECT_EQ(before.smoothed.valid, after.smoothed.valid);
        EXPECT_TRUE(before.smoothed.position_en.isApprox(after.smoothed.position_en, 0.0));
        EXPECT_EQ(before.propagation_valid, after.propagation_valid);
        EXPECT_DOUBLE_EQ(before.propagation_log_scale, after.propagation_log_scale);
        EXPECT_DOUBLE_EQ(before.propagation_variance, after.propagation_variance);
        EXPECT_EQ(before.propagation_stamp, after.propagation_stamp);
        EXPECT_EQ(before.propagation_query_id, after.propagation_query_id);
        EXPECT_EQ(before.generation, after.generation);
        EXPECT_EQ(before.optimization_requested, after.optimization_requested);
        EXPECT_EQ(before.global_recovery, after.global_recovery);
        EXPECT_EQ(before.scale_recovery, after.scale_recovery);
        EXPECT_TRUE(before.predictor_position.isApprox(after.predictor_position, 0.0));
        EXPECT_EQ(before.predictor_stamp, after.predictor_stamp);
        EXPECT_EQ(before.last_measurement_stamp, after.last_measurement_stamp);
        EXPECT_EQ(before.global_probe, after.global_probe);
        EXPECT_EQ(before.health_monitor_armed, after.health_monitor_armed);
        EXPECT_EQ(before.healthy_count, after.healthy_count);
        EXPECT_EQ(before.suspicious_count, after.suspicious_count);
        EXPECT_EQ(before.last_absolute_constraint_stamp,
                  after.last_absolute_constraint_stamp);
        EXPECT_DOUBLE_EQ(before.last_absolute_constraint_distance,
                         after.last_absolute_constraint_distance);
        EXPECT_EQ(before.accepted_count, after.accepted_count);
        EXPECT_EQ(before.temporal_reference.valid, after.temporal_reference.valid);
        EXPECT_EQ(before.temporal_reference.observation.stamp,
                  after.temporal_reference.observation.stamp);
        EXPECT_EQ(before.temporal_reference.observation.query_id,
                  after.temporal_reference.observation.query_id);
        EXPECT_TRUE(before.temporal_reference.observation.map_position_en.isApprox(
            after.temporal_reference.observation.map_position_en, 0.0));
        EXPECT_TRUE(before.temporal_reference.observation.camera_position_v.isApprox(
            after.temporal_reference.observation.camera_position_v, 0.0));
        EXPECT_TRUE(before.temporal_reference.effective_covariance_en.isApprox(
            after.temporal_reference.effective_covariance_en, 0.0));
        EXPECT_DOUBLE_EQ(before.temporal_reference.vio_translation_scale,
                         after.temporal_reference.vio_translation_scale);
        expectPriorUnchanged(before.marginalization_prior, after.marginalization_prior);
        EXPECT_EQ(before.recovery_search_reference.valid,
                  after.recovery_search_reference.valid);
        EXPECT_EQ(before.recovery_search_reference.stamp,
                  after.recovery_search_reference.stamp);
        EXPECT_TRUE(before.recovery_search_reference.camera_position_v.isApprox(
            after.recovery_search_reference.camera_position_v, 0.0));
        EXPECT_TRUE(before.recovery_search_reference.body_position_v.isApprox(
            after.recovery_search_reference.body_position_v, 0.0));
        EXPECT_TRUE(before.recovery_search_reference.camera_position_en.isApprox(
            after.recovery_search_reference.camera_position_en, 0.0));
        EXPECT_TRUE(before.recovery_search_reference.body_to_camera_translation.isApprox(
            after.recovery_search_reference.body_to_camera_translation, 0.0));
        EXPECT_DOUBLE_EQ(before.recovery_search_reference.alignment_yaw_rad,
                         after.recovery_search_reference.alignment_yaw_rad);
        EXPECT_DOUBLE_EQ(before.recovery_search_reference.vio_translation_scale,
                         after.recovery_search_reference.vio_translation_scale);
    }

    static void expectPriorUnchanged(
        const MarginalizationPrior& before, const MarginalizationPrior& after)
    {
        EXPECT_EQ(before.valid, after.valid);
        EXPECT_EQ(before.stamp, after.stamp);
        EXPECT_TRUE((before.linearization_point.array() ==
                     after.linearization_point.array()).all());
        EXPECT_TRUE((before.information.array() == after.information.array()).all());
        EXPECT_TRUE((before.gradient.array() == after.gradient.array()).all());
    }

    static size_t candidateCount(const LooseVprFusion& fusion)
    {
        return fusion.window_recovery_candidates_.size();
    }

    static bool retainDuplicate(LooseVprFusion* fusion, const Observation& sample)
    {
        return fusion->retainWindowRecoveryCandidateLocked(sample,
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
            sample.covariance_en);
    }

    static bool retainWithCovariance(
        LooseVprFusion* fusion, const Observation& sample,
        const Eigen::Matrix2d& covariance)
    {
        return fusion->retainWindowRecoveryCandidateLocked(sample,
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL, covariance);
    }

    static void rescaleRawVio(LooseVprFusion* fusion, double scale)
    {
        for (GraphNode& node : fusion->graph_nodes_)
        {
            node.odometry.position_v *= scale;
            node.cumulative_distance_m *= scale;
            // Preserve the existing metric graph and its relative motion.
            node.global_pose[3] -= std::log(scale);
        }
    }

    static void rescaleMetricGraph(LooseVprFusion* fusion, double scale)
    {
        for (GraphNode& node : fusion->graph_nodes_)
        {
            node.global_pose[0] *= scale;
            node.global_pose[1] *= scale;
            node.global_pose[3] += std::log(scale);
        }
        fusion->rebuildInternalPathLocked();
    }

    static void setGraphPose(
        LooseVprFusion* fusion, size_t index, double x, double y, double yaw)
    {
        fusion->graph_nodes_[index].global_pose[0] = x;
        fusion->graph_nodes_[index].global_pose[1] = y;
        fusion->graph_nodes_[index].global_pose[2] = yaw;
        fusion->rebuildInternalPathLocked();
    }

    static void collapseHeldOutCameraSupport(
        LooseVprFusion* fusion, size_t first, const Eigen::Vector2d& position)
    {
        for (auto& candidate : fusion->window_recovery_candidates_)
        {
            size_t index = 0;
            ASSERT_TRUE(fusion->findGraphNodeLocked(
                candidate.observation.stamp, &index));
            if (index < first) continue;
            const GraphNode& node = fusion->graph_nodes_[index];
            const double yaw = node.global_pose[2];
            const Eigen::Vector2d delta = position -
                Eigen::Vector2d(node.global_pose[0], node.global_pose[1]);
            candidate.observation.camera_offset_body_heading = Eigen::Vector2d(
                std::cos(yaw) * delta.x() + std::sin(yaw) * delta.y(),
                -std::sin(yaw) * delta.x() + std::cos(yaw) * delta.y());
        }
    }

    static bool solveJointRecoveryCopy(
        const LooseVprFusion& fusion, std::deque<GraphNode>* nodes)
    {
        *nodes = fusion.graph_nodes_;
        std::vector<AbsoluteConstraint> constraints = fusion.absolute_constraints_;
        for (const auto& candidate : fusion.window_recovery_candidates_)
        {
            size_t index = 0;
            if (!fusion.findGraphNodeLocked(candidate.observation.stamp, &index))
                return false;
            if (std::any_of(constraints.begin(), constraints.end(),
                    [&candidate, index](const AbsoluteConstraint& constraint) {
                        return constraint.node_index == index &&
                            constraint.query_id == candidate.observation.query_id;
                    })) continue;
            constraints.push_back({index, candidate.observation.query_id,
                candidate.observation.tile_id, candidate.candidate_source,
                ObservationRole::kRecovery,
                candidate.observation.camera_offset_body_heading,
                candidate.observation.map_position_en,
                candidate.observation.covariance_en});
        }
        return fusion.pose_graph_.solve(nodes, constraints,
            fusion.marginalization_prior_, PoseGraphOptimizationMode::kLocalScale);
    }

    static void installValidPrior(LooseVprFusion* fusion)
    {
        MarginalizationPrior& prior = fusion->marginalization_prior_;
        prior.valid = true;
        prior.stamp = fusion->graph_nodes_.front().odometry.stamp;
        prior.linearization_point.setZero();
        prior.information = 0.01 * Eigen::Matrix4d::Identity();
        prior.gradient.setZero();
    }

    static void trimTo(LooseVprFusion* fusion, size_t count)
    {
        fusion->config_.pose_graph.max_nodes = count;
        fusion->trimPoseGraphLocked();
    }

    static std::vector<rclcpp::Time> candidateStamps(const LooseVprFusion& fusion)
    {
        std::vector<rclcpp::Time> stamps;
        for (const auto& candidate : fusion.window_recovery_candidates_)
            stamps.push_back(candidate.observation.stamp);
        return stamps;
    }

    static rclcpp::Time recoveryFirstStamp(const LooseVprFusion& fusion)
    {
        return fusion.window_recovery_first_stamp_;
    }

    static void resetEpoch(LooseVprFusion* fusion)
    {
        fusion->resetAlignmentLocked();
    }
};

namespace
{

using Peer = LooseVprFusionRuntimeTestPeer;

class UnifiedRecoveryRuntimeTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        fusion_ = makeFusion();
        truth_ = Peer::seedGraph(fusion_.get());
    }

    std::unique_ptr<LooseVprFusion> makeFusion()
    {
        static size_t fixture_index = 0;
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("map_origin_longitude_deg", 108.0),
            rclcpp::Parameter("map_origin_latitude_deg", 34.0),
            rclcpp::Parameter("window_scale_optimization_enabled", true),
            rclcpp::Parameter("routine_window_scale_optimization_enabled", true),
            rclcpp::Parameter("window_log_scale_random_walk_per_sqrt_s", 0.2),
            rclcpp::Parameter("vio_relative_translation_sigma_m", 0.05),
            rclcpp::Parameter("vio_relative_translation_sigma_per_meter", 0.01),
            rclcpp::Parameter("pose_graph_max_iterations", 100),
            rclcpp::Parameter("pose_graph_max_solver_time_sec", 2.0),
            rclcpp::Parameter("bootstrap_ransac_threshold_m", 8.0),
            rclcpp::Parameter("bootstrap_max_rmse_m", 5.0),
            rclcpp::Parameter("physical_residual_gate_m", 12.0)});
        options.arguments({"--ros-args", "-r", "__node:=loose_vpr_runtime_" +
            std::to_string(++fixture_index)});
        std::unique_ptr<LooseVprFusion> result(new LooseVprFusion(options));
        Peer::stopWorkers(result.get());
        return result;
    }

    std::unique_ptr<LooseVprFusion> fusion_;
    std::vector<double> truth_;
};

class TemporaryRecoveryAudit
{
public:
    TemporaryRecoveryAudit()
    {
        char path[] = "/tmp/loose_vpr_recovery_audit_XXXXXX";
        const int descriptor = ::mkstemp(path);
        if (descriptor >= 0)
        {
            ::close(descriptor);
            destination_ = path;
            std::remove(path);
        }
    }
    ~TemporaryRecoveryAudit()
    {
        if (!destination_.empty())
            std::remove((destination_ + ".recovery_factors.tsv").c_str());
    }
    const std::string& destination() const { return destination_; }
    std::vector<std::string> trainingRows() const
    {
        std::ifstream stream(destination_ + ".recovery_factors.tsv");
        std::vector<std::string> rows;
        std::string row;
        while (std::getline(stream, row))
        {
            const size_t first_separator = row.find('\t');
            if (first_separator != std::string::npos &&
                row.compare(first_separator + 1, 8, "training") == 0)
                rows.push_back(row);
        }
        return rows;
    }
private:
    std::string destination_;
};

TEST_F(UnifiedRecoveryRuntimeTest, DefaultPhysicalGateAcceptsNineMetrePrediction)
{
    Peer::prepareNominalTracking(fusion_.get());
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    Peer::processNineMetreInnovation(fusion_.get(),
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION);
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_EQ(1u, Peer::acceptedCount(*fusion_));
    ASSERT_EQ(before.constraints.size() + 1, after.constraints.size());
    EXPECT_EQ(9000u, after.constraints.back().query_id);
    EXPECT_TRUE(after.constraints.back().covariance_en.isApprox(
        26.0 * Eigen::Matrix2d::Identity(), 1e-12));
    EXPECT_EQ(0u, Peer::candidateCount(*fusion_));
    Peer::expectNineMetresRemainsHealthy(*fusion_);
}

TEST_F(UnifiedRecoveryRuntimeTest, DefaultPhysicalGatePreservesGlobalMeasurementSource)
{
    Peer::prepareNominalTracking(fusion_.get());
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    Peer::processNineMetreInnovation(fusion_.get(),
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL);
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_EQ(1u, Peer::acceptedCount(*fusion_));
    ASSERT_EQ(before.constraints.size() + 1, after.constraints.size());
    EXPECT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
              after.constraints.back().candidate_source);
    EXPECT_TRUE(after.constraints.back().covariance_en.isApprox(
        26.0 * Eigen::Matrix2d::Identity(), 1e-12));
    EXPECT_EQ(0u, Peer::candidateCount(*fusion_));
    EXPECT_FALSE(after.global_recovery);
}

TEST_F(UnifiedRecoveryRuntimeTest, ActiveRecoveryAndProbeQuarantineRelativeConsistentPrediction)
{
    for (bool probe : {false, true})
        for (bool window_scale : {false, true})
        {
            SCOPED_TRACE(::testing::Message() << "probe=" << probe
                << " window_scale=" << window_scale);
            auto candidate = makeFusion();
            Peer::seedGraph(candidate.get());
            Peer::prepareQuarantinedPrediction(candidate.get(), probe, window_scale);
            ASSERT_TRUE(Peer::predictionHasConsistentRelativeMotion(*candidate));
            const auto before = Peer::snapshot(*candidate);
            ASSERT_DOUBLE_EQ(-100.0, before.nodes.back().global_pose[0]);
            Peer::processNineMetreInnovation(candidate.get(),
                vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION);
            Peer::expectUnchanged(before, Peer::snapshot(*candidate));
            EXPECT_EQ(window_scale ? 1u : 0u, Peer::candidateCount(*candidate));
        }
}

TEST_F(UnifiedRecoveryRuntimeTest, ActiveRecoveryAndProbeBlockSameGenerationAuthorizedOrdinaryWork)
{
    for (bool probe : {false, true})
    {
        SCOPED_TRACE(::testing::Message() << "probe=" << probe);
        auto candidate = makeFusion();
        Peer::seedGraph(candidate.get());
        Peer::prepareQuarantinedPrediction(candidate.get(), probe);
        const auto before = Peer::snapshot(*candidate);
        const auto ordinary = Peer::ordinarySnapshot(*candidate);
        ASSERT_EQ(before.generation, ordinary.graph_generation);
        ASSERT_TRUE(ordinary.nonlocal_commit_validated);
        EXPECT_FALSE(Peer::commitOrdinarySnapshot(candidate.get(), ordinary));
        Peer::requestOrdinarySnapshot(candidate.get());
        EXPECT_FALSE(Peer::optimizationHasNonlocalAuthorization(*candidate));
        Peer::expectUnchanged(before, Peer::snapshot(*candidate));
    }
}

TEST_F(UnifiedRecoveryRuntimeTest, StartingProbeInvalidatesPendingWorkAfterProbeCancellation)
{
    Peer::prepareNominalTracking(fusion_.get());
    Peer::seedPendingOptimization(fusion_.get());
    const auto stale = Peer::ordinarySnapshot(*fusion_);
    ASSERT_TRUE(Peer::snapshot(*fusion_).optimization_requested);
    ASSERT_TRUE(Peer::optimizationHasNonlocalAuthorization(*fusion_));
    ASSERT_TRUE(Peer::startProbe(fusion_.get()));
    const auto probing = Peer::snapshot(*fusion_);
    EXPECT_TRUE(probing.global_probe);
    EXPECT_EQ(stale.graph_generation + 1, probing.generation);
    EXPECT_FALSE(probing.optimization_requested);
    EXPECT_FALSE(Peer::optimizationHasNonlocalAuthorization(*fusion_));
    Peer::cancelProbe(fusion_.get());
    const auto cancelled = Peer::snapshot(*fusion_);
    EXPECT_FALSE(cancelled.global_probe);
    EXPECT_FALSE(cancelled.global_recovery);
    EXPECT_FALSE(Peer::commitOrdinarySnapshot(fusion_.get(), stale));
    Peer::expectUnchanged(cancelled, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, ScaleConfirmationProbeInvalidatesPendingWorkAfterCancellation)
{
    Peer::prepareScaleConfirmationTracking(fusion_.get());
    Peer::seedPendingOptimization(fusion_.get());
    const auto stale = Peer::ordinarySnapshot(*fusion_);
    ASSERT_TRUE(Peer::stageScaleConfirmationProbe(fusion_.get()));
    const auto probing = Peer::snapshot(*fusion_);
    EXPECT_TRUE(probing.global_probe);
    EXPECT_TRUE(Peer::hasScaleConfirmation(*fusion_));
    EXPECT_EQ(stale.graph_generation + 1, probing.generation);
    EXPECT_FALSE(probing.optimization_requested);
    EXPECT_FALSE(Peer::optimizationHasNonlocalAuthorization(*fusion_));

    Peer::cancelProbe(fusion_.get());
    const auto cancelled = Peer::snapshot(*fusion_);
    EXPECT_FALSE(cancelled.global_probe);
    EXPECT_FALSE(Peer::commitOrdinarySnapshot(fusion_.get(), stale));
    Peer::expectUnchanged(cancelled, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, AmbiguousScaleConfirmationQueuesOptimizationAfterProbeExit)
{
    Peer::prepareScaleConfirmationTracking(fusion_.get());
    ASSERT_TRUE(Peer::stageScaleConfirmationProbe(fusion_.get()));
    const auto probing = Peer::snapshot(*fusion_);
    ASSERT_FALSE(probing.optimization_requested);
    ASSERT_TRUE(Peer::hasScaleConfirmation(*fusion_));

    EXPECT_EQ(TrackingScaleConfirmationResult::kCurrentRetained,
              Peer::confirmAmbiguousGlobalObservation(fusion_.get()));
    const auto confirmed = Peer::snapshot(*fusion_);
    EXPECT_FALSE(confirmed.global_probe);
    EXPECT_FALSE(confirmed.global_recovery);
    EXPECT_FALSE(Peer::hasScaleConfirmation(*fusion_));
    ASSERT_EQ(probing.constraints.size() + 1, confirmed.constraints.size());
    EXPECT_EQ(8000u, confirmed.constraints.back().query_id);
    EXPECT_TRUE(confirmed.optimization_requested);
    EXPECT_TRUE(Peer::optimizationHasNonlocalAuthorization(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, RecoverySearchReferenceRequiresTrustedAbsoluteFactor)
{
    Peer::prepareNominalTracking(fusion_.get());
    Peer::processNineMetreInnovation(fusion_.get(),
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION);
    // Nine metres is valid for ordinary tracking, but exceeds the existing
    // six-metre trusted-reference gate. Acceptance alone cannot move search.
    EXPECT_EQ(1u, Peer::acceptedCount(*fusion_));
    EXPECT_FALSE(Peer::snapshot(*fusion_).recovery_search_reference.valid);

    std::unique_ptr<LooseVprFusion> trusted = makeFusion();
    Peer::seedGraph(trusted.get());
    Peer::prepareNominalTracking(trusted.get());
    Peer::setGraphPose(trusted.get(), 23, -4.0, 0.0, 0.0);
    Peer::processNineMetreInnovation(trusted.get(),
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION);
    EXPECT_EQ(1u, Peer::acceptedCount(*trusted));
    const Peer::Snapshot after = Peer::snapshot(*trusted);
    ASSERT_TRUE(after.recovery_search_reference.valid);
    EXPECT_EQ(fusionTimeFromSeconds(123.0), after.recovery_search_reference.stamp);
    EXPECT_TRUE(after.recovery_search_reference.camera_position_en.isZero(1e-9));
}

TEST_F(UnifiedRecoveryRuntimeTest, RecoverySearchUsesRawCameraMotionAndSavedYawScale)
{
    Peer::prepareNominalTracking(fusion_.get());
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    GraphNode reference_node = before.nodes[8];
    reference_node.global_pose[2] = 0.5 * std::acos(-1.0);
    reference_node.global_pose[3] = std::log(2.0);
    Observation reference = Peer::observation(fusion_.get(), truth_, 8);
    reference.body_to_camera_translation = Eigen::Vector3d(1.0, 0.0, 2.0);
    reference.camera_position_v =
        (reference_node.odometry.position_v +
         reference.body_to_camera_translation).head<2>();
    reference.map_position_en = Eigen::Vector2d(100.0, 200.0);
    Peer::setRecoverySearchReference(fusion_.get(), reference, reference_node);

    OdomSample current = reference_node.odometry;
    current.stamp = current.stamp + rclcpp::Duration::from_seconds(1.0);
    current.position_v.x() += 5.0;
    current.orientation_vb = Eigen::Quaterniond(Eigen::AngleAxisd(
        0.5 * std::acos(-1.0), Eigen::Vector3d::UnitZ()));
    Peer::setRawSearchOdometry(fusion_.get(), current);
    // Current graph pose/scale may change arbitrarily without recentering
    // this independent search-only propagation.
    Peer::setGraphPose(fusion_.get(), 23, 10000.0, -10000.0, 1.0);
    const auto status = Peer::searchStatus(*fusion_);
    ASSERT_TRUE(status.recovery_search_valid);
    EXPECT_EQ(current.stamp, status.recovery_search_stamp);
    EXPECT_EQ(reference.stamp, status.recovery_search_reference_stamp);
    EXPECT_NEAR(99.0, status.recovery_search_east_m, 1e-10);
    EXPECT_NEAR(209.0, status.recovery_search_north_m, 1e-10);
    // With translation removed, only the one-metre physical lever arm turns.
    // It is not multiplied by the saved VIO scale of two.
    current.position_v = reference_node.odometry.position_v;
    Peer::setRawSearchOdometry(fusion_.get(), current);
    const auto rotated_status = Peer::searchStatus(*fusion_);
    ASSERT_TRUE(rotated_status.recovery_search_valid);
    EXPECT_NEAR(99.0, rotated_status.recovery_search_east_m, 1e-10);
    EXPECT_NEAR(199.0, rotated_status.recovery_search_north_m, 1e-10);
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    for (size_t index = 0; index < before.nodes.size(); ++index)
        EXPECT_DOUBLE_EQ(before.nodes[index].global_pose[3],
                         after.nodes[index].global_pose[3]);
}

TEST_F(UnifiedRecoveryRuntimeTest, QuarantinedObservationsCannotMoveRecoverySearchReference)
{
    Peer::prepareNominalTracking(fusion_.get());
    Observation reference = Peer::observation(fusion_.get(), truth_, 8);
    const GraphNode node = Peer::snapshot(*fusion_).nodes[8];
    Peer::setRecoverySearchReference(fusion_.get(), reference, node);
    const RecoverySearchReference before =
        Peer::snapshot(*fusion_).recovery_search_reference;
    ASSERT_TRUE(before.valid);

    Peer::setRecoveryActive(fusion_.get());
    Observation quarantined = Peer::observation(fusion_.get(), truth_, 10, 3000.0);
    ASSERT_TRUE(Peer::retainDuplicate(fusion_.get(), quarantined));
    Peer::setRecoverySearchReference(fusion_.get(), quarantined,
                                    Peer::snapshot(*fusion_).nodes[10]);
    const RecoverySearchReference after =
        Peer::snapshot(*fusion_).recovery_search_reference;
    EXPECT_EQ(before.stamp, after.stamp);
    EXPECT_TRUE(before.camera_position_en.isApprox(after.camera_position_en, 0.0));
    EXPECT_DOUBLE_EQ(before.vio_translation_scale, after.vio_translation_scale);
}

TEST_F(UnifiedRecoveryRuntimeTest, RecoverySearchRejectsMissingInvalidAndOldRawOdometry)
{
    Peer::prepareNominalTracking(fusion_.get());
    const Observation reference = Peer::observation(fusion_.get(), truth_, 8);
    const GraphNode node = Peer::snapshot(*fusion_).nodes[8];
    Peer::setRecoverySearchReference(fusion_.get(), reference, node);
    EXPECT_FALSE(Peer::searchStatus(*fusion_).recovery_search_valid);
    OdomSample current = node.odometry;
    current.stamp = current.stamp - rclcpp::Duration::from_seconds(1.0);
    Peer::setRawSearchOdometry(fusion_.get(), current);
    EXPECT_FALSE(Peer::searchStatus(*fusion_).recovery_search_valid);
    current.stamp = reference.stamp;
    current.position_v.x() = std::numeric_limits<double>::quiet_NaN();
    Peer::setRawSearchOdometry(fusion_.get(), current);
    EXPECT_FALSE(Peer::searchStatus(*fusion_).recovery_search_valid);

    current = node.odometry;
    Peer::setRawSearchOdometry(fusion_.get(), current);
    ASSERT_TRUE(Peer::searchStatus(*fusion_).recovery_search_valid);
    Peer::resetEpoch(fusion_.get());
    EXPECT_FALSE(Peer::snapshot(*fusion_).recovery_search_reference.valid);
    EXPECT_FALSE(Peer::searchStatus(*fusion_).recovery_search_valid);
}

TEST_F(UnifiedRecoveryRuntimeTest, CorrectsHistoricalPerNodeScalesWithoutCommonScale)
{
    Peer::retainCandidates(fusion_.get(), truth_);
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    ASSERT_TRUE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail)) << detail;
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_FALSE(after.global_recovery);
    EXPECT_FALSE(after.scale_recovery);
    EXPECT_LT(std::abs(after.nodes.back().global_pose[0] - truth_.back()), 1.0);
    EXPECT_GT(std::abs(after.nodes.back().global_pose[0] -
                       before.nodes.back().global_pose[0]), 20.0);
    EXPECT_GT(std::exp(after.nodes[18].global_pose[3]) -
                  std::exp(after.nodes[1].global_pose[3]), 0.2);
    EXPECT_NEAR(1.2, std::exp(after.nodes[18].global_pose[3]), 0.03);
    EXPECT_NEAR(after.nodes.back().global_pose[3], after.propagation_log_scale, 1e-12);
    EXPECT_EQ(before.generation + 1, after.generation);
    EXPECT_TRUE(before.global_alignment.state.isApprox(after.global_alignment.state, 0.0));
    EXPECT_EQ(before.frozen_path, after.frozen_path);
    EXPECT_NE(std::string::npos, detail.find("pre-refit held-out"));
    EXPECT_NE(std::string::npos, detail.find("no common-scale terminal prior"));
    ASSERT_TRUE(after.recovery_search_reference.valid);
    EXPECT_EQ(fusionTimeFromSeconds(123.0), after.recovery_search_reference.stamp);
    EXPECT_NEAR(truth_.back(),
                after.recovery_search_reference.camera_position_en.x(), 1e-9);
    EXPECT_NEAR(std::exp(after.nodes.back().global_pose[3]),
                after.recovery_search_reference.vio_translation_scale, 1e-12);
}

TEST_F(UnifiedRecoveryRuntimeTest, MetricSupportIsIndependentOfRawVioScale)
{
    // Raw adjacent samples are only two units apart, below the 2.5 m
    // separation gate, while the committed metric graph spans ten metres.
    // Its physical support must not depend on the raw VIO coordinate scale.
    Peer::rescaleRawVio(fusion_.get(), 0.2);
    Peer::retainCandidates(fusion_.get(), truth_);
    ASSERT_EQ(16u, Peer::candidateCount(*fusion_));
    std::string detail;
    ASSERT_TRUE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail)) << detail;
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_LT(std::abs(after.nodes.back().global_pose[0] - truth_.back()), 1.0);
    // Twelve separated metric training supports must survive; raw-coordinate
    // filtering would retain only eight even if candidates were preloaded.
    EXPECT_NE(std::string::npos, detail.find("training=12/12")) << detail;
}

TEST_F(UnifiedRecoveryRuntimeTest, RawVioDistanceCannotReplaceMetricSeparation)
{
    const Observation first = Peer::observation(fusion_.get(), truth_, 8);
    ASSERT_TRUE(Peer::retainDuplicate(fusion_.get(), first));
    Peer::setGraphPose(fusion_.get(), 9, 80.5, 0.0, 0.0);
    // The raw VIO displacement is ten units, but the current graph cameras
    // are only half a metre apart and cannot constitute separated support.
    EXPECT_FALSE(Peer::retainDuplicate(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 9)));
    EXPECT_EQ(1u, Peer::candidateCount(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, CandidateSeparationUsesCameraLeverArmAndYaw)
{
    Observation first = Peer::observation(fusion_.get(), truth_, 8);
    first.camera_offset_body_heading = Eigen::Vector2d(2.0, 0.0);
    ASSERT_TRUE(Peer::retainDuplicate(fusion_.get(), first));

    const double half_turn = std::acos(-1.0);
    Peer::setGraphPose(fusion_.get(), 9, 84.0, 0.0, half_turn);
    Observation coincident = Peer::observation(fusion_.get(), truth_, 9);
    coincident.camera_offset_body_heading = first.camera_offset_body_heading;
    // Bodies are four metres apart, but both cameras are at (82, 0).
    EXPECT_FALSE(Peer::retainDuplicate(fusion_.get(), coincident));

    Peer::setGraphPose(fusion_.get(), 10, 80.0, 0.0, half_turn);
    Observation separated = Peer::observation(fusion_.get(), truth_, 10);
    separated.camera_offset_body_heading = first.camera_offset_body_heading;
    // Coincident bodies can conversely have separated camera centres.
    EXPECT_TRUE(Peer::retainDuplicate(fusion_.get(), separated));
    EXPECT_EQ(2u, Peer::candidateCount(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, HeldOutBaselineUsesCameraRatherThanBodyPositions)
{
    Peer::retainCandidates(fusion_.get(), truth_);
    // Synthetic lever arms deliberately cancel the body-trajectory extent.
    // Candidates were sampled earlier, but all held-out camera supports on
    // this attempt's current graph snapshot now coincide.
    Peer::collapseHeldOutCameraSupport(
        fusion_.get(), 16, Eigen::Vector2d(200.0, 0.0));
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    EXPECT_FALSE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail));
    EXPECT_NE(std::string::npos,
              detail.find("training and hold-out spatial baseline")) << detail;
    Peer::expectUnchanged(before, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, CandidateOptimizationCannotCreateRequiredBaseline)
{
    Peer::retainCandidates(fusion_.get(), truth_);
    Peer::rescaleMetricGraph(fusion_.get(), 0.2);
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    // A permissive joint fit can stretch the 14 m held-out support well past
    // the required 20 m. That optimized extent must not authorize recovery.
    std::deque<GraphNode> joint_copy;
    ASSERT_TRUE(Peer::solveJointRecoveryCopy(*fusion_, &joint_copy));
    ASSERT_EQ(24u, joint_copy.size());
    EXPECT_GT(std::hypot(
        joint_copy[23].global_pose[0] - joint_copy[16].global_pose[0],
        joint_copy[23].global_pose[1] - joint_copy[16].global_pose[1]), 20.0);
    std::string detail;
    EXPECT_FALSE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail));
    EXPECT_NE(std::string::npos,
              detail.find("training and hold-out spatial baseline")) << detail;
    Peer::expectUnchanged(before, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, PreservesHistoricalFactorSourcesAndDeduplicatesQueries)
{
    Peer::retainCandidates(fusion_.get(), truth_);
    const size_t candidate_count = Peer::candidateCount(*fusion_);
    ASSERT_TRUE(Peer::retainDuplicate(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 8)));
    EXPECT_EQ(candidate_count, Peer::candidateCount(*fusion_));
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    ASSERT_TRUE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail)) << detail;
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_EQ(20u, after.constraints.size());
    for (const AbsoluteConstraint& existing : before.constraints)
    {
        const auto count = std::count_if(after.constraints.begin(), after.constraints.end(),
            [&existing](const AbsoluteConstraint& constraint) {
                return constraint.query_id == existing.query_id &&
                    constraint.node_index == existing.node_index &&
                    constraint.candidate_source == existing.candidate_source;
            });
        EXPECT_EQ(1, count);
    }
}

TEST_F(UnifiedRecoveryRuntimeTest, ConflictingHeldOutSamplesCannotMutateLiveEstimator)
{
    Peer::retainCandidates(fusion_.get(), truth_, 8, 30.0);
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    EXPECT_FALSE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23, 30.0), &detail));
    EXPECT_NE(std::string::npos, detail.find("not independently supported")) << detail;
    Peer::expectUnchanged(before, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, ExistingHeldOutFactorsCannotLeakIntoTraining)
{
    for (size_t index = 16; index < truth_.size(); ++index)
        Peer::addHistoryFactor(fusion_.get(),
            Peer::observation(fusion_.get(), truth_, index, 30.0));
    Peer::retainCandidates(fusion_.get(), truth_, 8, 30.0);
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    EXPECT_FALSE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23, 30.0), &detail));
    EXPECT_NE(std::string::npos, detail.find("not independently supported")) << detail;
    Peer::expectUnchanged(before, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, RefitsMetricTrainingOutlierDespiteHighCovariance)
{
    Peer::retainHighCovarianceTrainingOutlier(fusion_.get(), truth_);
    const double seed_held_out_rmse =
        Peer::unrefinedTrainingHeldOutRmse(*fusion_, truth_);
    EXPECT_GT(seed_held_out_rmse, 5.0);
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    ASSERT_TRUE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail)) << detail;
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_NE(std::string::npos, detail.find("training refits=1")) << detail;
    EXPECT_LT(std::abs(after.nodes.back().global_pose[0] - truth_.back()), 1.0);
    EXPECT_EQ(after.constraints.end(),
        std::find_if(after.constraints.begin(), after.constraints.end(),
            [](const AbsoluteConstraint& factor) { return factor.query_id == 1015; }));
    for (const auto& historical : before.constraints)
        EXPECT_NE(after.constraints.end(),
            std::find_if(after.constraints.begin(), after.constraints.end(),
                [&historical](const AbsoluteConstraint& factor) {
                    return factor.query_id == historical.query_id;
                }));
}

TEST_F(UnifiedRecoveryRuntimeTest, HeldOutValuesCannotSelectTrainingRefinement)
{
    TemporaryRecoveryAudit valid_audit;
    TemporaryRecoveryAudit conflict_audit;
    ASSERT_FALSE(valid_audit.destination().empty());
    ASSERT_FALSE(conflict_audit.destination().empty());
    auto conflict = makeFusion();
    const auto conflict_truth = Peer::seedGraph(conflict.get());
    Peer::setRecoveryAuditDestination(fusion_.get(), valid_audit.destination());
    Peer::setRecoveryAuditDestination(conflict.get(), conflict_audit.destination());
    Peer::retainHighCovarianceTrainingOutlier(fusion_.get(), truth_);
    Peer::retainHighCovarianceTrainingOutlier(conflict.get(), conflict_truth, 30.0);
    const Peer::Snapshot conflict_before = Peer::snapshot(*conflict);
    std::string valid_detail;
    std::string conflict_detail;
    ASSERT_TRUE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &valid_detail)) << valid_detail;
    EXPECT_FALSE(Peer::recover(conflict.get(),
        Peer::observation(conflict.get(), conflict_truth, 23, 30.0),
        &conflict_detail));
    EXPECT_NE(std::string::npos, conflict_detail.find("not independently supported"))
        << conflict_detail;
    const auto valid_training = valid_audit.trainingRows();
    ASSERT_FALSE(valid_training.empty());
    EXPECT_EQ(valid_training, conflict_audit.trainingRows());
    Peer::expectUnchanged(conflict_before, Peer::snapshot(*conflict));
}

TEST_F(UnifiedRecoveryRuntimeTest, UnsupportedTrainingRefinementLeavesHeldOutAndHealthUntouched)
{
    for (size_t index = 8; index < truth_.size(); ++index)
    {
        Observation sample = Peer::observation(
            fusion_.get(), truth_, index, index < 16 ? 30.0 : 0.0);
        if (index < 16)
            sample.covariance_en = 1e12 * Eigen::Matrix2d::Identity();
        ASSERT_TRUE(Peer::retainWithCovariance(
            fusion_.get(), sample, sample.covariance_en));
    }
    const auto before = Peer::snapshot(*fusion_);
    std::string detail;
    EXPECT_FALSE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail));
    EXPECT_NE(std::string::npos, detail.find("training refinement lacks independent support"))
        << detail;
    EXPECT_NE(std::string::npos, detail.find("held-outs unevaluated")) << detail;
    EXPECT_EQ(std::string::npos, detail.find("held-out validation")) << detail;
    Peer::expectUnchanged(before, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, RetainedGlobalOutliersHaveBoundedInfluence)
{
    // Exercise both an old training factor and a retained factor restored
    // only in the final refit. They remain in the graph, but their retrieval
    // source must not exempt them from the same Huber loss as other factors.
    for (size_t index : std::vector<size_t>{10, 16})
    {
        Observation historical = Peer::observation(fusion_.get(), truth_, index, 30.0);
        historical.query_id += 10000;
        historical.covariance_en = Eigen::Matrix2d::Identity();
        Peer::addHistoryFactor(fusion_.get(), historical);
    }
    Peer::retainCandidates(fusion_.get(), truth_);
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    ASSERT_TRUE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail)) << detail;
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_FALSE(after.global_recovery);
    EXPECT_FALSE(after.scale_recovery);
    EXPECT_LT(std::abs(after.nodes.back().global_pose[0] - truth_.back()), 1.0);
    for (size_t index : std::vector<size_t>{10, 16})
    {
        EXPECT_LT(std::abs(after.nodes[index].global_pose[0] - truth_[index]), 1.0);
        const auto retained = std::find_if(after.constraints.begin(), after.constraints.end(),
            [index](const AbsoluteConstraint& constraint) {
                return constraint.query_id == 11000 + index;
            });
        ASSERT_NE(after.constraints.end(), retained);
        EXPECT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
                  retained->candidate_source);
        EXPECT_DOUBLE_EQ(truth_[index] + 30.0, retained->map_position_en.x());
    }
    EXPECT_EQ(before.generation + 1, after.generation);
    EXPECT_NE(std::string::npos, detail.find("pre-refit held-out validation 8/8"))
        << detail;
    EXPECT_NE(std::string::npos, detail.find("post-refit held-out validation 8/8"))
        << detail;
    EXPECT_TRUE(before.global_alignment.state.isApprox(after.global_alignment.state, 0.0));
    EXPECT_EQ(before.frozen_path, after.frozen_path);
    Peer::expectPriorUnchanged(before.marginalization_prior, after.marginalization_prior);
}

TEST_F(UnifiedRecoveryRuntimeTest, FinalRefitCannotHideLostHeldOutSupport)
{
    // This retained factor is excluded from the proposal by its timestamp,
    // but restored by the final joint refit. Its independent query must not
    // let numerous training inliers mask the resulting held-out contradiction.
    Observation historical = Peer::observation(fusion_.get(), truth_, 16, 16.0);
    historical.query_id += 10000;
    historical.covariance_en = 0.01 * Eigen::Matrix2d::Identity();
    Peer::addHistoryFactor(fusion_.get(), historical);
    Peer::retainCandidates(fusion_.get(), truth_);
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    EXPECT_FALSE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail));
    EXPECT_NE(std::string::npos, detail.find("pre-refit held-out validation 8/8"))
        << detail;
    const std::string post_refit_label = "post-refit held-out validation ";
    const size_t post_refit_position = detail.find(post_refit_label);
    EXPECT_NE(std::string::npos, post_refit_position) << detail;
    if (post_refit_position != std::string::npos)
    {
        int supported = -1;
        int total = -1;
        char separator = '\0';
        std::istringstream counts(detail.substr(
            post_refit_position + post_refit_label.size()));
        EXPECT_TRUE(static_cast<bool>(counts >> supported >> separator >> total))
            << detail;
        EXPECT_EQ('/', separator) << detail;
        EXPECT_EQ(8, total) << detail;
        EXPECT_GE(supported, 0) << detail;
        EXPECT_LT(supported, total) << detail;
    }
    EXPECT_NE(std::string::npos, detail.find("final graph lost independently validated support"))
        << detail;
    Peer::expectUnchanged(before, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, HistoricalSupportAvoidsWaitingForFreshTrainingBaseline)
{
    for (size_t index : std::vector<size_t>{10, 12, 14})
        Peer::addHistoryFactor(fusion_.get(),
            Peer::observation(fusion_.get(), truth_, index));
    Peer::retainCandidates(fusion_.get(), truth_, 16);
    EXPECT_EQ(8u, Peer::candidateCount(*fusion_));
    std::string detail;
    ASSERT_TRUE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail)) << detail;
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_LT(std::abs(after.nodes.back().global_pose[0] - truth_.back()), 1.0);
    EXPECT_FALSE(after.global_recovery);
}

TEST_F(UnifiedRecoveryRuntimeTest, PredictionOnlyCandidatesCannotAuthorizeRecovery)
{
    for (size_t index : std::vector<size_t>{10, 12, 14})
        Peer::addHistoryFactor(fusion_.get(),
            Peer::observation(fusion_.get(), truth_, index));
    Peer::retainCandidates(fusion_.get(), truth_, 16, 0.0,
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION);
    ASSERT_EQ(8u, Peer::candidateCount(*fusion_));
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    std::string detail;
    EXPECT_FALSE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail));
    EXPECT_NE(std::string::npos, detail.find("global hold-out")) << detail;
    Peer::expectUnchanged(before, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, RejectsNonSpdCovarianceAndOutOfOrderCandidates)
{
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    Eigen::Matrix2d invalid_covariance = Eigen::Matrix2d::Identity();
    invalid_covariance(1, 1) = -1.0;
    EXPECT_FALSE(Peer::retainWithCovariance(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 8), invalid_covariance));
    EXPECT_EQ(0u, Peer::candidateCount(*fusion_));

    const Observation newer = Peer::observation(fusion_.get(), truth_, 10);
    ASSERT_TRUE(Peer::retainDuplicate(fusion_.get(), newer));
    EXPECT_FALSE(Peer::retainDuplicate(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 9)));
    EXPECT_EQ(1u, Peer::candidateCount(*fusion_));
    EXPECT_TRUE(Peer::retainDuplicate(fusion_.get(), newer));
    EXPECT_EQ(1u, Peer::candidateCount(*fusion_));
    Peer::expectUnchanged(before, Peer::snapshot(*fusion_));
}

TEST_F(UnifiedRecoveryRuntimeTest, TrimmingAndEpochResetClearExpiredRecoveryCandidates)
{
    Peer::installValidPrior(fusion_.get());
    Peer::retainCandidates(fusion_.get(), truth_);
    ASSERT_EQ(16u, Peer::candidateCount(*fusion_));
    Peer::trimTo(fusion_.get(), 12);
    const Peer::Snapshot after_trim = Peer::snapshot(*fusion_);
    ASSERT_EQ(12u, after_trim.nodes.size());
    ASSERT_EQ(12u, Peer::candidateCount(*fusion_));
    for (const rclcpp::Time& stamp : Peer::candidateStamps(*fusion_))
        EXPECT_GE(stamp, after_trim.nodes.front().odometry.stamp);
    ASSERT_NE(0, Peer::recoveryFirstStamp(*fusion_).nanoseconds());

    Peer::resetEpoch(fusion_.get());
    EXPECT_EQ(0u, Peer::candidateCount(*fusion_));
    EXPECT_EQ(0, Peer::recoveryFirstStamp(*fusion_).nanoseconds());
    const Peer::Snapshot after_reset = Peer::snapshot(*fusion_);
    EXPECT_TRUE(after_reset.nodes.empty());
    EXPECT_TRUE(after_reset.constraints.empty());
    EXPECT_FALSE(after_reset.marginalization_prior.valid);
}

TEST_F(UnifiedRecoveryRuntimeTest, SuccessfulRecoveryPreservesMarginalizationPrior)
{
    Peer::installValidPrior(fusion_.get());
    Peer::retainCandidates(fusion_.get(), truth_);
    const Peer::Snapshot before = Peer::snapshot(*fusion_);
    ASSERT_TRUE(before.marginalization_prior.valid);
    std::string detail;
    ASSERT_TRUE(Peer::recover(fusion_.get(),
        Peer::observation(fusion_.get(), truth_, 23), &detail)) << detail;
    const Peer::Snapshot after = Peer::snapshot(*fusion_);
    EXPECT_FALSE(after.global_recovery);
    Peer::expectPriorUnchanged(before.marginalization_prior,
                              after.marginalization_prior);
}

}  // namespace
}  // namespace loose_vpr_fusion

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
