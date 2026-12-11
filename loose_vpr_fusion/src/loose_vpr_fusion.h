#pragma once

#include "loose_vpr_fusion/fusion_bootstrap.h"
#include "loose_vpr_fusion/fusion_config.h"
#include "loose_vpr_fusion/fusion_geodesy.h"
#include "loose_vpr_fusion/fusion_measurement.h"
#include "loose_vpr_fusion/fusion_output.h"
#include "loose_vpr_fusion/fusion_quality_evidence.h"
#include "loose_vpr_fusion/fusion_pose_graph.h"
#include "loose_vpr_fusion/fusion_recovery.h"
#include "loose_vpr_fusion/fusion_trajectory.h"
#include "loose_vpr_fusion/fusion_types.h"

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <tf2_ros/transform_broadcaster.h>
#include <vpr_loose_msgs/LooseVprFusionStatus.h>
#include <vpr_loose_msgs/LooseVprMeasurement.h>
#include <vpr_loose_msgs/LooseVprQuery.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace loose_vpr_fusion
{

// Private ROS runtime for LooseVprFusion. Algorithm implementations remain in
// the focused fusion_* modules; this type owns runtime state and orchestration.
class LooseVprFusion
{
public:
    explicit LooseVprFusion(const ros::NodeHandle& private_nh);
    ~LooseVprFusion();

    LooseVprFusion(const LooseVprFusion&) = delete;
    LooseVprFusion& operator=(const LooseVprFusion&) = delete;

private:
    friend class LooseVprFusionRuntimeTestPeer;
    // Diagnostics, node status, geodesy and epoch lifecycle.
    void writeDiagnosticLocked(const vpr_loose_msgs::LooseVprMeasurement& measurement,
                               const Eigen::Vector2d* map_position,
                               double innovation_m, double innovation_chi2,
                               bool accepted, const std::string& detail,
                               const FusionInnovationDiagnostic* innovation = nullptr,
                               const Observation* observation = nullptr);
    void publishMapOrigin() const;
    void initializeGeodesyAndGroundTruth();
    void resetAlignmentLocked();
    uint8_t fusionStateLocked() const;
    void publishStatusLocked(const ros::Time& stamp, uint8_t event, const std::string& detail,
                             uint64_t query_id, const std::string& tile_id);
    void evaluateTemporalConsistencyLocked(
        const Observation& observation,
        const Eigen::Matrix2d& effective_covariance_en,
        double vio_translation_scale);
    void updateTemporalConsistencyReferenceLocked(
        const Observation& observation,
        const Eigen::Matrix2d& effective_covariance_en,
        double vio_translation_scale);
    void updateRecoverySearchReferenceLocked(
        const Observation& observation, const GraphNode& measurement_node,
        bool independently_validated = false);
    void fillRecoverySearchStatusLocked(
        vpr_loose_msgs::LooseVprFusionStatus* status) const;

    // Fixed-lag pose-graph runtime and background optimization.
    Alignment alignmentFromGlobalPoseLocked(
        const OdomSample& odometry,
        const std::array<double, kGraphStateSize>& global_pose) const;
    void rebuildInternalPathLocked();
    bool marginalizeOldestGraphNodeLocked();
    void trimPoseGraphLocked();
    void writePoseGraphOptimizationAudit(
        const PoseGraphOptimizationSnapshot& snapshot,
        const std::vector<GraphNode>& before_nodes,
        bool snapshot_committed = true);
    void initializePoseGraphLocked(
        const OdomSample& odometry, const Alignment& alignment,
        double initial_scale, double initial_log_scale_variance,
        const std::vector<size_t>& bootstrap_inliers);
    bool appendPropagatedGraphNodeLocked(const OdomSample& odometry);
    void resetMetricPredictorLocked();
    void initializeMetricPredictorLocked(const OdomSample& odometry,
                                         double initial_scale);
    void updateMetricPredictorFromAcceptedVprLocked(
        const Observation& observation, const GraphNode& measurement_node,
        bool update_anchor = true);
    void resetMetricPredictorAfterRecoveryLocked(
        const Observation& observation, const GraphNode& measurement_node);
    bool ensureGraphNodeLocked(const OdomSample& odometry, size_t* index);
    bool findGraphNodeLocked(const ros::Time& stamp, size_t* index) const;
    void requestPoseGraphOptimizationLocked(const ros::Time& stamp, uint64_t query_id,
                                            const std::string& tile_id,
                                            bool nonlocal_commit_validated = false);
    bool commitOptimizedSnapshotLocked(const PoseGraphOptimizationSnapshot& snapshot);
    void optimizationLoop();

    // Scale proposals and local/global recovery state machines. Definitions
    // live in fusion_recovery_runtime.cpp.
    bool requestGlobalRecoveryLocked(const ros::Time& stamp, const std::string& reason,
                                     uint64_t query_id = 0, const std::string& tile_id = "",
                                     bool require_scale = false);
    bool startGlobalProbeLocked(
        const ros::Time& stamp,
        const LocalRecoverySolution* tracking_hypothesis = nullptr);
    void cancelGlobalProbeLocked(const ros::Time& stamp,
                                 const std::string& reason,
                                 bool keep_tracking_health_armed = false);
    void updateRecoveryHealthLocked(const ros::Time& stamp);
    bool updateTrackingHealthMonitorLocked(
        const Observation& observation,
        const Eigen::Vector2d& predicted_camera_position_en,
        double residual_m, std::string* event_detail);
    void clearTrackingHealthMonitorLocked();
    void clearGlobalProbeHypothesisLocked();
    bool recordInnovationRejectionEvidenceLocked(
        const Observation& observation,
        const Eigen::Vector2d& predicted_camera_position_en,
        LocalRecoverySolution* consensus);
    void clearInnovationRejectionEvidenceLocked();
    double propagatedScaleBeliefVarianceLocked(const ros::Time& stamp) const;
    void updateScaleBeliefLocked(double log_scale, double log_scale_variance,
                                 const ros::Time& stamp);
    void clearTrackingScaleCommitLocked();
    void clearTrackingScaleGlobalConfirmationLocked();
    bool stageTrackingScaleGlobalConfirmationLocked(
        const BootstrapSolution& solution,
        const std::deque<Observation>& evidence_observations,
        double proposal_raw_scale, double validation_raw_scale,
        const Observation& trigger_observation,
        std::string* event_detail);
    TrackingScaleConfirmationResult
    updateTrackingScaleGlobalConfirmationLocked(
        const Observation& observation,
        const Eigen::Vector2d& current_prediction,
        size_t graph_node_index,
        std::string* event_detail);
    bool commitTrackingScaleSolutionLocked(
        const BootstrapSolution& solution,
        const std::deque<Observation>& confirmed_observations,
        double proposal_raw_scale, double validation_raw_scale,
        const Observation& observation,
        std::string* event_detail);
    bool solveTrackingScaleIntervalLocked(
        const std::deque<GraphNode>& graph_backup,
        const std::deque<Observation>& evidence_observations,
        const std::vector<size_t>& evidence_inliers,
        const Observation& latest_observation,
        double* maximum_history_translation_change_m,
        std::string* failure_reason,
        bool optimize_scale_transition = false,
        double terminal_log_scale =
            std::numeric_limits<double>::quiet_NaN(),
        double terminal_log_scale_sigma =
            std::numeric_limits<double>::quiet_NaN(),
        const ros::Time& scale_transition_first_stamp = ros::Time(0));
    bool tryRollbackTrackingScaleCommitLocked(
        const std::deque<Observation>& observations,
        const BootstrapSolution& evidence,
        std::string* event_detail);
    bool applyTrackingScalePriorLocked(
        const std::deque<Observation>& observations,
        BootstrapSolution* solution,
        bool allow_change_point_prior = true);
    bool maybeOverrideTrackingScalePriorLocked(
        BootstrapSolution* solution, std::string* reason = nullptr) const;
    bool trackingScaleChangePointPriorSupportedLocked(
        const BootstrapSolution& solution, const ros::Time& latest_stamp,
        std::string* reason = nullptr) const;
    bool maybeActivateAdaptiveSim2TrackingLocked(
        const TrackingScaleLocalShadowDiagnostic& diagnostic,
        const Observation& trigger_observation);
    bool adaptiveSim2EvidenceSupportedLocked(
        const TrackingScaleLocalShadowDiagnostic& diagnostic,
        const Observation& trigger_observation,
        std::string* reason = nullptr) const;
    bool boundedLocalScaleConsensusSupportsGlobalProbeLocked(
        const BootstrapSolution& solution,
        const Observation& trigger_observation,
        double current_scale,
        std::string* reason = nullptr) const;
    void updateTrackingScaleChangeEvidenceLocked(
        const TrackingScaleLocalShadowDiagnostic& diagnostic,
        const Observation& trigger_observation);
    void evaluateBoundedTrackingScaleShadowLocked(
        const std::deque<Observation>& observations,
        const BootstrapSolution& source_solution,
        const Observation& trigger_observation);
    void updateTrackingScaleLocalShadowLocked(
        const Observation& observation);
    void updateLocalPairScalePredictorLocked(
        const Observation& observation);
    void updateLocalPropagationScaleLocked(
        const TrackingScaleLocalShadowDiagnostic& diagnostic,
        const Observation& observation);
    bool updateLocalScaleJumpEvidenceLocked(
        const TrackingScaleLocalShadowDiagnostic& diagnostic,
        const Observation& observation);
    bool resetPropagationScaleFromValidatedShadowLocked(
        const TrackingScaleLocalShadowDiagnostic& diagnostic,
        const Observation& observation);
    double globalScaleReferenceLocked() const;
    BootstrapSolution solveObservationSetLocked(
        std::deque<Observation>* observations, bool allow_scale,
        size_t minimum_unique_tiles_override = 0);
    void resetTrackingScaleProposalLocked(const std::string& reason, bool retain_evidence);
    bool tryFormTrackingScaleProposalLocked(const Observation& observation,
                                            std::string* event_detail);
    bool tryEarlyScaleRecoveryEvidenceLocked(const Observation& observation,
                                             std::string* event_detail);
    bool tryValidatedTrackingScaleUpdateLocked(const Observation& observation,
                                               std::string* event_detail);
    double graphContinuityScoreLocked(
        const std::deque<GraphNode>& nodes,
        double* maximum_translation_error_m,
        double* maximum_yaw_error_deg) const;
    bool tryConsistentRelocalizationLocked(const Observation& observation,
                                           Alignment* alignment_snapshot,
                                           std::string* event_detail);
    struct WindowRecoveryCandidate
    {
        Observation observation;
        uint8_t candidate_source =
            vpr_loose_msgs::LooseVprMeasurement::SOURCE_UNKNOWN;
    };
    void pruneWindowRecoveryCandidatesLocked();
    bool retainWindowRecoveryCandidateLocked(
        const Observation& observation, uint8_t candidate_source,
        const Eigen::Matrix2d& factor_covariance);
    bool tryWindowScaleRelocalizationLocked(
        const Observation& observation, Alignment* alignment_snapshot,
        std::string* event_detail);

    // ROS inputs, normal measurement processing and public/internal outputs.
    void odometryCallback(const nav_msgs::OdometryConstPtr& odometry);
    void queryCallback(const vpr_loose_msgs::LooseVprQueryConstPtr& query);
    void measurementCallback(const vpr_loose_msgs::LooseVprMeasurementConstPtr& measurement);
    void workTimerCallback(const ros::TimerEvent&);
    bool addBootstrapObservationLocked(const Observation& observation, const OdomSample& odometry,
                                       Alignment* alignment_snapshot);
    bool processMeasurement(const vpr_loose_msgs::LooseVprMeasurement& measurement,
                            const OdometryAssociation& odometry_association,
                            uint32_t preceding_matcher_failures,
                            Alignment* alignment_snapshot);
    double sameTileCovarianceInflationLocked(
        const Observation& observation,
        double* delta_sec = nullptr,
        double* baseline_m = nullptr,
        std::size_t* independent_tile_count = nullptr) const;
    Alignment updateSmoothedOutputLocked(
        const OdomSample& current, double target_scale);
    void publishFusionOutputs(const nav_msgs::Odometry& input);
    void publishAlignment(const ros::Time& stamp, const Alignment& alignment) const;

    ros::NodeHandle private_nh_;
    FusionConfig config_;
    FusionPoseGraph pose_graph_;
    FusionBootstrapEstimator bootstrap_estimator_;
    FusionBootstrapEstimator runtime_scale_estimator_;
    FusionRecoveryEstimator recovery_estimator_;
    FusionMeasurementAdapter measurement_adapter_;
    FusionTrajectory trajectory_;
    FusionGeodesy geodesy_;
    FusionOutput output_;
    ros::Subscriber odometry_subscriber_;
    ros::Subscriber query_subscriber_;
    ros::Subscriber measurement_subscriber_;
    ros::Publisher fused_odometry_publisher_;
    ros::Publisher fused_path_publisher_;
    ros::Publisher internal_odometry_publisher_;
    ros::Publisher internal_path_publisher_;
    ros::Publisher alignment_publisher_;
    ros::Publisher status_publisher_;
    ros::Publisher ground_truth_path_publisher_;
    ros::Publisher map_origin_publisher_;
    ros::Timer work_timer_;
    mutable tf2_ros::TransformBroadcaster transform_broadcaster_;

    mutable std::mutex mutex_;
    std::condition_variable optimization_condition_;
    std::thread optimization_thread_;
    bool optimization_shutdown_ = false;
    bool optimization_requested_ = false;
    uint64_t pose_graph_generation_ = 0;
    uint64_t optimization_request_query_id_ = 0;
    ros::Time optimization_request_stamp_;
    std::string optimization_request_tile_id_;
    bool optimization_request_nonlocal_commit_validated_ = false;
    std::ofstream pose_graph_optimization_audit_stream_;
    double pose_graph_optimization_audit_start_sec_ = 0.0;
    double pose_graph_optimization_audit_end_sec_ = 0.0;
    std::deque<OdomSample> odometry_history_;
    std::deque<PendingMeasurement> measurement_queue_;
    std::deque<Observation> bootstrap_observations_;
    TemporalConsistencyReference temporal_consistency_reference_;
    RecoverySearchReference recovery_search_reference_;
    TemporalConsistencyDiagnostic temporal_consistency_diagnostic_;
    QualityEvidenceResult quality_evidence_diagnostic_;
    std::deque<Observation> tracking_scale_observations_;
    std::deque<Observation> tracking_scale_validation_observations_;
    std::deque<Observation> tracking_scale_contradiction_observations_;
    // Diagnostic-only stream of spatially independent absolute observations.
    // It remains independent of the proposal/recovery state machines so local
    // scale observability is measured continuously through probes and recovery.
    std::deque<Observation> tracking_scale_local_shadow_observations_;
    std::deque<Observation> local_pair_scale_observations_;
    std::deque<TrackingScaleChangeEvidence>
        tracking_scale_change_evidence_;
    std::deque<TrackingScaleChangeEvidence>
        local_scale_jump_evidence_;
    std::vector<Observation> tracking_scale_proposal_inliers_;
    std::deque<Observation> global_probe_observations_;
    std::deque<LocalRecoveryObservation> global_probe_local_observations_;
    std::deque<LocalRecoveryObservation>
        global_probe_confirming_observations_;
    std::deque<LocalRecoveryObservation>
        global_probe_contradicting_observations_;
    std::deque<LocalRecoveryObservation> recovery_hint_observations_;
    // Geometry-valid observations remain outside the graph until independent
    // global hold-outs support a joint, per-node-scale recovery transaction.
    std::deque<WindowRecoveryCandidate> window_recovery_candidates_;
    ros::Time window_recovery_first_stamp_;
    std::deque<LocalRecoveryObservation> innovation_rejection_observations_;
    std::deque<LocalRecoveryObservation>
        tracking_health_suspicious_observations_;
    std::deque<Observation> tracking_health_healthy_observations_;
    std::deque<GraphNode> graph_nodes_;
    std::vector<AbsoluteConstraint> absolute_constraints_;
    MarginalizationPrior marginalization_prior_;
    GraphNode frozen_boundary_node_;
    bool frozen_boundary_node_valid_ = false;
    std::unordered_map<std::string, ros::Time> last_tile_constraint_stamp_;
    std::unordered_map<std::string, Eigen::Vector2d>
        last_tile_constraint_camera_position_v_;
    // G_EV is estimated once from a stable, long-baseline position bootstrap
    // and remains immutable for the lifetime of this VIO epoch. alignment_ is
    // the current effective mapping after the graph's implicit local C_k.
    Alignment global_alignment_;
    bool global_alignment_valid_ = false;
    Alignment alignment_;
    Alignment pending_bootstrap_alignment_;
    double pending_bootstrap_scale_ = 1.0;
    bool pending_bootstrap_alignment_valid_ = false;
    int bootstrap_stable_confirmation_count_ = 0;
    SmoothedOutputState smoothed_output_state_;
    // Public path preserves history with tail deduplication and head trimming.
    // Internal path mirrors the revisable fixed-lag graph.
    nav_msgs::Path fused_path_;
    nav_msgs::Path internal_path_;
    nav_msgs::Path frozen_path_;
    ros::Time last_measurement_stamp_;
    ros::Time last_absolute_constraint_stamp_;
    double last_absolute_constraint_distance_m_ = 0.0;
    uint32_t vio_epoch_ = 0;
    bool have_epoch_ = false;
    bool initialized_ = false;

    uint32_t bootstrap_inlier_count_ = 0;
    double bootstrap_baseline_m_ = 0.0;
    double bootstrap_rmse_m_ = std::numeric_limits<double>::quiet_NaN();
    double bootstrap_committed_scale_ = 1.0;
    BootstrapSolveReason bootstrap_diagnostic_reason_ =
        BootstrapSolveReason::kNotEvaluated;
    std::size_t bootstrap_candidate_inlier_count_ = 0;
    std::size_t bootstrap_candidate_unique_tile_count_ = 0;
    double bootstrap_candidate_baseline_m_ = 0.0;
    double bootstrap_candidate_rmse_m_ =
        std::numeric_limits<double>::quiet_NaN();
    bool bootstrap_current_sample_inlier_valid_ = false;
    bool bootstrap_current_sample_inlier_ = false;
    double bootstrap_translation_delta_m_ =
        std::numeric_limits<double>::quiet_NaN();
    double bootstrap_yaw_delta_deg_ =
        std::numeric_limits<double>::quiet_NaN();
    double last_innovation_chi2_ = std::numeric_limits<double>::quiet_NaN();
    uint32_t accepted_measurement_count_ = 0;
    uint32_t rejected_measurement_count_ = 0;
    uint32_t dropped_no_odom_count_ = 0;
    uint32_t matcher_failure_count_ = 0;
    uint32_t consecutive_matcher_failures_ = 0;
    uint32_t consecutive_innovation_rejections_ = 0;
    bool global_recovery_required_ = false;
    bool global_probe_active_ = false;
    bool tracking_scale_global_confirmation_active_ = false;
    bool tracking_health_monitor_armed_ = false;
    bool global_probe_tracking_hypothesis_valid_ = false;
    LocalRecoverySolution global_probe_tracking_hypothesis_;
    bool recovery_output_convergence_active_ = false;
    // Classification of the triggering evidence only; recovery always solves
    // per-node scales, irrespective of the normal-tracking ablation.
    bool recovery_scale_required_ = false;
    PoseGraphOptimizationMode routine_pose_graph_optimization_mode_ =
        PoseGraphOptimizationMode::kSe2;
    // One-shot mode used for the graph assembled at global initialization.
    // It is cleared after the first successful background optimization commit.
    bool initialization_sim2_window_active_ = false;
    bool initialization_window_scale_active_ = false;
    bool adaptive_sim2_tracking_active_ = false;
    ros::Time adaptive_sim2_scale_transition_first_stamp_;
    double adaptive_sim2_latest_log_scale_prior_ =
        std::numeric_limits<double>::quiet_NaN();
    double adaptive_sim2_latest_log_scale_sigma_ =
        std::numeric_limits<double>::quiet_NaN();
    bool tracking_scale_proposal_valid_ = false;
    Alignment tracking_scale_proposal_;
    double tracking_scale_proposal_scale_ = 1.0;
    double tracking_scale_proposal_raw_scale_ =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_raw_sigma_ =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_prior_scale_ =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_prior_sigma_ =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_posterior_sigma_ =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_baseline_m_ =
        std::numeric_limits<double>::quiet_NaN();
    double tracking_scale_proposal_rmse_m_ =
        std::numeric_limits<double>::quiet_NaN();
    ros::Time tracking_scale_proposal_first_stamp_;
    ros::Time tracking_scale_proposal_last_stamp_;
    TrackingScaleLocalShadowDiagnostic tracking_scale_local_shadow_diagnostic_;
    LocalPairScaleDiagnostic local_pair_scale_diagnostic_;
    // Short-horizon scale used only when creating future VIO edges.  It is
    // deliberately separate from scale_belief_* (the long-horizon prior).
    bool local_propagation_scale_valid_ = false;
    double local_propagation_log_scale_ = 0.0;
    double local_propagation_log_scale_variance_ =
        std::numeric_limits<double>::infinity();
    ros::Time local_propagation_scale_stamp_;
    uint64_t local_propagation_scale_query_id_ = 0;
    // Relative-motion anchor used by the SE(2)-only graph path. This state is
    // deliberately outside GraphNode and is never optimized.
    bool metric_predictor_valid_ = false;
    ros::Time metric_predictor_stamp_;
    bool metric_predictor_last_absolute_valid_ = false;
    ros::Time metric_predictor_last_absolute_stamp_;
    Eigen::Vector2d metric_predictor_last_absolute_position_en_ =
        Eigen::Vector2d::Zero();
    bool metric_predictor_anchor_vio_valid_ = false;
    Eigen::Vector2d metric_predictor_anchor_camera_position_v_ =
        Eigen::Vector2d::Zero();
    double metric_predictor_anchor_alignment_yaw_rad_ = 0.0;
    bool scale_jump_last_candidate_valid_ = false;
    double scale_jump_last_candidate_scale_ = 1.0;
    TrackingScaleCommit tracking_scale_commit_;
    PendingTrackingScaleConfirmation pending_tracking_scale_confirmation_;
    std::deque<Observation> tracking_scale_global_support_observations_;
    std::deque<Observation> tracking_scale_current_support_observations_;
    bool tracking_scale_global_anchor_valid_ = false;
    double tracking_scale_global_anchor_scale_ = 1.0;
    bool scale_belief_valid_ = false;
    double scale_belief_log_mean_ = 0.0;
    double scale_belief_log_variance_ = 0.01;
    ros::Time scale_belief_stamp_;

};

}  // namespace loose_vpr_fusion
