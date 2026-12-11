#pragma once

#include <builtin_interfaces/msg/duration.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vpr_loose_msgs/msg/loose_vpr_measurement.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <cmath>
#include <string>
#include <vector>

namespace loose_vpr_fusion
{

inline rclcpp::Time fusionTimeFromSeconds(double seconds)
{
    const double whole_seconds = std::floor(seconds);
    const int32_t sec = static_cast<int32_t>(whole_seconds);
    const uint32_t nanosec = static_cast<uint32_t>(
        std::llround((seconds - whole_seconds) * 1.0e9));
    // Humble normalizes a rounded nanosec == 1e9 by carrying into seconds.
    return rclcpp::Time(sec, nanosec, RCL_ROS_TIME);
}

inline double fusionSeconds(const builtin_interfaces::msg::Time& stamp)
{
    return static_cast<double>(stamp.sec) +
        static_cast<double>(stamp.nanosec) * 1.0e-9;
}

inline double fusionSeconds(const builtin_interfaces::msg::Duration& duration)
{
    return static_cast<double>(duration.sec) +
        static_cast<double>(duration.nanosec) * 1.0e-9;
}

constexpr int kGraphStateSize = 4;
constexpr double kMinimumVioTranslationScale = 0.5;
constexpr double kMaximumVioTranslationScale = 2.0;
constexpr int kBootstrapStableConfirmationCount = 3;

enum class PoseGraphOptimizationMode
{
    kTranslationOnly,
    kSe2,
    // SE(2) graph with metric VIO relative edges frozen when each node is
    // appended. The carried log_scale is propagation metadata, not optimized
    // by this mode.
    kSe2FixedEdges,
    // Metric positions/yaw and local outgoing VIO log-scale are optimized
    // together within the active window. Frozen history is never rescaled.
    kLocalScale,
    // Yaw remains frozen. Scale is fixed before a validated change point and
    // follows a random walk toward an independently estimated terminal prior.
    kScaleTransition,
    kSim2
};

// Semantic role of an absolute VPR observation. A role describes how the
// observation is used by Fusion, independently of its wire-level source.
enum class ObservationRole
{
    kUnknown,
    kAnchor,
    kInstantVpr,
    kRecovery
};

inline const char* observationRoleName(ObservationRole role)
{
    switch (role)
    {
        case ObservationRole::kUnknown:
            return "unknown";
        case ObservationRole::kAnchor:
            return "anchor";
        case ObservationRole::kInstantVpr:
            return "instant_vpr";
        case ObservationRole::kRecovery:
            return "recovery";
    }
    return "unknown";
}

enum class OdometryAssociationMode
{
    kNone,
    kExact
};

inline const char* odometryAssociationModeName(OdometryAssociationMode mode)
{
    switch (mode)
    {
        case OdometryAssociationMode::kNone:
            return "none";
        case OdometryAssociationMode::kExact:
            return "exact";
    }
    return "none";
}

enum class ScaleConfirmationVote
{
    kAmbiguous,
    kCandidate,
    kCurrent,
    kNeither
};

enum class TrackingScaleConfirmationResult
{
    kCollecting,
    kCandidateCommitted,
    kCurrentRetained,
    kRecoveryRequested,
    kCommitRejected
};

// Reason reported by the bootstrap estimator for the best available
// hypothesis. This is diagnostic-only; the caller still owns the admission
// and stable-confirmation policy.
enum class BootstrapSolveReason
{
    kNotEvaluated,
    kValid,
    kInsufficientSamples,
    kSampleTooClose,
    kNoPairBaseline,
    kInsufficientRansacSupport,
    kRefinementFailed,
    kInsufficientRefinedInliers,
    kInsufficientUniqueTiles,
    kBaselineTooShort,
    kRmseTooLarge,
    kNewestSampleNotInlier,
    kUnstableAlignment,
    kWaitingForStableConfirmation,
    kInitialized
};

inline const char* bootstrapSolveReasonName(BootstrapSolveReason reason)
{
    switch (reason)
    {
        case BootstrapSolveReason::kNotEvaluated:
            return "not_evaluated";
        case BootstrapSolveReason::kValid:
            return "valid";
        case BootstrapSolveReason::kInsufficientSamples:
            return "insufficient_samples";
        case BootstrapSolveReason::kSampleTooClose:
            return "sample_too_close";
        case BootstrapSolveReason::kNoPairBaseline:
            return "no_pair_baseline";
        case BootstrapSolveReason::kInsufficientRansacSupport:
            return "insufficient_ransac_support";
        case BootstrapSolveReason::kRefinementFailed:
            return "refinement_failed";
        case BootstrapSolveReason::kInsufficientRefinedInliers:
            return "insufficient_refined_inliers";
        case BootstrapSolveReason::kInsufficientUniqueTiles:
            return "insufficient_unique_tiles";
        case BootstrapSolveReason::kBaselineTooShort:
            return "baseline_too_short";
        case BootstrapSolveReason::kRmseTooLarge:
            return "rmse_too_large";
        case BootstrapSolveReason::kNewestSampleNotInlier:
            return "newest_sample_not_inlier";
        case BootstrapSolveReason::kUnstableAlignment:
            return "unstable_alignment";
        case BootstrapSolveReason::kWaitingForStableConfirmation:
            return "waiting_for_stable_confirmation";
        case BootstrapSolveReason::kInitialized:
            return "initialized";
    }
    return "unknown";
}

// Per-sample likelihood evidence used to compare the current and candidate
// metric scales during an isolated global confirmation probe.
struct ScaleConfirmationEvidence
{
    bool valid = false;
    double candidate_residual_m = std::numeric_limits<double>::quiet_NaN();
    double current_residual_m = std::numeric_limits<double>::quiet_NaN();
    double candidate_chi2 = std::numeric_limits<double>::quiet_NaN();
    double current_chi2 = std::numeric_limits<double>::quiet_NaN();
    // Positive values favor the candidate: current_chi2 - candidate_chi2.
    double chi2_difference = std::numeric_limits<double>::quiet_NaN();
    ScaleConfirmationVote vote = ScaleConfirmationVote::kNeither;
};

inline const char* poseGraphOptimizationModeName(PoseGraphOptimizationMode mode)
{
    switch (mode)
    {
        case PoseGraphOptimizationMode::kTranslationOnly:
            return "translation-only";
        case PoseGraphOptimizationMode::kSe2:
            return "SE(2)";
        case PoseGraphOptimizationMode::kSe2FixedEdges:
            return "SE(2)-fixed-edges";
        case PoseGraphOptimizationMode::kLocalScale:
            return "local-scale-window";
        case PoseGraphOptimizationMode::kScaleTransition:
            return "scale-transition";
        case PoseGraphOptimizationMode::kSim2:
            return "Sim(2)";
    }
    return "unknown";
}

struct OdomSample
{
    // ROS message timestamps use ROS time even when use_sim_time is false.
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    Eigen::Vector3d position_v;
    Eigen::Quaterniond orientation_vb;
};

struct OdometryAssociation
{
    OdomSample sample;
    OdometryAssociationMode mode = OdometryAssociationMode::kNone;
    rclcpp::Time exposure_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time target_stamp{0, 0, RCL_ROS_TIME};
    double interpolation_fraction =
        std::numeric_limits<double>::quiet_NaN();
    double bracket_span_sec = std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d linear_velocity_v = Eigen::Vector3d::Zero();
    bool linear_velocity_valid = false;
};

struct Alignment
{
    Eigen::Vector3d state = Eigen::Vector3d::Zero();  // [east_m, north_m, yaw_rad]
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
};

// Causal public output state. The pose graph may revise its active history at
// any time, whereas this state propagates each VIO increment once and only
// approaches the newest graph pose over subsequent odometry samples.
struct SmoothedOutputState
{
    bool valid = false;
    OdomSample source_odometry;
    Eigen::Vector2d position_en = Eigen::Vector2d::Zero();
    double yaw_rad = 0.0;
    double vio_translation_scale = 1.0;
};

struct Observation
{
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    // VIO sample used to construct camera_position_v. Keeping this separate
    // from the VPR exposure stamp lets bootstrap constraints be attached to
    // the correct historical graph node after the epoch is initialized.
    rclcpp::Time odometry_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time exposure_stamp{0, 0, RCL_ROS_TIME};
    uint64_t query_id = 0;
    std::string tile_id;
    ObservationRole role = ObservationRole::kUnknown;
    OdometryAssociationMode odometry_association_mode =
        OdometryAssociationMode::kNone;
    double timestamp_uncertainty_sec = 0.0;
    double interpolation_fraction =
        std::numeric_limits<double>::quiet_NaN();
    double interpolation_bracket_sec =
        std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d linear_velocity_v = Eigen::Vector3d::Zero();
    bool linear_velocity_valid = false;
    Eigen::Matrix2d delay_covariance_en = Eigen::Matrix2d::Zero();
    // Exact extrinsic snapshot used to construct camera_position_v. Kept for
    // search-only propagation of that same physical camera from later VIO.
    Eigen::Vector3d body_to_camera_translation = Eigen::Vector3d::Zero();
    Eigen::Vector2d camera_position_v;
    Eigen::Vector2d camera_offset_body_heading;
    Eigen::Vector2d map_position_en;
    // Matcher-reported horizontal covariance rotated from the measurement's
    // local ENU tangent plane into the Fusion ENU origin; no Fusion floor.
    Eigen::Matrix2d matcher_covariance_en = Eigen::Matrix2d::Zero();
    // Covariance used by the estimator before any repeated-tile inflation.
    // It equals matcher_covariance_en plus the configured minimum sigma floor.
    Eigen::Matrix2d covariance_en = Eigen::Matrix2d::Zero();
};

// Last spatially independent absolute observation trusted by the graph.  It
// anchors a diagnostic comparison that is independent of local graph pose
// corrections.
struct TemporalConsistencyReference
{
    bool valid = false;
    Observation observation;
    Eigen::Matrix2d effective_covariance_en = Eigen::Matrix2d::Zero();
    double vio_translation_scale = 1.0;
};

// Retrieval-only absolute camera reference. Its saved yaw/scale are held
// fixed while evidence is quarantined; the pose graph retains all of its
// independently optimized, time-varying node scales.
struct RecoverySearchReference
{
    bool valid = false;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    Eigen::Vector2d camera_position_v = Eigen::Vector2d::Zero();
    Eigen::Vector2d body_position_v = Eigen::Vector2d::Zero();
    Eigen::Vector2d camera_position_en = Eigen::Vector2d::Zero();
    Eigen::Vector3d body_to_camera_translation = Eigen::Vector3d::Zero();
    double alignment_yaw_rad = 0.0;
    double vio_translation_scale = 1.0;
};

// Compares the measured map displacement with the displacement predicted from
// fixed G_EV yaw and raw VIO camera motion.  It is diagnostic-only.
struct TemporalConsistencyDiagnostic
{
    bool evaluated = false;
    uint64_t query_id = 0;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    bool reference_valid = false;
    uint64_t reference_query_id = 0;
    rclcpp::Time reference_stamp{0, 0, RCL_ROS_TIME};
    double baseline_m = std::numeric_limits<double>::quiet_NaN();
    bool baseline_sufficient = false;
    Eigen::Vector2d residual_en = Eigen::Vector2d::Zero();
    double residual_m = std::numeric_limits<double>::quiet_NaN();
    double chi2 = std::numeric_limits<double>::quiet_NaN();
    bool consistent = false;
};

// Diagnostic-only estimate over the newest bounded VIO path interval.  It is
// computed beside the existing tracking-scale transaction and never changes
// admission, recovery, graph optimization, or the active propagation scale.
struct TrackingScaleLocalShadowDiagnostic
{
    bool evaluated = false;
    bool valid = false;
    uint64_t query_id = 0;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    std::size_t sample_count = 0;
    std::size_t unique_tile_count = 0;
    double scale = std::numeric_limits<double>::quiet_NaN();
    double raw_scale = std::numeric_limits<double>::quiet_NaN();
    double raw_log_scale_sigma = std::numeric_limits<double>::quiet_NaN();
    double posterior_sigma = std::numeric_limits<double>::quiet_NaN();
    double baseline_m = std::numeric_limits<double>::quiet_NaN();
    double path_length_m = std::numeric_limits<double>::quiet_NaN();
    double time_span_sec = std::numeric_limits<double>::quiet_NaN();
    double rmse_m = std::numeric_limits<double>::quiet_NaN();
    double maximum_path_length_m = std::numeric_limits<double>::quiet_NaN();
    double source_baseline_m = std::numeric_limits<double>::quiet_NaN();
    double source_path_length_m = std::numeric_limits<double>::quiet_NaN();
    double local_vs_source_drift_m = std::numeric_limits<double>::quiet_NaN();
    // Residual of the newest observation against the fitted local Sim(2)
    // transform.  A low aggregate RMSE is insufficient when the newest
    // sample has already left the model's support.
    double latest_observation_residual_m =
        std::numeric_limits<double>::quiet_NaN();
    bool latest_observation_inlier = false;
};

struct LocalPairScaleDiagnostic
{
    bool evaluated = false;
    bool valid = false;
    uint64_t query_id = 0;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    std::size_t geometric_pair_count = 0;
    std::size_t covariance_rejected_count = 0;
    std::size_t sample_count = 0;
    double median_scale = std::numeric_limits<double>::quiet_NaN();
    double log_mad = std::numeric_limits<double>::quiet_NaN();
    double minimum_baseline_sigma = std::numeric_limits<double>::quiet_NaN();
    double propagated_scale = std::numeric_limits<double>::quiet_NaN();
};

// A temporally persistent, spatially separated local-scale change-point
// witness.  These witnesses are deliberately kept outside the graph and the
// recovery state machine; they only decide whether the next scale solve may
// use the existing broad initial-scale prior.
struct TrackingScaleChangeEvidence
{
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    Eigen::Vector2d camera_position_v = Eigen::Vector2d::Zero();
    std::string tile_id;
    double raw_scale = std::numeric_limits<double>::quiet_NaN();
    double raw_log_scale_variance = std::numeric_limits<double>::infinity();
    double baseline_m = std::numeric_limits<double>::quiet_NaN();
    double rmse_m = std::numeric_limits<double>::quiet_NaN();
    std::size_t unique_tile_count = 0;
};

struct PendingMeasurement
{
    vpr_loose_msgs::msg::LooseVprMeasurement::ConstSharedPtr measurement;
    uint32_t preceding_matcher_failures = 0;
};

struct LocalRecoveryObservation
{
    Observation observation;
    Eigen::Vector2d predicted_camera_position_en = Eigen::Vector2d::Zero();
};

struct LocalRecoverySolution
{
    bool valid = false;
    bool estimates_yaw = false;
    Alignment correction;
    std::vector<size_t> inliers;
    double baseline_m = 0.0;
    double rmse_m = std::numeric_limits<double>::quiet_NaN();
    // Held-out validation statistics used to select translation vs. SE(2).
    size_t validation_inlier_count = 0;
    double validation_baseline_m = 0.0;
    double validation_rmse_m = std::numeric_limits<double>::quiet_NaN();
    size_t validation_statistic_count = 0;
    double validation_chi2_sum = std::numeric_limits<double>::quiet_NaN();
    double validation_mean_chi2 = std::numeric_limits<double>::quiet_NaN();
    double validation_nll = std::numeric_limits<double>::quiet_NaN();
    double yaw_sigma_raw_rad = std::numeric_limits<double>::quiet_NaN();
};

// Diagnostic-only explanation of translation versus SE(2) recovery selection.
struct LocalModelSelectionDiagnostic
{
    bool evaluated = false;
    uint64_t query_id = 0;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    std::string selected_model = "none";
    std::string reason = "not_evaluated";
    size_t validation_sample_count = 0;
    size_t validation_unique_tile_count = 0;
    double validation_effective_tile_count = 0.0;
    bool translation_valid = false;
    bool se2_valid = false;
    bool se2_yaw_significant = false;
    bool se2_rmse_margin_met = false;
    double se2_yaw_deg = std::numeric_limits<double>::quiet_NaN();
    double se2_yaw_sigma_raw_deg = std::numeric_limits<double>::quiet_NaN();
    double se2_yaw_sigma_final_deg = std::numeric_limits<double>::quiet_NaN();
    double rmse_improvement_m = std::numeric_limits<double>::quiet_NaN();
    double required_rmse_improvement_m =
        std::numeric_limits<double>::quiet_NaN();
    LocalRecoverySolution translation;
    LocalRecoverySolution se2;
};

// Quarantined translation hypothesis derived from sparse global-retrieval
// observations. It may guide candidate ordering, but never updates the graph.
struct RecoveryPositionHypothesis
{
    Eigen::Vector2d correction_en = Eigen::Vector2d::Zero();
    Eigen::Matrix2d covariance_en = Eigen::Matrix2d::Zero();
    size_t support_count = 0;
    double support_baseline_m = 0.0;
    double rmse_m = std::numeric_limits<double>::quiet_NaN();
    rclcpp::Time latest_stamp{0, 0, RCL_ROS_TIME};
};

struct GraphNode
{
    OdomSample odometry;
    // The map remains metric. log_scale only corrects the VIO translation
    // increment from this node to the next one.
    std::array<double, kGraphStateSize> global_pose{{0.0, 0.0, 0.0, 0.0}};
    // Metric relative translation for the incoming edge. In SE(2)-fixed-edge
    // mode this is computed once using the external propagation scale and is
    // never re-scaled by graph optimization or subsequent scale updates.
    Eigen::Vector2d incoming_translation_m = Eigen::Vector2d::Zero();
    bool incoming_edge_valid = false;
    // body [east, north, yaw, log(VIO translation scale)]
    double cumulative_distance_m = 0.0;
};

struct AbsoluteConstraint
{
    size_t node_index = 0;
    uint64_t query_id = 0;
    std::string tile_id;
    uint8_t candidate_source =
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_UNKNOWN;
    ObservationRole role = ObservationRole::kUnknown;
    Eigen::Vector2d camera_offset_body_heading;
    Eigen::Vector2d map_position_en;
    Eigen::Matrix2d covariance_en;
};

// Gaussian prior left on the first active graph node after older nodes have
// been marginalized. The residual is linearized in local tangent coordinates
// [east, north, yaw, log_scale] about linearization_point.
struct MarginalizationPrior
{
    bool valid = false;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    Eigen::Vector4d linearization_point = Eigen::Vector4d::Zero();
    Eigen::Matrix4d information = Eigen::Matrix4d::Zero();
    Eigen::Vector4d gradient = Eigen::Vector4d::Zero();
};

struct RawGroundTruthPose
{
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    Eigen::Vector3d position_ecef;
    Eigen::Quaterniond orientation_ecef_body;
};

struct BootstrapSolution
{
    bool valid = false;
    BootstrapSolveReason reason = BootstrapSolveReason::kNotEvaluated;
    Alignment alignment;
    double scale = 1.0;
    // Local Gaussian approximation in log(scale). The raw fields retain the
    // visual-only Procrustes likelihood; recovery may replace scale and
    // log_scale_variance with their MAP posterior under the existing scale
    // belief without changing RANSAC's data-driven inlier selection.
    double log_scale_variance = std::numeric_limits<double>::infinity();
    double raw_scale = 1.0;
    double raw_log_scale_variance = std::numeric_limits<double>::infinity();
    double prior_scale = std::numeric_limits<double>::quiet_NaN();
    double prior_log_scale_variance = std::numeric_limits<double>::infinity();
    std::vector<size_t> inliers;
    double baseline_m = 0.0;
    double rmse_m = std::numeric_limits<double>::quiet_NaN();
    // Metrics for the best provisional hypothesis, including invalid ones.
    // They make bootstrap rejection reasons observable without changing the
    // estimator's acceptance behavior.
    std::size_t candidate_inlier_count = 0;
    std::size_t candidate_unique_tile_count = 0;
    double candidate_baseline_m = 0.0;
    double candidate_rmse_m = std::numeric_limits<double>::quiet_NaN();
};

// A fully validated predicted-source scale solution held outside the graph
// while position-independent global retrieval distinguishes it from the
// currently active scale. Neither hypothesis may change the graph meanwhile.
struct PendingTrackingScaleConfirmation
{
    bool valid = false;
    BootstrapSolution solution;
    std::deque<Observation> evidence_observations;
    double proposal_raw_scale = std::numeric_limits<double>::quiet_NaN();
    double validation_raw_scale = std::numeric_limits<double>::quiet_NaN();
    double anchor_scale = 1.0;
    Observation trigger_observation;
    double candidate_chi2_sum = 0.0;
    double current_chi2_sum = 0.0;
    std::size_t likelihood_sample_count = 0;
};

struct TrackingScaleNodeSnapshot
{
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    double log_scale = 0.0;
};

// Snapshot of the most recent scale-interval commit. It permits one
// conservative rollback when later, non-overlapping long-baseline evidence
// favors the previously active scale.
struct TrackingScaleCommit
{
    bool valid = false;
    double previous_log_scale = 0.0;
    double committed_log_scale = 0.0;
    bool previous_belief_valid = false;
    double previous_belief_log_mean = 0.0;
    double previous_belief_log_variance = 0.01;
    rclcpp::Time previous_belief_stamp{0, 0, RCL_ROS_TIME};
    std::vector<Eigen::Vector2d> evidence_camera_positions_v;
    std::vector<TrackingScaleNodeSnapshot> previous_node_scales;
    rclcpp::Time evidence_first_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time evidence_last_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time active_first_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time installed_through_stamp{0, 0, RCL_ROS_TIME};
    bool evidence_start_truncated = false;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    uint64_t query_id = 0;
};

struct PoseGraphOptimizationSnapshot
{
    std::deque<GraphNode> graph_nodes;
    std::vector<AbsoluteConstraint> absolute_constraints;
    MarginalizationPrior marginalization_prior;
    PoseGraphOptimizationMode optimization_mode =
        PoseGraphOptimizationMode::kSe2;
    uint32_t vio_epoch = 0;
    uint64_t graph_generation = 0;
    uint64_t request_query_id = 0;
    rclcpp::Time request_stamp{0, 0, RCL_ROS_TIME};
    std::string request_tile_id;
    // Independently validated relative-motion or persistent scale evidence
    // may authorize a correction larger than the routine single-update
    // continuity budget. Measurement admission remains outside the optimizer;
    // this flag only controls snapshot commit.
    bool nonlocal_commit_validated = false;
    // The first optimization after bootstrap is a one-shot per-node Sim(2)
    // solve.  Keep this bit with the snapshot so an asynchronous solve cannot
    // accidentally apply initialization-only gauge handling to later solves.
    bool initialization_sim2_window = false;
    // Parameters for the production scale-transition solve.  They are copied
    // atomically with the graph so an asynchronous solve cannot use a stale
    // transition boundary or scale prior.
    double latest_log_scale_prior =
        std::numeric_limits<double>::quiet_NaN();
    double latest_log_scale_sigma =
        std::numeric_limits<double>::quiet_NaN();
    rclcpp::Time scale_transition_first_stamp{0, 0, RCL_ROS_TIME};
    double scale_transition_random_walk_per_sqrt_s =
        std::numeric_limits<double>::quiet_NaN();
};

}  // namespace loose_vpr_fusion
