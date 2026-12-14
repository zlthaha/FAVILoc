#pragma once

#include "loose_vpr_fusion/fusion_config.h"
#include "loose_vpr_fusion/fusion_types.h"

#include <deque>
#include <vector>

namespace loose_vpr_fusion
{

// Stateless recovery geometry. The fusion state machine owns proposal pools,
// confirmation counters and commit/rollback decisions.
class FusionRecoveryEstimator
{
public:
    explicit FusionRecoveryEstimator(const FusionConfig& config);

    bool observationIsSeparated(
        const std::deque<Observation>& observations,
        const Observation& observation) const;
    double observationBaseline(
        const std::deque<Observation>& observations) const;
    bool innovationRejectionEvidenceSufficient(
        const std::deque<LocalRecoveryObservation>& observations,
        LocalRecoverySolution* solution = nullptr) const;
    bool postRecoveryFailureEvidenceSufficient(
        const std::deque<LocalRecoveryObservation>& observations,
        LocalRecoverySolution* solution = nullptr) const;
    bool shortValidationEvidenceSufficient(
        const std::deque<Observation>& observations) const;
    bool trackingScaleChangeIsMaterial(
        double current_scale, double proposal_scale,
        double proposal_baseline_m) const;
    bool trackingScaleChangeIsGloballyDiscriminable(
        double current_scale, double proposal_scale,
        double proposal_baseline_m,
        bool bounded_local_consensus_supported = false) const;
    ScaleConfirmationEvidence scaleConfirmationEvidence(
        const Observation& observation,
        const Eigen::Vector2d& candidate_prediction,
        const Eigen::Vector2d& current_prediction,
        double covariance_inflation = 1.0) const;
    ScaleConfirmationVote scaleConfirmationVote(
        double candidate_chi2, double current_chi2) const;
    ScaleConfirmationVote accumulatedScaleConfirmationVote(
        double candidate_chi2_sum, double current_chi2_sum,
        bool spatial_support_sufficient) const;
    void appendObservation(
        std::deque<Observation>* observations,
        const Observation& observation) const;

    size_t localMinimumSamples() const;
    double localMinimumBaseline() const;
    double localYawBaseline() const;
    bool localObservationIsSeparated(
        const std::deque<LocalRecoveryObservation>& observations,
        const LocalRecoveryObservation& observation) const;
    void appendLocalObservation(
        std::deque<LocalRecoveryObservation>* observations,
        const LocalRecoveryObservation& observation) const;
    double localBaseline(
        const std::deque<LocalRecoveryObservation>& observations,
        const std::vector<size_t>& indices) const;
    LocalRecoverySolution solveLocal(
        const std::deque<LocalRecoveryObservation>& observations) const;
    // Fit candidates on proposal_observations only and score them on the
    // untouched validation pool. After acceptance, refit the selected model
    // on both pools. Returned inliers index proposal followed by validation;
    // candidate outputs and all validation statistics remain pre-refit.
    LocalRecoverySolution solveLocalValidated(
        const std::deque<LocalRecoveryObservation>& proposal_observations,
        const std::deque<LocalRecoveryObservation>& validation_observations,
        LocalRecoverySolution* translation_candidate = nullptr,
        LocalRecoverySolution* se2_candidate = nullptr,
        LocalModelSelectionDiagnostic* diagnostic = nullptr) const;
    bool localValidationNeedsMoreEvidence(
        const LocalRecoverySolution& translation_candidate,
        const LocalRecoverySolution& se2_candidate,
        bool coherent_contradiction) const;
    bool localYawEstimateIsSignificant(
        const LocalRecoverySolution& solution) const;
    std::vector<RecoveryPositionHypothesis> recoveryPositionHypotheses(
        const std::deque<LocalRecoveryObservation>& observations,
        size_t maximum_hypotheses) const;

    bool localProposalConsistent(
        const Alignment& proposal, bool proposal_estimates_yaw,
        const LocalRecoveryObservation& observation,
        double* residual_m, double* normalized_residual,
        double* residual_log_determinant = nullptr) const;

    bool globalProposalConsistent(
        const Alignment& proposal, double scale,
        double log_scale_variance,
        const rclcpp::Time& reference_stamp,
        const Eigen::Vector2d& reference_camera_position_v,
        const Observation& observation,
        double* residual_m, double* normalized_residual) const;

    double graphContinuityScore(
        const std::deque<GraphNode>& nodes,
        const GraphNode* frozen_boundary,
        double* maximum_translation_error_m,
        double* maximum_yaw_error_deg) const;

private:
    std::vector<size_t> localInliers(
        const std::deque<LocalRecoveryObservation>& observations,
        const Alignment& correction, double* rmse_m) const;
    LocalRecoverySolution solveLocalTranslation(
        const std::deque<LocalRecoveryObservation>& observations) const;
    LocalRecoverySolution solveLocalSe2(
        const std::deque<LocalRecoveryObservation>& observations) const;
    bool annotateValidation(
        const std::deque<LocalRecoveryObservation>& observations,
        LocalRecoverySolution* solution) const;

    FusionBootstrapConfig bootstrap_config_;
    FusionMeasurementConfig measurement_config_;
    FusionRecoveryConfig recovery_config_;
    FusionPoseGraphConfig pose_graph_config_;
};

}  // namespace loose_vpr_fusion
