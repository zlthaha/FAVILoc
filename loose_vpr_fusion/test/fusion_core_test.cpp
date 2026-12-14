#include "loose_vpr_fusion/fusion_bootstrap.h"
#include "loose_vpr_fusion/fusion_measurement.h"
#include "loose_vpr_fusion/fusion_output.h"
#include "loose_vpr_fusion/fusion_pair_scale.h"
#include "loose_vpr_fusion/fusion_pose_graph.h"
#include "loose_vpr_fusion/fusion_quality_evidence.h"
#include "loose_vpr_fusion/fusion_recovery.h"
#include "loose_vpr_fusion/fusion_trajectory.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <limits>
#include <string>

namespace loose_vpr_fusion
{
namespace
{

Observation makeObservation(
    double x_v, double y_v, double x_m, double y_m,
    const std::string& tile_id, double stamp)
{
    Observation observation;
    observation.stamp = fusionTimeFromSeconds(stamp);
    observation.tile_id = tile_id;
    observation.camera_position_v = Eigen::Vector2d(x_v, y_v);
    observation.map_position_en = Eigen::Vector2d(x_m, y_m);
    observation.covariance_en = Eigen::Matrix2d::Identity();
    return observation;
}

Observation makePairScaleObservation(
    double x_v, double x_map, double variance, double stamp)
{
    Observation observation = makeObservation(x_v, 0.0, x_map, 0.0, "tile", stamp);
    observation.matcher_covariance_en = variance * Eigen::Matrix2d::Identity();
    return observation;
}

GraphNode makeGraphNode(double stamp, double log_scale)
{
    GraphNode node;
    node.odometry.stamp = fusionTimeFromSeconds(stamp);
    node.odometry.position_v = Eigen::Vector3d(stamp, 0.0, 0.0);
    node.odometry.orientation_vb = Eigen::Quaterniond::Identity();
    node.global_pose = {{stamp, 0.0, 0.0, log_scale}};
    return node;
}

TEST(FusionTimeTest, DefaultStateStampsShareTheMessageClock)
{
    const rclcpp::Time message_stamp(builtin_interfaces::msg::Time{});
    const OdomSample odometry;
    const Observation observation;
    const RecoverySearchReference reference;
    const MarginalizationPrior prior;
    const TrackingScaleCommit commit;
    const PoseGraphOptimizationSnapshot snapshot;

    EXPECT_EQ(RCL_ROS_TIME, odometry.stamp.get_clock_type());
    EXPECT_EQ(message_stamp, odometry.stamp);
    EXPECT_EQ(message_stamp, observation.stamp);
    EXPECT_EQ(message_stamp, observation.odometry_stamp);
    EXPECT_EQ(message_stamp, observation.exposure_stamp);
    EXPECT_EQ(message_stamp, reference.stamp);
    EXPECT_EQ(message_stamp, prior.stamp);
    EXPECT_EQ(message_stamp, commit.evidence_first_stamp);
    EXPECT_EQ(message_stamp, snapshot.request_stamp);
}

TEST(FusionTimeTest, PreservesFractionalSeconds)
{
    const rclcpp::Time stamp = fusionTimeFromSeconds(12.345678901);
    const builtin_interfaces::msg::Time message_stamp = stamp;

    EXPECT_EQ(RCL_ROS_TIME, stamp.get_clock_type());
    EXPECT_EQ(12, message_stamp.sec);
    EXPECT_EQ(345678901u, message_stamp.nanosec);
}

TEST(FusionTimeTest, NormalizesRoundedNanosecondCarry)
{
    const rclcpp::Time stamp = fusionTimeFromSeconds(12.9999999996);
    const builtin_interfaces::msg::Time message_stamp = stamp;

    EXPECT_EQ(fusionTimeFromSeconds(13.0), stamp);
    EXPECT_EQ(13, message_stamp.sec);
    EXPECT_EQ(0u, message_stamp.nanosec);
}

TEST(FusionConfigTest, DerivesShorterRuntimeScaleBaseline)
{
    FusionConfig config;
    config.bootstrap.min_baseline_m = 100.0;
    config.bootstrap.min_pair_baseline_m = 5.0;
    config.bootstrap.min_sample_separation_m = 2.5;
    config.recovery.max_distance_without_absolute_m = 120.0;

    EXPECT_DOUBLE_EQ(runtimeScaleBaselineM(config), 60.0);
}

TEST(FusionConfigTest, RuntimeScaleBaselineIsCappedByEpochBootstrap)
{
    FusionConfig config;
    config.bootstrap.min_baseline_m = 40.0;
    config.bootstrap.min_pair_baseline_m = 5.0;
    config.bootstrap.min_sample_separation_m = 2.5;
    config.recovery.max_distance_without_absolute_m = 120.0;

    EXPECT_DOUBLE_EQ(runtimeScaleBaselineM(config), 40.0);
}

TEST(FusionConfigTest, RuntimeScaleBaselineRespectsGeometryFloor)
{
    FusionConfig config;
    config.bootstrap.min_baseline_m = 100.0;
    config.bootstrap.min_pair_baseline_m = 6.0;
    config.bootstrap.min_sample_separation_m = 4.0;
    config.recovery.max_distance_without_absolute_m = 20.0;

    EXPECT_DOUBLE_EQ(runtimeScaleBaselineM(config), 16.0);
}

TEST(LocalPairScaleTest, CovarianceWeightsScaleEstimateButUnweightedMadChecksConsensus)
{
    FusionPoseGraphConfig config;
    config.local_pair_scale_min_samples = 3;
    config.local_pair_scale_history_size = 5;
    config.local_pair_scale_min_vio_delta_m = 0.5;
    config.local_pair_scale_min_map_delta_m = 2.0;
    config.local_pair_scale_min_baseline_sigma = 1.5;
    config.local_pair_scale_max_log_mad = 0.20;

    const Observation current = makePairScaleObservation(10.0, 100.0, 0.01, 4.0);
    std::deque<Observation> history;
    history.push_back(makePairScaleObservation(0.0, 80.0, 0.01, 1.0));
    history.push_back(makePairScaleObservation(2.0, 83.2, 0.01, 2.0));
    history.push_back(makePairScaleObservation(4.0, 86.8, 0.01, 3.0));
    // The lowest-scale pair has much better map-position precision; the
    // other two remain eligible but receive less weight.
    history[0].matcher_covariance_en = 156.24 * Eigen::Matrix2d::Identity();
    history[1].matcher_covariance_en = 0.01 * Eigen::Matrix2d::Identity();
    history[2].matcher_covariance_en = 68.0525 * Eigen::Matrix2d::Identity();

    const LocalPairScaleEstimate estimate = estimateLocalPairScale(
        current, history, config, 0.1, 10.0);
    EXPECT_TRUE(estimate.valid);
    EXPECT_EQ(estimate.sample_count, 3u);
    EXPECT_EQ(estimate.geometric_pair_count, 3u);
    EXPECT_EQ(estimate.covariance_rejected_count, 0u);
    EXPECT_NEAR(estimate.weighted_median_scale, 2.1, 1e-9);
    EXPECT_NEAR(estimate.log_mad, std::log(2.2 / 2.1), 1e-9);
}

TEST(LocalPairScaleTest, RejectsPairsWhoseMapBaselineIsTooUncertain)
{
    FusionPoseGraphConfig config;
    config.local_pair_scale_min_samples = 3;
    config.local_pair_scale_history_size = 5;
    config.local_pair_scale_min_vio_delta_m = 0.5;
    config.local_pair_scale_min_map_delta_m = 2.0;
    config.local_pair_scale_min_baseline_sigma = 1.5;
    config.local_pair_scale_max_log_mad = 0.20;

    const Observation current = makePairScaleObservation(10.0, 30.0, 300.0, 4.0);
    std::deque<Observation> history;
    history.push_back(makePairScaleObservation(0.0, 0.0, 300.0, 1.0));
    history.push_back(makePairScaleObservation(2.0, 10.0, 300.0, 2.0));
    history.push_back(makePairScaleObservation(4.0, 20.0, 300.0, 3.0));

    const LocalPairScaleEstimate estimate = estimateLocalPairScale(
        current, history, config, 0.1, 10.0);
    EXPECT_FALSE(estimate.valid);
    EXPECT_EQ(estimate.sample_count, 0u);
    EXPECT_EQ(estimate.geometric_pair_count, 3u);
    EXPECT_EQ(estimate.covariance_rejected_count, 3u);
    EXPECT_TRUE(std::isnan(estimate.minimum_baseline_sigma));
}

TEST(LocalPairScaleTest, InconsistentPairScalesFailConsensus)
{
    FusionPoseGraphConfig config;
    config.local_pair_scale_min_samples = 3;
    config.local_pair_scale_history_size = 5;
    config.local_pair_scale_min_vio_delta_m = 0.5;
    config.local_pair_scale_min_map_delta_m = 2.0;
    config.local_pair_scale_min_baseline_sigma = 1.5;
    config.local_pair_scale_max_log_mad = 0.20;

    const Observation current = makePairScaleObservation(10.0, 100.0, 0.01, 4.0);
    std::deque<Observation> history;
    history.push_back(makePairScaleObservation(0.0, 90.0, 0.01, 1.0));
    history.push_back(makePairScaleObservation(2.0, 70.0, 0.01, 2.0));
    history.push_back(makePairScaleObservation(4.0, 40.0, 0.01, 3.0));

    const LocalPairScaleEstimate estimate = estimateLocalPairScale(
        current, history, config, 0.1, 10.0);
    EXPECT_FALSE(estimate.valid);
    EXPECT_EQ(estimate.sample_count, 3u);
    EXPECT_GT(estimate.log_mad, config.local_pair_scale_max_log_mad);
}

TEST(FusionOutputTest, DiagnosticHeaderMatchesRecordColumnCount)
{
    const std::string path =
        "/tmp/loose_vpr_fusion_diagnostic_columns.tsv";
    FusionOutputConfig config;
    config.diagnostics_file = path;
    {
        FusionOutput output;
        output.initialize(config);
        FusionDiagnosticRecord record;
        output.writeDiagnostic(record);
    }

    std::ifstream stream(path.c_str());
    ASSERT_TRUE(stream.is_open());
    std::string header;
    std::string row;
    ASSERT_TRUE(static_cast<bool>(std::getline(stream, header)));
    ASSERT_TRUE(static_cast<bool>(std::getline(stream, row)));
    EXPECT_EQ(std::count(header.begin(), header.end(), '\t'),
              std::count(row.begin(), row.end(), '\t'));
}

TEST(FusionQualityEvidenceTest, AcceptsStrongPredictionWithTemporalSupport)
{
    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    measurement.status =
        vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID;
    measurement.raw_match_count = 60;
    measurement.inlier_count = 40;
    measurement.inlier_ratio = 0.5f;
    measurement.reprojection_rmse_px = 2.0f;
    measurement.inlier_coverage = 0.20f;
    measurement.retrieval_margin = 0.01f;
    measurement.fused_prediction_valid = true;
    measurement.predicted_tile_distance_m = 10.0;

    TemporalConsistencyDiagnostic temporal;
    temporal.evaluated = true;
    temporal.reference_valid = true;
    temporal.consistent = true;
    const QualityEvidenceResult result =
        evaluateQualityEvidence(measurement, temporal);
    EXPECT_TRUE(result.evaluated);
    EXPECT_TRUE(result.geometry_pass);
    EXPECT_EQ(result.primary_votes, 3);
    EXPECT_EQ(result.score, 6);
    EXPECT_TRUE(result.pass);
}

TEST(FusionQualityEvidenceTest, RejectsWeakPrimaryEvidence)
{
    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    measurement.status =
        vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID;
    measurement.raw_match_count = 20;
    measurement.inlier_count = 15;
    measurement.inlier_ratio = 0.3f;
    measurement.reprojection_rmse_px = 3.0f;
    measurement.inlier_coverage = 0.03f;
    measurement.fused_prediction_valid = true;
    measurement.predicted_tile_distance_m = 10.0;

    const QualityEvidenceResult result =
        evaluateQualityEvidence(measurement, TemporalConsistencyDiagnostic());
    EXPECT_TRUE(result.geometry_pass);
    EXPECT_EQ(result.primary_votes, 0);
    EXPECT_FALSE(result.pass);
}

TEST(FusionQualityEvidenceTest, TreatsMissingContextAsNeutral)
{
    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    measurement.status =
        vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID;
    measurement.raw_match_count = 60;
    measurement.inlier_count = 40;
    measurement.inlier_ratio = 0.5f;
    measurement.reprojection_rmse_px = 2.0f;
    measurement.inlier_coverage = 0.20f;
    measurement.retrieval_margin =
        std::numeric_limits<float>::quiet_NaN();

    const QualityEvidenceResult result =
        evaluateQualityEvidence(measurement, TemporalConsistencyDiagnostic());
    EXPECT_EQ(result.primary_votes, 3);
    EXPECT_EQ(result.score, 3);
    EXPECT_FALSE(result.retrieval_margin_known);
    EXPECT_FALSE(result.temporal_known);
    EXPECT_FALSE(result.prediction_known);
    EXPECT_FALSE(result.pass);
    EXPECT_DOUBLE_EQ(qualityEvidenceCovarianceInflation(result), 1.0);
}

TEST(FusionQualityEvidenceTest, SoftInflationIsBoundedAndMonotonic)
{
    QualityEvidenceResult strong;
    strong.evaluated = true;
    strong.pass = true;
    EXPECT_DOUBLE_EQ(qualityEvidenceCovarianceInflation(strong), 1.0);

    QualityEvidenceResult weak;
    weak.evaluated = true;
    weak.geometry_pass = true;
    weak.pass = false;
    weak.score = 2;
    const double weak_inflation = qualityEvidenceCovarianceInflation(weak);

    QualityEvidenceResult weaker = weak;
    weaker.score = 0;
    const double weaker_inflation =
        qualityEvidenceCovarianceInflation(weaker);
    EXPECT_GT(weak_inflation, 1.0);
    EXPECT_LE(weak_inflation, 1.25);
    EXPECT_GE(weaker_inflation, weak_inflation);
    EXPECT_DOUBLE_EQ(qualityEvidenceCovarianceInflation(
                         QualityEvidenceResult()), 1.0);
}

TEST(FusionMeasurementTest, AdaptiveSameTileInflationRequiresJointEvidence)
{
    FusionMeasurementConfig config;
    config.same_tile_covariance_inflation = 4.0;
    config.adaptive_same_tile_min_inflation = 3.5;
    config.same_tile_min_interval_sec = 2.0;
    config.adaptive_same_tile_inflation_enabled = true;

    // Time and VIO displacement alone do not establish independent map
    // evidence for observations from the same satellite tile.
    EXPECT_DOUBLE_EQ(adaptiveSameTileCovarianceInflation(
                         config, 20.0, 100.0, 0), 4.0);

    const double limited_evidence = adaptiveSameTileCovarianceInflation(
        config, 2.0, 10.0, 1);
    const double strong_evidence = adaptiveSameTileCovarianceInflation(
        config, 20.0, 100.0, 4);
    EXPECT_GT(limited_evidence, strong_evidence);
    EXPECT_GE(strong_evidence, 3.5);
    EXPECT_LE(limited_evidence, 4.0);

    config.adaptive_same_tile_inflation_enabled = false;
    EXPECT_DOUBLE_EQ(adaptiveSameTileCovarianceInflation(
                         config, 6.0, 30.0, 3), 4.0);
}

TEST(FusionBootstrapEstimatorTest, RecoversMetricSe2Alignment)
{
    FusionConfig config;
    config.bootstrap.min_samples = 4;
    config.bootstrap.min_unique_tiles = 2;
    config.bootstrap.min_pair_baseline_m = 2.0;
    config.bootstrap.min_baseline_m = 10.0;
    config.bootstrap.ransac_threshold_m = 0.5;
    config.bootstrap.max_rmse_m = 0.2;
    config.bootstrap.translation_sigma_floor_m = 0.1;
    config.bootstrap.yaw_sigma_floor_deg = 0.1;
    FusionBootstrapEstimator estimator(config);

    const double yaw = loose_vpr_common::degreesToRadians(25.0);
    const Eigen::Vector2d translation(40.0, -15.0);
    const Eigen::Vector2d positions[] = {
        {0.0, 0.0}, {4.0, 2.0}, {8.0, -1.0}, {12.0, 3.0},
        {16.0, 0.5}, {20.0, -2.0}};
    std::deque<Observation> observations;
    for (size_t index = 0; index < 6; ++index)
    {
        const Eigen::Vector2d map_position =
            loose_vpr_common::rotationMatrix2d(yaw) * positions[index] + translation;
        observations.push_back(makeObservation(
            positions[index].x(), positions[index].y(),
            map_position.x(), map_position.y(),
            index % 2 == 0 ? "tile_a" : "tile_b",
            static_cast<double>(index + 1)));
    }

    const BootstrapSolution solution = estimator.solve(observations, false);
    ASSERT_TRUE(solution.valid);
    EXPECT_NEAR(solution.scale, 1.0, 1e-9);
    EXPECT_NEAR(solution.alignment.state(0), translation.x(), 1e-6);
    EXPECT_NEAR(solution.alignment.state(1), translation.y(), 1e-6);
    EXPECT_NEAR(solution.alignment.state(2), yaw, 1e-6);
    EXPECT_EQ(solution.inliers.size(), observations.size());
}

TEST(FusionBootstrapEstimatorTest, FusesLogScalePriorWithoutLeavingGeometryGate)
{
    FusionConfig config;
    config.bootstrap.min_samples = 4;
    config.bootstrap.min_unique_tiles = 2;
    config.bootstrap.min_pair_baseline_m = 2.0;
    config.bootstrap.min_baseline_m = 10.0;
    config.bootstrap.ransac_threshold_m = 0.5;
    config.bootstrap.max_rmse_m = 0.2;
    config.bootstrap.translation_sigma_floor_m = 0.1;
    config.bootstrap.yaw_sigma_floor_deg = 0.1;
    FusionBootstrapEstimator estimator(config);

    const double raw_scale = 1.10;
    std::deque<Observation> observations;
    for (size_t index = 0; index < 6; ++index)
    {
        const Eigen::Vector2d camera_position(
            4.0 * static_cast<double>(index),
            index % 2 == 0 ? 0.0 : 1.0);
        const Eigen::Vector2d map_position =
            raw_scale * camera_position + Eigen::Vector2d(12.0, -5.0);
        observations.push_back(makeObservation(
            camera_position.x(), camera_position.y(), map_position.x(),
            map_position.y(), index % 2 == 0 ? "tile_a" : "tile_b",
            static_cast<double>(index + 1)));
    }

    BootstrapSolution solution = estimator.solve(observations, true);
    ASSERT_TRUE(solution.valid);
    const double raw_variance = solution.log_scale_variance;
    EXPECT_TRUE(estimator.applyLogScalePrior(
        observations, 0.0, 0.04, &solution));
    EXPECT_GT(solution.scale, 1.0);
    EXPECT_LT(solution.scale, raw_scale);
    EXPECT_LT(solution.log_scale_variance, raw_variance);
    EXPECT_LT(solution.log_scale_variance, 0.04);
    EXPECT_TRUE(solution.valid);
    EXPECT_GE(solution.inliers.size(), 4u);
    EXPECT_GE(solution.baseline_m, config.bootstrap.min_baseline_m);
}

TEST(FusionBootstrapEstimatorTest, KeepsLatestObservableScaleEvidenceSuffix)
{
    FusionConfig config;
    config.bootstrap.min_samples = 4;
    config.bootstrap.min_unique_tiles = 2;
    config.bootstrap.min_sample_separation_m = 1.0;
    FusionBootstrapEstimator estimator(config);

    std::deque<Observation> observations;
    for (size_t index = 0; index < 8; ++index)
    {
        const double x = 5.0 * static_cast<double>(index);
        observations.push_back(makeObservation(
            x, 0.0, x, 0.0,
            index % 2 == 0 ? "tile_a" : "tile_b",
            static_cast<double>(index + 1)));
    }
    std::vector<size_t> inliers;
    for (size_t index = 0; index < observations.size(); ++index)
        inliers.push_back(index);

    const std::deque<Observation> recent =
        estimator.recentObservableInlierSubset(observations, inliers, 20.0);
    ASSERT_EQ(recent.size(), 5u);
    EXPECT_DOUBLE_EQ(recent.front().camera_position_v.x(), 15.0);
    EXPECT_DOUBLE_EQ(recent.back().camera_position_v.x(), 35.0);

    inliers.resize(3);
    EXPECT_TRUE(estimator.recentObservableInlierSubset(
        observations, inliers, 20.0).empty());
}

TEST(FusionBootstrapEstimatorTest, RecentProposalSurvivesValidationAcrossChangingScale)
{
    FusionConfig config;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_unique_tiles = 3;
    config.bootstrap.min_baseline_m = 40.0;
    FusionBootstrapEstimator estimator(config);
    std::deque<Observation> observations;
    for (size_t index = 0; index < 50; ++index)
    {
        const double x_v = 5.0 * index;
        const double x_map = index < 10 ? x_v :
            45.0 + 6.5 * (index - 9);
        observations.push_back(makeObservation(
            x_v, 0.0, x_map, 0.0,
            "tile_" + std::to_string(index % 3), 1.0 + .5 * index));
    }
    const BootstrapSolution proposal =
        estimator.solveRecentObservableProposal(&observations);
    ASSERT_TRUE(proposal.valid);
    ASSERT_GE(observations.size(), 8u);
    EXPECT_GE(proposal.baseline_m, 40.0);
    EXPECT_GT(observations.front().stamp.seconds(), 20.0);
    EXPECT_NEAR(1.3, proposal.scale, 1e-6);
    // The discarded prefix would age out before future held-out evidence.
    // The selected suffix remains active after eight additional observations.
    const double validation_end_stamp = 1.0 + .5 * 57;
    EXPECT_GT(observations.front().stamp.seconds(), validation_end_stamp - 10.0);
    for (size_t index = 50; index < 58; ++index)
    {
        const Eigen::Vector2d prediction =
            proposal.alignment.state.head<2>() + proposal.scale *
                loose_vpr_common::rotationMatrix2d(proposal.alignment.state(2)) *
                Eigen::Vector2d(5.0 * index, 0.0);
        EXPECT_NEAR(45.0 + 6.5 * (index - 9), prediction.x(), 1e-5);
        EXPECT_NEAR(0.0, prediction.y(), 1e-5);
    }
}

TEST(FusionBootstrapEstimatorTest, RecentProposalPreservesSplitTileGateAndRejectsNewestOutlier)
{
    FusionConfig config;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_unique_tiles = 3;
    config.bootstrap.min_baseline_m = 40.0;
    FusionBootstrapEstimator estimator(config);
    std::deque<Observation> observations;
    for (size_t index = 0; index < 30; ++index)
        observations.push_back(makeObservation(
            5.0 * index, 0.0, 6.0 * index, 0.0,
            "tile_" + std::to_string(index % 2), 1.0 + .5 * index));
    std::deque<Observation> insufficient_tiles = observations;
    EXPECT_FALSE(estimator.solveRecentObservableProposal(&insufficient_tiles).valid);
    EXPECT_EQ(observations.size(), insufficient_tiles.size());
    std::deque<Observation> split = observations;
    EXPECT_TRUE(estimator.solveRecentObservableProposal(&split, 2).valid);
    EXPECT_GE(estimator.uniqueTileCount(split), 2u);
    observations.back().map_position_en.y() += 1000.0;
    const size_t original_count = observations.size();
    const rclcpp::Time original_first_stamp = observations.front().stamp;
    EXPECT_FALSE(estimator.solveRecentObservableProposal(&observations, 2).valid);
    EXPECT_EQ(original_count, observations.size());
    EXPECT_EQ(original_first_stamp, observations.front().stamp);
}

TEST(FusionBootstrapEstimatorTest, KeepsNewestPathLimitedScaleWindow)
{
    FusionConfig config;
    FusionBootstrapEstimator estimator(config);
    std::deque<Observation> observations;
    for (int index = 0; index <= 5; ++index)
    {
        Observation observation;
        observation.stamp = fusionTimeFromSeconds(index + 1.0);
        observation.query_id = index + 1;
        observation.camera_position_v = Eigen::Vector2d(20.0 * index, 0.0);
        observations.push_back(observation);
    }

    const std::deque<Observation> recent =
        estimator.recentPathLimitedSubset(observations, 45.0);
    ASSERT_EQ(3u, recent.size());
    EXPECT_EQ(4u, recent.front().query_id);
    EXPECT_EQ(6u, recent.back().query_id);
    EXPECT_DOUBLE_EQ(40.0, estimator.pathLength(recent));
}

TEST(FusionBootstrapEstimatorTest, PathLimitedScaleWindowDoesNotCrossLargeGap)
{
    FusionConfig config;
    FusionBootstrapEstimator estimator(config);
    std::deque<Observation> observations;
    for (int index = 0; index < 3; ++index)
    {
        Observation observation;
        observation.stamp = fusionTimeFromSeconds(index + 1.0);
        observation.query_id = index + 1;
        observation.camera_position_v = Eigen::Vector2d(10.0 * index, 0.0);
        observations.push_back(observation);
    }
    Observation latest;
    latest.stamp = fusionTimeFromSeconds(4.0);
    latest.query_id = 4;
    latest.camera_position_v = Eigen::Vector2d(200.0, 0.0);
    observations.push_back(latest);

    const std::deque<Observation> recent =
        estimator.recentPathLimitedSubset(observations, 120.0);
    ASSERT_EQ(1u, recent.size());
    EXPECT_EQ(4u, recent.front().query_id);
    EXPECT_DOUBLE_EQ(0.0, estimator.pathLength(recent));
}

TEST(FusionBootstrapEstimatorTest, RequiresIndependentScaleAgreement)
{
    FusionConfig config;
    FusionBootstrapEstimator estimator(config);

    BootstrapSolution proposal;
    proposal.valid = true;
    proposal.raw_scale = 1.02;
    proposal.raw_log_scale_variance = 0.0004;
    proposal.baseline_m = 120.0;

    BootstrapSolution consistent_validation = proposal;
    consistent_validation.raw_scale = 1.03;
    EXPECT_TRUE(estimator.independentScaleEstimatesConsistent(
        proposal, consistent_validation));

    BootstrapSolution contradictory_validation = proposal;
    contradictory_validation.raw_scale = 1.20;
    EXPECT_FALSE(estimator.independentScaleEstimatesConsistent(
        proposal, contradictory_validation));

    contradictory_validation.raw_scale =
        std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(estimator.independentScaleEstimatesConsistent(
        proposal, contradictory_validation));
}

TEST(FusionBootstrapEstimatorTest, RejectsStatisticallyBroadButPhysicallyDifferentScales)
{
    FusionConfig config;
    config.bootstrap.ransac_threshold_m = 8.0;
    FusionBootstrapEstimator estimator(config);

    BootstrapSolution proposal;
    proposal.valid = true;
    proposal.raw_scale = 1.0616;
    proposal.raw_log_scale_variance = std::pow(0.0289 / 1.0616, 2.0);
    proposal.baseline_m = 122.5;

    BootstrapSolution validation;
    validation.valid = true;
    validation.raw_scale = 1.0200;
    validation.raw_log_scale_variance = 0.001;
    validation.baseline_m = 120.0;

    // The old 2-sigma-only test accepted this pair, although its scale
    // disagreement accumulates more than 4 m over the shared baseline.
    EXPECT_FALSE(estimator.independentScaleEstimatesConsistent(
        proposal, validation));
    EXPECT_FALSE(estimator.scaleDifferenceFitsGeometryBudget(
        1.0721, validation.raw_scale, validation.baseline_m));
    EXPECT_TRUE(estimator.scaleDifferenceFitsGeometryBudget(
        1.035, 1.020, validation.baseline_m));

    proposal.raw_scale = 1.0092;
    proposal.raw_log_scale_variance = std::pow(0.0382 / 1.0092, 2.0);
    validation.raw_scale = 1.0699;
    EXPECT_FALSE(estimator.independentScaleEstimatesConsistent(
        proposal, validation));
    EXPECT_FALSE(estimator.scaleDifferenceFitsGeometryBudget(
        1.0503, proposal.raw_scale, proposal.baseline_m));
}

TEST(FusionBootstrapEstimatorTest, RollsBackOnlyOnDecisiveLongBaselineScaleEvidence)
{
    FusionConfig config;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_baseline_m = 120.0;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 3.0;
    FusionBootstrapEstimator estimator(config);

    BootstrapSolution evidence;
    evidence.valid = true;
    evidence.raw_scale = 1.0258;
    evidence.baseline_m = 123.0;
    evidence.rmse_m = 1.0;
    evidence.inliers.resize(8);
    EXPECT_TRUE(estimator.independentScaleEvidenceSupportsRollback(
        evidence, 1.0523, 1.0758));

    // A short-baseline or current-scale-consistent estimate cannot undo a
    // committed knot.
    evidence.baseline_m = 80.0;
    EXPECT_FALSE(estimator.independentScaleEvidenceSupportsRollback(
        evidence, 1.0523, 1.0758));
    evidence.baseline_m = 123.0;
    evidence.raw_scale = 1.0700;
    EXPECT_FALSE(estimator.independentScaleEvidenceSupportsRollback(
        evidence, 1.0523, 1.0758));

    // Even evidence that prefers the previous scale is insufficient when
    // both hypotheses remain inside the same physical noise budget.
    evidence.raw_scale = 1.0450;
    EXPECT_FALSE(estimator.independentScaleEvidenceSupportsRollback(
        evidence, 1.0523, 1.0600));
}

TEST(FusionPoseGraphTest, TranslationCommitBudgetOverrideKeepsWeightsAndYawGuard)
{
    FusionConfig config;
    config.measurement.minimum_sigma_m = 5.0;
    std::deque<GraphNode> nodes;
    nodes.push_back(makeGraphNode(1.0, 0.0));
    nodes.push_back(makeGraphNode(2.0, 0.0));
    PoseGraphOptimizationSnapshot snapshot;
    snapshot.graph_nodes = nodes;
    // The largest correction can belong to a historical node, not the tail.
    snapshot.graph_nodes.front().global_pose[0] += 6.0;
    double translation = 0.0;
    double yaw = 0.0;
    FusionPoseGraph original(config);
    EXPECT_FALSE(original.trackingSnapshotWithinCommitBudget(
        nodes, snapshot, &translation, &yaw));
    EXPECT_DOUBLE_EQ(6.0, translation);

    FusionMeasurementAdapter before_adapter(config);
    FusionGeodesy geodesy;
    geodesy.initialize(&config.geodesy, "world");
    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    measurement.header.stamp = nodes.back().odometry.stamp;
    measurement.longitude_deg = config.geodesy.origin_longitude_deg;
    measurement.latitude_deg = config.geodesy.origin_latitude_deg;
    measurement.horizontal_covariance_enu = {{4.0, 0.0, 0.0, 9.0}};
    measurement.body_to_camera.rotation.w = 1.0;
    const Observation before = before_adapter.makeObservation(
        measurement, nodes.back().odometry, geodesy);

    config.pose_graph.tracking_commit_max_translation_m = 7.0;
    FusionPoseGraph relaxed(config);
    EXPECT_TRUE(relaxed.trackingSnapshotWithinCommitBudget(
        nodes, snapshot, &translation, &yaw));
    snapshot.graph_nodes.front().global_pose[0] = nodes.front().global_pose[0] + 8.0;
    EXPECT_FALSE(relaxed.trackingSnapshotWithinCommitBudget(
        nodes, snapshot, &translation, &yaw));
    snapshot.graph_nodes.front().global_pose[0] = nodes.front().global_pose[0] + 6.0;
    snapshot.graph_nodes.back().global_pose[2] = 4.0 * loose_vpr_common::kPi / 180.0;
    EXPECT_FALSE(relaxed.trackingSnapshotWithinCommitBudget(
        nodes, snapshot, &translation, &yaw));
    EXPECT_NEAR(4.0, yaw, 1e-12);

    FusionMeasurementAdapter after_adapter(config);
    const Observation after = after_adapter.makeObservation(
        measurement, nodes.back().odometry, geodesy);
    EXPECT_TRUE(before.covariance_en.isApprox(after.covariance_en));
    EXPECT_TRUE(before.matcher_covariance_en.isApprox(after.matcher_covariance_en));
}

TEST(FusionPoseGraphTest, InstallsAndRestoresActiveScaleInterval)
{
    FusionConfig config;
    FusionPoseGraph pose_graph(config);
    std::deque<GraphNode> nodes;
    for (int index = 1; index <= 6; ++index)
        nodes.push_back(makeGraphNode(index, 0.01 * index));

    std::vector<TrackingScaleNodeSnapshot> previous_scales;
    rclcpp::Time active_first_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time installed_through_stamp{0, 0, RCL_ROS_TIME};
    bool evidence_start_truncated = false;
    const double committed_log_scale = std::log(1.08);
    ASSERT_TRUE(pose_graph.installScaleInterval(
        &nodes, fusionTimeFromSeconds(2.5), committed_log_scale,
        &previous_scales, &active_first_stamp,
        &installed_through_stamp, &evidence_start_truncated));
    EXPECT_FALSE(evidence_start_truncated);
    EXPECT_DOUBLE_EQ(3.0, active_first_stamp.seconds());
    EXPECT_DOUBLE_EQ(6.0, installed_through_stamp.seconds());
    ASSERT_EQ(4u, previous_scales.size());
    EXPECT_NEAR(0.01, nodes[0].global_pose[3], 1e-12);
    EXPECT_NEAR(0.02, nodes[1].global_pose[3], 1e-12);
    for (size_t index = 2; index < nodes.size(); ++index)
        EXPECT_NEAR(committed_log_scale, nodes[index].global_pose[3], 1e-12);

    // Simulate fixed-lag marginalization plus two nodes propagated with the
    // committed scale after the original transaction.
    nodes.pop_front();
    nodes.pop_front();
    nodes.push_back(makeGraphNode(7.0, committed_log_scale));
    nodes.push_back(makeGraphNode(8.0, committed_log_scale));
    size_t restored_snapshot_count = 0;
    size_t restored_future_count = 0;
    const double fallback_log_scale = std::log(1.02);
    ASSERT_TRUE(pose_graph.restoreScaleInterval(
        &nodes, previous_scales, active_first_stamp,
        installed_through_stamp, fallback_log_scale,
        &restored_snapshot_count, &restored_future_count));
    EXPECT_EQ(4u, restored_snapshot_count);
    EXPECT_EQ(2u, restored_future_count);
    for (size_t index = 0; index < 4; ++index)
        EXPECT_NEAR(0.01 * (index + 3), nodes[index].global_pose[3], 1e-12);
    EXPECT_NEAR(fallback_log_scale, nodes[4].global_pose[3], 1e-12);
    EXPECT_NEAR(fallback_log_scale, nodes[5].global_pose[3], 1e-12);
}

TEST(FusionPoseGraphTest, ReportsTruncatedScaleEvidenceAtActiveBoundary)
{
    FusionConfig config;
    FusionPoseGraph pose_graph(config);
    std::deque<GraphNode> nodes;
    nodes.push_back(makeGraphNode(10.0, 0.0));
    nodes.push_back(makeGraphNode(11.0, 0.0));

    std::vector<TrackingScaleNodeSnapshot> previous_scales;
    rclcpp::Time active_first_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time installed_through_stamp{0, 0, RCL_ROS_TIME};
    bool evidence_start_truncated = false;
    ASSERT_TRUE(pose_graph.installScaleInterval(
        &nodes, fusionTimeFromSeconds(5.0), std::log(1.05),
        &previous_scales, &active_first_stamp,
        &installed_through_stamp, &evidence_start_truncated));
    EXPECT_TRUE(evidence_start_truncated);
    EXPECT_DOUBLE_EQ(11.0, active_first_stamp.seconds());
    EXPECT_EQ(1u, previous_scales.size());
    EXPECT_NEAR(0.0, nodes.front().global_pose[3], 1e-12);
}

TEST(FusionPoseGraphTest, InitializesValidatedScaleAsActiveIntervalTransition)
{
    FusionConfig config;
    FusionPoseGraph pose_graph(config);
    std::deque<GraphNode> nodes;
    for (int index = 1; index <= 6; ++index)
    {
        GraphNode node = makeGraphNode(index, 0.01 * index);
        node.cumulative_distance_m = 10.0 * (index - 1);
        nodes.push_back(node);
    }

    std::vector<TrackingScaleNodeSnapshot> previous_scales;
    rclcpp::Time active_first_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time installed_through_stamp{0, 0, RCL_ROS_TIME};
    bool evidence_start_truncated = false;
    const double terminal_log_scale = std::log(1.08);
    ASSERT_TRUE(pose_graph.installScaleTransitionInterval(
        &nodes, fusionTimeFromSeconds(2.5), terminal_log_scale,
        &previous_scales, &active_first_stamp,
        &installed_through_stamp, &evidence_start_truncated));

    EXPECT_FALSE(evidence_start_truncated);
    EXPECT_DOUBLE_EQ(3.0, active_first_stamp.seconds());
    EXPECT_DOUBLE_EQ(6.0, installed_through_stamp.seconds());
    ASSERT_EQ(4u, previous_scales.size());
    EXPECT_NEAR(0.01, nodes[0].global_pose[3], 1e-12);
    EXPECT_NEAR(0.02, nodes[1].global_pose[3], 1e-12);
    const double boundary_log_scale = 0.02;
    for (size_t index = 2; index < nodes.size(); ++index)
    {
        const double fraction = static_cast<double>(index - 1) / 4.0;
        const double expected = boundary_log_scale +
            fraction * (terminal_log_scale - boundary_log_scale);
        EXPECT_NEAR(expected, nodes[index].global_pose[3], 1e-12);
    }
}

TEST(FusionPoseGraphTest, ScaleTransitionKeepsYawAndEarlierScaleFrozen)
{
    FusionConfig config;
    config.pose_graph.max_iterations = 50;
    config.pose_graph.max_solver_time_sec = 1.0;
    config.pose_graph.vio_relative_translation_sigma_m = 0.1;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.01;
    FusionPoseGraph pose_graph(config);

    std::deque<GraphNode> nodes;
    for (size_t index = 0; index < 5; ++index)
    {
        GraphNode node;
        node.odometry.stamp = fusionTimeFromSeconds(index + 1.0);
        node.odometry.position_v =
            Eigen::Vector3d(10.0 * index, 0.0, 0.0);
        node.odometry.orientation_vb = Eigen::Quaterniond::Identity();
        node.global_pose = {{10.0 * index, 0.0, 0.0, 0.0}};
        node.cumulative_distance_m = 10.0 * index;
        nodes.push_back(node);
    }

    std::vector<TrackingScaleNodeSnapshot> previous_scales;
    rclcpp::Time active_first_stamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time installed_through_stamp{0, 0, RCL_ROS_TIME};
    bool evidence_start_truncated = false;
    const double terminal_log_scale = std::log(1.20);
    ASSERT_TRUE(pose_graph.installScaleTransitionInterval(
        &nodes, fusionTimeFromSeconds(3.0), terminal_log_scale,
        &previous_scales, &active_first_stamp,
        &installed_through_stamp, &evidence_start_truncated));

    const std::array<double, 5> target_x{{0.0, 10.0, 20.0, 30.63, 41.92}};
    std::vector<AbsoluteConstraint> constraints;
    for (size_t index = 0; index < nodes.size(); ++index)
    {
        AbsoluteConstraint constraint;
        constraint.node_index = index;
        constraint.query_id = index + 1;
        constraint.tile_id = "tile_" + std::to_string(index);
        constraint.candidate_source =
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
        constraint.map_position_en = Eigen::Vector2d(target_x[index], 0.0);
        constraint.covariance_en = 0.04 * Eigen::Matrix2d::Identity();
        constraints.push_back(constraint);
    }

    const double duration_sec =
        (nodes.back().odometry.stamp - fusionTimeFromSeconds(2.0)).seconds();
    const double transition_rate =
        terminal_log_scale / std::sqrt(duration_sec);
    ASSERT_TRUE(pose_graph.solve(
        &nodes, constraints, MarginalizationPrior(),
        PoseGraphOptimizationMode::kScaleTransition,
        terminal_log_scale, 0.02, active_first_stamp,
        transition_rate));

    EXPECT_NEAR(0.0, nodes[0].global_pose[3], 1e-12);
    EXPECT_NEAR(0.0, nodes[1].global_pose[3], 1e-12);
    for (const GraphNode& node : nodes)
        EXPECT_NEAR(0.0, node.global_pose[2], 1e-12);
    EXPECT_NEAR(terminal_log_scale, nodes.back().global_pose[3], 0.06);
}

TEST(FusionPoseGraphTest, WindowScaleRepairsHistoricalEdgesAndPropagatesOptimizedScale)
{
    FusionConfig config;
    config.pose_graph.window_log_scale_random_walk_per_sqrt_s = 0.20;
    config.pose_graph.max_iterations = 100;
    config.pose_graph.max_solver_time_sec = 1.0;
    config.pose_graph.vio_relative_translation_sigma_m = 0.10;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.0;
    FusionPoseGraph graph(config);
    std::deque<GraphNode> nodes;
    std::vector<AbsoluteConstraint> constraints;
    double map_x = 0.0;
    for (size_t index = 0; index < 14; ++index)
    {
        GraphNode node;
        node.odometry.stamp = fusionTimeFromSeconds(index + 1.0);
        node.odometry.position_v = Eigen::Vector3d(5.0 * index, 0.0, 0.0);
        node.odometry.orientation_vb = Eigen::Quaterniond::Identity();
        node.global_pose = {{5.0 * index, 0.0, 0.0, 0.0}};
        // This is the erroneous metric edge the old mode would keep frozen.
        node.incoming_translation_m = Eigen::Vector2d(5.0, 0.0);
        node.incoming_edge_valid = index > 0;
        nodes.push_back(node);
        if (index > 0) map_x += index <= 5 ? 5.0 : 8.0;
        AbsoluteConstraint constraint;
        constraint.node_index = index;
        constraint.candidate_source =
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
        constraint.camera_offset_body_heading = Eigen::Vector2d::Zero();
        constraint.map_position_en = Eigen::Vector2d(map_x, 0.0);
        constraint.covariance_en = 0.04 * Eigen::Matrix2d::Identity();
        constraints.push_back(constraint);
    }
    PoseGraphOptimizationSnapshot snapshot;
    snapshot.graph_nodes = nodes;
    snapshot.optimization_mode = routinePoseGraphMode(config.pose_graph);
    ASSERT_EQ(PoseGraphOptimizationMode::kLocalScale, snapshot.optimization_mode);
    ASSERT_TRUE(graph.solve(&snapshot.graph_nodes, constraints,
                            MarginalizationPrior(), snapshot.optimization_mode));
    EXPECT_NEAR(map_x, snapshot.graph_nodes.back().global_pose[0], 0.3);
    EXPECT_NEAR(1.60, std::exp(snapshot.graph_nodes[10].global_pose[3]), 0.08);
    EXPECT_NEAR(1.0, std::exp(snapshot.graph_nodes[2].global_pose[3]), 0.08);
    OdomSample future = nodes.back().odometry;
    future.stamp = future.stamp + rclcpp::Duration::from_seconds(1.0);
    future.position_v.x() += 5.0;
    GraphNode pending;
    ASSERT_TRUE(graph.propagateNode(nodes.back(), future, &pending));
    nodes.push_back(pending);
    ASSERT_TRUE(graph.mergeOptimizedSnapshot(snapshot, &nodes));
    EXPECT_NEAR(8.0, nodes.back().global_pose[0] -
                nodes[nodes.size() - 2].global_pose[0], 0.4);
    EXPECT_NEAR(snapshot.graph_nodes.front().global_pose[3],
                nodes.front().global_pose[3], 1e-12);
    EXPECT_DOUBLE_EQ(0.0, nodes.front().global_pose[0]);

    MarginalizationPrior prior;
    Alignment alignment;
    alignment.covariance = Eigen::Matrix3d::Identity();
    ASSERT_TRUE(graph.initializeMarginalizationPrior(nodes.front(), alignment, .01, &prior));
    GraphNode removed;
    ASSERT_TRUE(graph.marginalizeOldest(&nodes, &constraints, &prior, &removed));
    EXPECT_TRUE(prior.information.allFinite());
    EXPECT_EQ(nodes.front().odometry.stamp, prior.stamp);
}

TEST(FusionPoseGraphTest, AbsoluteSourceDoesNotBypassWhitenedHuberLoss)
{
    FusionConfig config;
    config.pose_graph.max_iterations = 100;
    config.pose_graph.max_solver_time_sec = 1.0;
    config.pose_graph.vio_relative_translation_sigma_m = 1.0;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.0;
    config.pose_graph.huber_delta = 2.0;
    FusionPoseGraph graph(config);

    const std::vector<uint8_t> sources{
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_UNKNOWN,
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION};
    for (uint8_t source : sources)
    {
        SCOPED_TRACE(static_cast<int>(source));
        std::deque<GraphNode> nodes;
        nodes.push_back(makeGraphNode(1.0, 0.0));
        nodes.push_back(makeGraphNode(11.0, 0.0));
        nodes.front().global_pose[0] = 0.0;
        nodes.back().global_pose[0] = 10.0;

        AbsoluteConstraint accurate;
        accurate.node_index = 1;
        accurate.query_id = 1;
        accurate.candidate_source = source;
        accurate.camera_offset_body_heading.setZero();
        accurate.map_position_en = Eigen::Vector2d(12.0, 0.0);
        accurate.covariance_en = Eigen::Matrix2d::Identity();
        AbsoluteConstraint biased = accurate;
        biased.query_id = 2;
        biased.map_position_en.x() = 110.0;

        // With yaw and scale fixed, the one-dimensional optimum satisfies
        // (x - 10) + (x - 12) - delta = 0, hence x = 12.  The gross outlier
        // retains bounded influence instead of the quadratic optimum x = 44.
        ASSERT_TRUE(graph.solve(&nodes, {accurate, biased},
            MarginalizationPrior(), PoseGraphOptimizationMode::kTranslationOnly));
        EXPECT_NEAR(12.0, nodes.back().global_pose[0], 1e-3);
        EXPECT_NEAR(0.0, nodes.back().global_pose[1], 1e-12);
        EXPECT_DOUBLE_EQ(0.0, nodes.front().global_pose[0]);
        EXPECT_DOUBLE_EQ(0.0, nodes.back().global_pose[3]);
    }
}

TEST(FusionPoseGraphTest, AccurateAbsoluteObservationCanCorrectLargeInitialResidual)
{
    FusionConfig config;
    config.pose_graph.max_iterations = 100;
    config.pose_graph.max_solver_time_sec = 1.0;
    config.pose_graph.vio_relative_translation_sigma_m = 10.0;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.0;
    config.pose_graph.huber_delta = 2.0;
    FusionPoseGraph graph(config);

    for (uint8_t source : std::vector<uint8_t>{
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL,
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION})
    {
        SCOPED_TRACE(static_cast<int>(source));
        std::deque<GraphNode> nodes;
        nodes.push_back(makeGraphNode(1.0, 0.0));
        nodes.push_back(makeGraphNode(11.0, 0.0));
        nodes.front().global_pose[0] = 0.0;
        nodes.back().global_pose[0] = 10.0;
        AbsoluteConstraint accurate;
        accurate.node_index = 1;
        accurate.query_id = 1;
        accurate.candidate_source = source;
        accurate.camera_offset_body_heading.setZero();
        accurate.map_position_en = Eigen::Vector2d(30.0, 0.0);
        accurate.covariance_en = Eigen::Matrix2d::Identity();

        // A 20-sigma initial residual must not become a permanent rejection:
        // Huber influence is recomputed as the graph approaches the evidence.
        ASSERT_TRUE(graph.solve(&nodes, {accurate}, MarginalizationPrior(),
            PoseGraphOptimizationMode::kTranslationOnly));
        EXPECT_NEAR((30.0 + 10.0 / 100.0) / 1.01,
                    nodes.back().global_pose[0], 1e-3);
        EXPECT_GT(nodes.back().global_pose[0] - 10.0, 19.0);
    }
}

TEST(FusionPoseGraphTest, MarginalizationUsesSameWhitenedHuberInfluence)
{
    FusionConfig config;
    config.pose_graph.vio_relative_translation_sigma_m = 1.0;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.0;
    config.pose_graph.huber_delta = 2.0;
    FusionPoseGraph graph(config);

    for (double offset : std::vector<double>{1.0, 20.0})
    {
        SCOPED_TRACE(offset);
        std::deque<GraphNode> nodes(2);
        for (size_t index = 0; index < nodes.size(); ++index)
        {
            nodes[index].odometry.stamp = fusionTimeFromSeconds(1.0 + index);
            nodes[index].odometry.position_v.setZero();
            nodes[index].odometry.orientation_vb = Eigen::Quaterniond::Identity();
            nodes[index].global_pose = {{0.0, 0.0, 0.0, 0.0}};
        }
        MarginalizationPrior prior;
        prior.valid = true;
        prior.stamp = nodes.front().odometry.stamp;
        prior.linearization_point.setZero();
        prior.information = Eigen::Matrix4d::Identity();
        prior.gradient.setZero();
        AbsoluteConstraint constraint;
        constraint.node_index = 0;
        constraint.query_id = 1;
        constraint.candidate_source =
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
        constraint.camera_offset_body_heading.setZero();
        constraint.map_position_en = Eigen::Vector2d(offset, 0.0);
        constraint.covariance_en = Eigen::Vector2d(4.0, 9.0).asDiagonal();
        std::vector<AbsoluteConstraint> constraints{constraint};

        // Zero translation and lever arm decouple x/y from yaw and scale.
        // The IRLS normal equations must use rho'(e^T C^-1 e), not the
        // unweighted global information or a weight based on metre residuals.
        const double whitened_norm = offset / 2.0;
        const double weight = whitened_norm <= config.pose_graph.huber_delta ?
            1.0 : config.pose_graph.huber_delta / whitened_norm;
        const double x_eliminated_information = 2.0 + weight / 4.0 + 1e-9;
        const double y_eliminated_information = 2.0 + weight / 9.0 + 1e-9;
        GraphNode removed;
        ASSERT_TRUE(graph.marginalizeOldest(&nodes, &constraints, &prior, &removed));
        EXPECT_NEAR(1.0 - 1.0 / x_eliminated_information,
                    prior.information(0, 0), 1e-8);
        EXPECT_NEAR(1.0 - 1.0 / y_eliminated_information,
                    prior.information(1, 1), 1e-8);
        EXPECT_NEAR(-weight * offset / (4.0 * x_eliminated_information),
                    prior.gradient(0), 1e-8);
        EXPECT_NEAR(0.0, prior.gradient(1), 1e-12);
        EXPECT_TRUE(constraints.empty());
        EXPECT_EQ(fusionTimeFromSeconds(2.0), prior.stamp);
    }
}

TEST(FusionPoseGraphTest, RobustMarginalizationStillForgetsPredictionFactors)
{
    FusionConfig config;
    config.pose_graph.vio_relative_translation_sigma_m = 1.0;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.0;
    FusionPoseGraph graph(config);
    std::deque<GraphNode> nodes(2);
    for (size_t index = 0; index < nodes.size(); ++index)
    {
        nodes[index].odometry.stamp = fusionTimeFromSeconds(1.0 + index);
        nodes[index].odometry.position_v.setZero();
        nodes[index].odometry.orientation_vb = Eigen::Quaterniond::Identity();
        nodes[index].global_pose = {{0.0, 0.0, 0.0, 0.0}};
    }
    MarginalizationPrior prior;
    prior.valid = true;
    prior.stamp = nodes.front().odometry.stamp;
    prior.linearization_point.setZero();
    prior.information = Eigen::Matrix4d::Identity();
    prior.gradient.setZero();
    AbsoluteConstraint constraint;
    constraint.node_index = 0;
    constraint.candidate_source =
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION;
    constraint.camera_offset_body_heading.setZero();
    constraint.map_position_en = Eigen::Vector2d(20.0, 0.0);
    constraint.covariance_en = Eigen::Matrix2d::Identity();
    std::vector<AbsoluteConstraint> constraints{constraint};
    GraphNode removed;
    ASSERT_TRUE(graph.marginalizeOldest(&nodes, &constraints, &prior, &removed));
    EXPECT_NEAR(1.0 - 1.0 / (2.0 + 1e-9), prior.information(0, 0), 1e-8);
    EXPECT_NEAR(0.0, prior.gradient(0), 1e-12);
    EXPECT_TRUE(constraints.empty());
}

TEST(FusionPoseGraphTest, RoutineScaleAblationChangesOnlyTrackingGraphMode)
{
    FusionPoseGraphConfig config;
    EXPECT_EQ(PoseGraphOptimizationMode::kLocalScale,
              routinePoseGraphMode(config));

    config.routine_window_scale_optimization_enabled = false;
    EXPECT_EQ(PoseGraphOptimizationMode::kSe2,
              routinePoseGraphMode(config));
    EXPECT_TRUE(config.window_scale_optimization_enabled);

    config.window_scale_optimization_enabled = false;
    EXPECT_EQ(PoseGraphOptimizationMode::kSe2FixedEdges,
              routinePoseGraphMode(config));
    config.se2_only_graph_enabled = false;
    EXPECT_EQ(PoseGraphOptimizationMode::kSe2,
              routinePoseGraphMode(config));
}

TEST(FusionPoseGraphTest, RoutineScaleAblationStillAllowsCommonInitializationSolve)
{
    FusionConfig config;
    config.pose_graph.window_scale_optimization_enabled = true;
    config.pose_graph.routine_window_scale_optimization_enabled = false;
    config.pose_graph.max_iterations = 100;
    config.pose_graph.max_solver_time_sec = 1.0;
    config.pose_graph.vio_relative_translation_sigma_m = 0.1;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.0;
    config.pose_graph.window_log_scale_random_walk_per_sqrt_s = 0.2;
    FusionPoseGraph graph(config);
    std::deque<GraphNode> seed;
    std::vector<AbsoluteConstraint> constraints;
    for (size_t index = 0; index < 10; ++index)
    {
        GraphNode node;
        node.odometry.stamp = fusionTimeFromSeconds(index + 1.0);
        node.odometry.position_v = Eigen::Vector3d(5.0 * index, 0.0, 0.0);
        node.odometry.orientation_vb = Eigen::Quaterniond::Identity();
        node.global_pose = {{5.0 * index, 0.0, 0.0, 0.0}};
        seed.push_back(node);
        AbsoluteConstraint constraint;
        constraint.node_index = index;
        constraint.candidate_source =
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
        constraint.camera_offset_body_heading = Eigen::Vector2d::Zero();
        constraint.map_position_en = Eigen::Vector2d(8.0 * index, 0.0);
        constraint.covariance_en = 0.04 * Eigen::Matrix2d::Identity();
        constraints.push_back(constraint);
    }
    auto tracking = seed;
    ASSERT_TRUE(graph.solve(&tracking, constraints, MarginalizationPrior(),
                            routinePoseGraphMode(config.pose_graph)));
    for (const GraphNode& node : tracking)
        EXPECT_DOUBLE_EQ(0.0, node.global_pose[3]);

    auto initialization = seed;
    ASSERT_TRUE(graph.solve(&initialization, constraints, MarginalizationPrior(),
                            PoseGraphOptimizationMode::kLocalScale));
    EXPECT_NEAR(1.6, std::exp(initialization[5].global_pose[3]), 0.05);
    EXPECT_NEAR(72.0, initialization.back().global_pose[0], 0.2);
}

TEST(FusionPoseGraphTest, WindowScaleCommitsBoundaryOutgoingScaleWithoutMovingBoundary)
{
    FusionConfig config;
    config.pose_graph.window_scale_optimization_enabled = true;
    FusionPoseGraph graph(config);
    std::deque<GraphNode> nodes(2);
    nodes[0].odometry.stamp = fusionTimeFromSeconds(1.0);
    nodes[1].odometry.stamp = fusionTimeFromSeconds(2.0);
    PoseGraphOptimizationSnapshot snapshot;
    snapshot.graph_nodes = nodes;
    snapshot.optimization_mode = PoseGraphOptimizationMode::kLocalScale;
    snapshot.graph_nodes.front().global_pose[3] = std::log(1.5);
    snapshot.graph_nodes.front().global_pose[0] = 10.0;
    ASSERT_TRUE(graph.mergeOptimizedSnapshot(snapshot, &nodes));
    EXPECT_DOUBLE_EQ(0.0, nodes.front().global_pose[0]);
    EXPECT_NEAR(1.5, std::exp(nodes.front().global_pose[3]), 1e-12);
}

TEST(FusionPoseGraphTest, Sim2ShadowCopyTracksChangingScaleWithoutMutatingSource)
{
    FusionConfig config;
    config.pose_graph.max_iterations = 100;
    config.pose_graph.max_solver_time_sec = 1.0;
    config.pose_graph.vio_relative_translation_sigma_m = 0.20;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.0;
    config.pose_graph.vio_log_scale_random_walk_per_sqrt_s = 0.12;
    FusionPoseGraph pose_graph(config);

    std::deque<GraphNode> production_nodes;
    std::vector<AbsoluteConstraint> constraints;
    double map_x = 0.0;
    for (size_t index = 0; index < 8; ++index)
    {
        GraphNode node;
        node.odometry.stamp = fusionTimeFromSeconds(index + 1.0);
        node.odometry.position_v =
            Eigen::Vector3d(10.0 * index, 0.0, 0.0);
        node.odometry.orientation_vb = Eigen::Quaterniond::Identity();
        node.global_pose = {{10.0 * index, 0.0, 0.0, 0.0}};
        node.cumulative_distance_m = 10.0 * index;
        production_nodes.push_back(node);

        if (index > 0)
            map_x += 10.0 * (1.0 + 0.06 * static_cast<double>(index));
        AbsoluteConstraint constraint;
        constraint.node_index = index;
        constraint.query_id = index + 1;
        constraint.tile_id = "tile_" + std::to_string(index);
        constraint.candidate_source =
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
        constraint.map_position_en = Eigen::Vector2d(map_x, 0.0);
        constraint.covariance_en =
            0.04 * Eigen::Matrix2d::Identity();
        constraints.push_back(constraint);
    }

    const std::deque<GraphNode> production_before = production_nodes;
    std::deque<GraphNode> shadow_nodes = production_nodes;
    ASSERT_TRUE(pose_graph.solve(
        &shadow_nodes, constraints, MarginalizationPrior(),
        PoseGraphOptimizationMode::kSim2));

    ASSERT_EQ(production_before.size(), production_nodes.size());
    for (size_t index = 0; index < production_nodes.size(); ++index)
    {
        EXPECT_EQ(production_before[index].odometry.stamp,
                  production_nodes[index].odometry.stamp);
        for (int state = 0; state < kGraphStateSize; ++state)
        {
            EXPECT_DOUBLE_EQ(
                production_before[index].global_pose[state],
                production_nodes[index].global_pose[state]);
        }
    }
    EXPECT_GT(std::exp(shadow_nodes.back().global_pose[3]), 1.20);
    EXPECT_GT(shadow_nodes.back().global_pose[3],
              shadow_nodes[1].global_pose[3]);
}

TEST(FusionPoseGraphTest, ShadowScaleProcessNoiseIsIndependentOfProduction)
{
    FusionConfig production_config;
    // This legacy comparison varies vio_log_scale_random_walk, rather than
    // the default window_log_scale_random_walk used by the node-scale graph.
    production_config.pose_graph.window_scale_optimization_enabled = false;
    production_config.pose_graph.max_iterations = 100;
    production_config.pose_graph.max_solver_time_sec = 1.0;
    production_config.pose_graph.vio_relative_translation_sigma_m = 0.20;
    production_config.pose_graph.vio_relative_translation_sigma_per_meter = 0.0;
    production_config.pose_graph.vio_log_scale_random_walk_per_sqrt_s = 0.003;
    FusionConfig shadow_config = production_config;
    shadow_config.pose_graph.vio_log_scale_random_walk_per_sqrt_s = 0.03;

    FusionPoseGraph production_graph(production_config);
    FusionPoseGraph shadow_graph(shadow_config);
    std::deque<GraphNode> seed;
    std::vector<AbsoluteConstraint> constraints;
    double map_x = 0.0;
    for (size_t index = 0; index < 12; ++index)
    {
        GraphNode node;
        node.odometry.stamp = fusionTimeFromSeconds(index + 1.0);
        node.odometry.position_v =
            Eigen::Vector3d(10.0 * index, 0.0, 0.0);
        node.odometry.orientation_vb = Eigen::Quaterniond::Identity();
        node.global_pose = {{10.0 * index, 0.0, 0.0, 0.0}};
        node.cumulative_distance_m = 10.0 * index;
        seed.push_back(node);

        if (index > 0)
        {
            const double scale = index < 6 ? 1.0 : 0.80;
            map_x += 10.0 * scale;
        }
        AbsoluteConstraint constraint;
        constraint.node_index = index;
        constraint.query_id = index + 1;
        constraint.tile_id = "tile_" + std::to_string(index);
        constraint.candidate_source =
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
        constraint.camera_offset_body_heading = Eigen::Vector2d::Zero();
        constraint.map_position_en = Eigen::Vector2d(map_x, 0.0);
        constraint.covariance_en = 0.04 * Eigen::Matrix2d::Identity();
        constraints.push_back(constraint);
    }

    std::deque<GraphNode> production_nodes = seed;
    std::deque<GraphNode> shadow_nodes = seed;
    ASSERT_TRUE(production_graph.solve(
        &production_nodes, constraints, MarginalizationPrior(),
        PoseGraphOptimizationMode::kSim2));
    ASSERT_TRUE(shadow_graph.solve(
        &shadow_nodes, constraints, MarginalizationPrior(),
        PoseGraphOptimizationMode::kSim2));

    const double production_terminal_scale =
        std::exp(production_nodes.back().global_pose[3]);
    const double shadow_terminal_scale =
        std::exp(shadow_nodes.back().global_pose[3]);
    EXPECT_LT(shadow_terminal_scale, production_terminal_scale - 0.01);
    EXPECT_NEAR(0.80, shadow_terminal_scale, 0.08);
}

TEST(FusionPoseGraphTest, InsertsExactTimestampNodeAndPreservesConstraintIndices)
{
    FusionConfig config;
    FusionPoseGraph graph(config);
    std::deque<GraphNode> nodes;
    nodes.push_back(makeGraphNode(1.0, 0.0));
    nodes.push_back(makeGraphNode(3.0, 0.0));
    AbsoluteConstraint constraint;
    constraint.node_index = 1;
    constraint.query_id = 9;
    std::vector<AbsoluteConstraint> constraints(1, constraint);

    OdomSample exact_timestamp;
    exact_timestamp.stamp = fusionTimeFromSeconds(2.0);
    exact_timestamp.position_v = Eigen::Vector3d(2.0, 0.0, 0.0);
    exact_timestamp.orientation_vb = Eigen::Quaterniond::Identity();
    size_t inserted_index = 0;
    ASSERT_TRUE(graph.insertNode(
        &nodes, &constraints, exact_timestamp, &inserted_index));
    EXPECT_EQ(1u, inserted_index);
    ASSERT_EQ(3u, nodes.size());
    EXPECT_EQ(fusionTimeFromSeconds(2.0), nodes[1].odometry.stamp);
    EXPECT_EQ(2u, constraints.front().node_index);
}

TEST(FusionPoseGraphTest, RecoverySolveKeepsHistoryBeforeEvidenceBoundaryRigid)
{
    FusionConfig config;
    config.pose_graph.max_iterations = 50;
    config.pose_graph.max_solver_time_sec = 1.0;
    config.pose_graph.vio_relative_translation_sigma_m = 0.1;
    config.pose_graph.vio_relative_translation_sigma_per_meter = 0.01;
    FusionPoseGraph pose_graph(config);

    std::deque<GraphNode> nodes;
    for (size_t index = 0; index < 5; ++index)
    {
        GraphNode node = makeGraphNode(index + 1.0, 0.0);
        node.odometry.position_v =
            Eigen::Vector3d(10.0 * index, 0.0, 0.0);
        node.global_pose = {{10.0 * index, 0.0, 0.0, 0.0}};
        nodes.push_back(node);
    }
    const std::deque<GraphNode> original = nodes;

    std::vector<AbsoluteConstraint> constraints;
    for (size_t index = 2; index < nodes.size(); ++index)
    {
        AbsoluteConstraint constraint;
        constraint.node_index = index;
        constraint.query_id = index + 1;
        constraint.tile_id = "recovery_" + std::to_string(index);
        constraint.candidate_source =
            vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
        constraint.map_position_en =
            Eigen::Vector2d(10.0 * index + 5.0, 2.0);
        constraint.covariance_en = 0.04 * Eigen::Matrix2d::Identity();
        constraints.push_back(constraint);
    }

    ASSERT_TRUE(pose_graph.solve(
        &nodes, constraints, MarginalizationPrior(),
        PoseGraphOptimizationMode::kTranslationOnly,
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::quiet_NaN(), fusionTimeFromSeconds(0),
        std::numeric_limits<double>::quiet_NaN(), fusionTimeFromSeconds(3.0)));

    for (size_t index = 0; index < 2; ++index)
    {
        for (size_t state_index = 0; state_index < 4; ++state_index)
        {
            EXPECT_DOUBLE_EQ(original[index].global_pose[state_index],
                             nodes[index].global_pose[state_index]);
        }
    }
    EXPECT_GT(
        (Eigen::Vector2d(nodes.back().global_pose[0],
                         nodes.back().global_pose[1]) -
         Eigen::Vector2d(original.back().global_pose[0],
                         original.back().global_pose[1])).norm(),
        1.0);
    for (const GraphNode& node : nodes)
    {
        EXPECT_NEAR(0.0, node.global_pose[2], 1e-12);
        EXPECT_NEAR(0.0, node.global_pose[3], 1e-12);
    }
}

TEST(FusionRecoveryEstimatorTest, SelectsTranslationRecoveryAndGatesOutlier)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_baseline_m = 20.0;
    config.bootstrap.min_samples = 4;
    config.bootstrap.min_sample_separation_m = 1.0;
    config.bootstrap.min_pair_baseline_m = 2.0;
    config.bootstrap.min_baseline_m = 40.0;
    config.bootstrap.ransac_threshold_m = 1.0;
    config.bootstrap.max_rmse_m = 0.5;
    config.measurement.minimum_sigma_m = 0.2;
    config.measurement.innovation_minimum_sigma_m = 0.2;
    config.measurement.innovation_chi2_gate = 9.21;
    FusionRecoveryEstimator estimator(config);

    const Eigen::Vector2d correction(6.0, -3.0);
    std::deque<LocalRecoveryObservation> observations;
    for (size_t index = 0; index < 4; ++index)
    {
        LocalRecoveryObservation sample;
        sample.predicted_camera_position_en =
            Eigen::Vector2d(4.0 * index, index % 2 == 0 ? 0.0 : 1.0);
        sample.observation = makeObservation(
            4.0 * index, 0.0,
            sample.predicted_camera_position_en.x() + correction.x(),
            sample.predicted_camera_position_en.y() + correction.y(),
            "tile_" + std::to_string(index), index + 1.0);
        sample.observation.covariance_en =
            0.04 * Eigen::Matrix2d::Identity();
        observations.push_back(sample);
    }

    const LocalRecoverySolution solution = estimator.solveLocal(observations);
    ASSERT_TRUE(solution.valid);
    EXPECT_FALSE(solution.estimates_yaw);
    EXPECT_NEAR(solution.correction.state(0), correction.x(), 1e-6);
    EXPECT_NEAR(solution.correction.state(1), correction.y(), 1e-6);

    double residual_m = 0.0;
    double chi2 = 0.0;
    EXPECT_TRUE(estimator.localProposalConsistent(
        solution.correction, solution.estimates_yaw, observations.back(),
        &residual_m, &chi2));

    LocalRecoveryObservation outlier = observations.back();
    outlier.observation.map_position_en += Eigen::Vector2d(20.0, 0.0);
    EXPECT_FALSE(estimator.localProposalConsistent(
        solution.correction, solution.estimates_yaw, outlier,
        &residual_m, &chi2));
}

TEST(FusionRecoveryEstimatorTest, HandlesAnisotropicTranslationCovariance)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.bootstrap.min_samples = 4;
    config.bootstrap.min_pair_baseline_m = 2.0;
    config.bootstrap.min_sample_separation_m = 1.0;
    config.bootstrap.min_baseline_m = 10.0;
    config.bootstrap.ransac_threshold_m = 0.5;
    config.bootstrap.max_rmse_m = 0.2;
    config.bootstrap.yaw_sigma_floor_deg = 0.1;
    FusionRecoveryEstimator estimator(config);

    const double yaw = 0.0;
    const Eigen::Vector2d translation(7.0, -4.0);
    const Eigen::Vector2d positions[] = {
        {0.0, 0.0}, {5.0, 1.0}, {10.0, -2.0},
        {15.0, 3.0}, {20.0, 0.5}, {25.0, -1.5}};
    const Eigen::Matrix2d covariance_a =
        (Eigen::Matrix2d() << 0.1, 0.0, 0.0, 1.0).finished();
    const Eigen::Matrix2d covariance_b =
        (Eigen::Matrix2d() << 1.0, 0.0, 0.0, 0.1).finished();

    std::deque<LocalRecoveryObservation> proposal;
    for (size_t index = 0; index < 6; ++index)
    {
        LocalRecoveryObservation sample;
        sample.predicted_camera_position_en = positions[index];
        const Eigen::Vector2d map_position =
            loose_vpr_common::rotationMatrix2d(yaw) * positions[index] +
            translation;
        sample.observation = makeObservation(
            positions[index].x(), positions[index].y(), map_position.x(),
            map_position.y(), "tile_" + std::to_string(index),
            static_cast<double>(index + 1));
        sample.observation.covariance_en =
            index % 2 == 0 ? covariance_a : covariance_b;
        proposal.push_back(sample);
    }

    const LocalRecoverySolution solution = estimator.solveLocal(proposal);
    ASSERT_TRUE(solution.valid);
    EXPECT_FALSE(solution.estimates_yaw);
    EXPECT_NEAR(solution.correction.state(0), translation.x(), 1e-6);
    EXPECT_NEAR(solution.correction.state(1), translation.y(), 1e-6);
    EXPECT_TRUE(solution.correction.covariance.allFinite());
}

TEST(FusionRecoveryEstimatorTest, RequiresSpatiallySeparatedInnovationEvidence)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_samples = 4;
    config.recovery.min_sample_separation_m = 3.0;
    config.recovery.min_baseline_m = 12.0;
    config.bootstrap.min_samples = 4;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_baseline_m = 12.0;
    FusionRecoveryEstimator estimator(config);
    std::deque<LocalRecoveryObservation> observations;

    const auto make_rejected_observation = [](double vio_x, double map_x,
                                              const std::string& tile,
                                              double stamp) {
        LocalRecoveryObservation result;
        result.observation = makeObservation(
            vio_x, 0.0, map_x, 0.0, tile, stamp);
        result.predicted_camera_position_en = Eigen::Vector2d(vio_x, 0.0);
        return result;
    };

    estimator.appendLocalObservation(
        &observations, make_rejected_observation(0.0, 20.0, "tile_a", 1.0));
    EXPECT_FALSE(estimator.innovationRejectionEvidenceSufficient(observations));

    // A nearby frame is correlated evidence and must not increase the count.
    estimator.appendLocalObservation(
        &observations, make_rejected_observation(2.0, 22.0, "tile_a", 2.0));
    EXPECT_EQ(1u, observations.size());

    estimator.appendLocalObservation(
        &observations, make_rejected_observation(4.0, 24.0, "tile_b", 3.0));
    estimator.appendLocalObservation(
        &observations, make_rejected_observation(8.0, 28.0, "tile_c", 4.0));
    EXPECT_FALSE(estimator.innovationRejectionEvidenceSufficient(observations));

    estimator.appendLocalObservation(
        &observations, make_rejected_observation(12.0, 32.0, "tile_d", 5.0));
    EXPECT_TRUE(estimator.innovationRejectionEvidenceSufficient(observations));
}

TEST(FusionRecoveryEstimatorTest, AuditsCommittedRecoveryBeforeFullScaleBaseline)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_baseline_m = 20.0;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_pair_baseline_m = 3.0;
    config.bootstrap.min_baseline_m = 120.0;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    FusionRecoveryEstimator estimator(config);
    std::deque<LocalRecoveryObservation> observations;

    for (size_t index = 0; index < 4; ++index)
    {
        const double x = 4.0 * static_cast<double>(index);
        LocalRecoveryObservation sample;
        sample.predicted_camera_position_en = Eigen::Vector2d(x, 0.0);
        sample.observation = makeObservation(
            x, 0.0, x + 11.0, -4.0,
            "tile_" + std::to_string(index), index + 1.0);
        estimator.appendLocalObservation(&observations, sample);
    }

    LocalRecoverySolution short_consensus;
    EXPECT_TRUE(estimator.postRecoveryFailureEvidenceSufficient(
        observations, &short_consensus));
    EXPECT_TRUE(short_consensus.valid);
    EXPECT_GE(short_consensus.baseline_m,
              estimator.localMinimumBaseline());
    // Short evidence can reject the just-committed fixed-scale model, but it
    // is deliberately insufficient to authorize a full recovery by itself.
    EXPECT_FALSE(estimator.innovationRejectionEvidenceSufficient(observations));
}

TEST(FusionRecoveryEstimatorTest, IndependentlyConfirmsOrContradictsTrackingHealthProbe)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_baseline_m = 20.0;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_pair_baseline_m = 3.0;
    config.bootstrap.min_baseline_m = 120.0;
    config.bootstrap.ransac_threshold_m = 2.0;
    config.bootstrap.max_rmse_m = 1.0;
    config.measurement.innovation_minimum_sigma_m = 0.5;
    config.measurement.innovation_chi2_gate = 9.21;
    FusionRecoveryEstimator estimator(config);

    const Eigen::Vector2d tracking_correction(15.0, -3.0);
    std::deque<LocalRecoveryObservation> tracking_suspicion;
    for (size_t index = 0; index < 4; ++index)
    {
        const double x = 4.0 * static_cast<double>(index);
        LocalRecoveryObservation sample;
        sample.predicted_camera_position_en = Eigen::Vector2d(x, 0.0);
        sample.observation = makeObservation(
            x, 0.0, x + tracking_correction.x(),
            tracking_correction.y(), "predicted_" + std::to_string(index),
            static_cast<double>(index + 1));
        estimator.appendLocalObservation(&tracking_suspicion, sample);
    }

    LocalRecoverySolution seed;
    ASSERT_TRUE(estimator.postRecoveryFailureEvidenceSufficient(
        tracking_suspicion, &seed));
    ASSERT_TRUE(seed.valid);
    EXPECT_FALSE(estimator.innovationRejectionEvidenceSufficient(
        tracking_suspicion));

    std::deque<LocalRecoveryObservation> independent_confirmation;
    std::deque<LocalRecoveryObservation> coherent_alternative;
    const Eigen::Vector2d alternative_correction(-14.0, 6.0);
    for (size_t index = 0; index < 4; ++index)
    {
        const double x = 20.0 + 4.0 * static_cast<double>(index);
        LocalRecoveryObservation confirming;
        confirming.predicted_camera_position_en = Eigen::Vector2d(x, 0.0);
        confirming.observation = makeObservation(
            x, 0.0, x + tracking_correction.x() + 0.1,
            tracking_correction.y() - 0.1,
            "global_confirm_" + std::to_string(index),
            static_cast<double>(index + 10));
        double residual_m = 0.0;
        double normalized_residual = 0.0;
        EXPECT_TRUE(estimator.localProposalConsistent(
            seed.correction, seed.estimates_yaw, confirming,
            &residual_m, &normalized_residual));
        estimator.appendLocalObservation(
            &independent_confirmation, confirming);

        LocalRecoveryObservation alternative = confirming;
        alternative.observation.map_position_en =
            alternative.predicted_camera_position_en +
            alternative_correction;
        alternative.observation.tile_id =
            "global_alternative_" + std::to_string(index);
        EXPECT_FALSE(estimator.localProposalConsistent(
            seed.correction, seed.estimates_yaw, alternative,
            &residual_m, &normalized_residual));
        estimator.appendLocalObservation(&coherent_alternative, alternative);
    }

    EXPECT_TRUE(estimator.postRecoveryFailureEvidenceSufficient(
        independent_confirmation));
    EXPECT_TRUE(estimator.postRecoveryFailureEvidenceSufficient(
        coherent_alternative));
    // Either short global pool may only confirm or reject the probe.  Neither
    // is sufficient to authorize a full recovery solve by itself.
    EXPECT_FALSE(estimator.innovationRejectionEvidenceSufficient(
        independent_confirmation));
    EXPECT_FALSE(estimator.innovationRejectionEvidenceSufficient(
        coherent_alternative));
}

TEST(FusionRecoveryEstimatorTest, BuildsRankedSparseRecoveryPositionHypotheses)
{
    FusionConfig config;
    config.bootstrap.min_sample_separation_m = 1.0;
    config.bootstrap.ransac_threshold_m = 2.0;
    config.measurement.innovation_minimum_sigma_m = 0.5;
    FusionRecoveryEstimator estimator(config);
    std::deque<LocalRecoveryObservation> observations;

    const auto append = [&estimator, &observations](
        double predicted_x, double correction_x, double correction_y,
        const std::string& tile, double stamp) {
        LocalRecoveryObservation sample;
        sample.predicted_camera_position_en =
            Eigen::Vector2d(predicted_x, 0.0);
        sample.observation = makeObservation(
            predicted_x, 0.0,
            predicted_x + correction_x, correction_y, tile, stamp);
        sample.observation.covariance_en =
            Eigen::Matrix2d::Identity();
        estimator.appendLocalObservation(&observations, sample);
    };

    append(0.0, 12.0, -4.0, "tile_a", 1.0);
    append(5.0, 12.4, -3.8, "tile_b", 2.0);
    append(10.0, 11.7, -4.2, "tile_c", 3.0);
    append(15.0, -25.0, 30.0, "outlier", 4.0);

    const std::vector<RecoveryPositionHypothesis> hypotheses =
        estimator.recoveryPositionHypotheses(observations, 3);
    ASSERT_GE(hypotheses.size(), 2u);
    EXPECT_EQ(3u, hypotheses.front().support_count);
    EXPECT_NEAR(12.0, hypotheses.front().correction_en.x(), 0.3);
    EXPECT_NEAR(-4.0, hypotheses.front().correction_en.y(), 0.3);
    EXPECT_GE(hypotheses.front().support_baseline_m, 10.0);
    EXPECT_LT(hypotheses.front().rmse_m, 0.5);
    EXPECT_EQ(1u, hypotheses[1].support_count);
}

TEST(FusionRecoveryEstimatorTest, RejectsSpatiallySeparatedButIncoherentInnovationEvidence)
{
    FusionConfig config;
    config.bootstrap.min_samples = 4;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_baseline_m = 12.0;
    config.bootstrap.ransac_threshold_m = 3.0;
    FusionRecoveryEstimator estimator(config);
    std::deque<LocalRecoveryObservation> observations;

    for (int index = 0; index < 4; ++index)
    {
        const double position = 4.0 * index;
        LocalRecoveryObservation sample;
        sample.observation = makeObservation(
            position, 0.0,
            position + (index % 2 == 0 ? 20.0 : -20.0), 0.0,
            "tile_" + std::to_string(index), index + 1.0);
        sample.predicted_camera_position_en = Eigen::Vector2d(position, 0.0);
        estimator.appendLocalObservation(&observations, sample);
    }

    EXPECT_EQ(4u, observations.size());
    EXPECT_FALSE(estimator.innovationRejectionEvidenceSufficient(observations));
}

TEST(FusionRecoveryEstimatorTest, KeepsInnovationEvidenceCausal)
{
    FusionConfig config;
    config.bootstrap.min_sample_separation_m = 1.0;
    FusionRecoveryEstimator estimator(config);
    std::deque<LocalRecoveryObservation> observations;

    LocalRecoveryObservation newest;
    newest.observation = makeObservation(
        0.0, 0.0, 10.0, 0.0, "tile_a", 2.0);
    newest.predicted_camera_position_en = Eigen::Vector2d::Zero();
    estimator.appendLocalObservation(&observations, newest);

    LocalRecoveryObservation older;
    older.observation = makeObservation(
        5.0, 0.0, 15.0, 0.0, "tile_b", 1.0);
    older.predicted_camera_position_en = Eigen::Vector2d(5.0, 0.0);
    estimator.appendLocalObservation(&observations, older);

    EXPECT_EQ(1u, observations.size());
    EXPECT_DOUBLE_EQ(2.0, observations.front().observation.stamp.seconds());
}

TEST(FusionRecoveryEstimatorTest, RejectsStatisticallyInsignificantLocalYaw)
{
    FusionConfig config;
    config.bootstrap.yaw_sigma_floor_deg = 3.0;
    FusionRecoveryEstimator estimator(config);

    LocalRecoverySolution solution;
    solution.valid = true;
    solution.estimates_yaw = true;
    solution.correction.covariance(2, 2) =
        std::pow(loose_vpr_common::degreesToRadians(3.0), 2.0);
    solution.correction.state(2) =
        loose_vpr_common::degreesToRadians(1.0);
    EXPECT_FALSE(estimator.localYawEstimateIsSignificant(solution));

    solution.correction.state(2) =
        loose_vpr_common::degreesToRadians(4.0);
    EXPECT_TRUE(estimator.localYawEstimateIsSignificant(solution));
}

TEST(FusionRecoveryEstimatorTest, SelectsTranslationOnHeldOutValidation)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_pair_baseline_m = 2.0;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    config.bootstrap.yaw_sigma_floor_deg = 3.0;
    FusionRecoveryEstimator estimator(config);

    const Eigen::Vector2d translation(20.0, -5.0);
    const double small_yaw = loose_vpr_common::degreesToRadians(1.0);
    std::deque<LocalRecoveryObservation> proposal;
    std::deque<LocalRecoveryObservation> validation;
    const auto append = [&translation, small_yaw](
        std::deque<LocalRecoveryObservation>* target,
        double x, double y, bool apply_yaw, double stamp) {
        const Eigen::Vector2d position_v(x, y);
        Eigen::Vector2d corrected_position = position_v;
        if (apply_yaw)
            corrected_position =
                loose_vpr_common::rotationMatrix2d(small_yaw) * position_v;
        const Eigen::Vector2d position_m = corrected_position + translation;
        LocalRecoveryObservation sample;
        sample.observation = makeObservation(
            x, y, position_m.x(), position_m.y(),
            "tile_a", stamp);
        sample.predicted_camera_position_en = position_v;
        target->push_back(sample);
    };
    append(&proposal, 0.0, 0.0, true, 1.0);
    append(&proposal, 30.0, 1.0, true, 2.0);
    append(&proposal, 60.0, -1.0, true, 3.0);
    append(&proposal, 90.0, 0.5, true, 4.0);
    append(&validation, 120.0, 0.0, false, 5.0);
    append(&validation, 150.0, 1.0, false, 6.0);
    append(&validation, 180.0, -1.0, false, 7.0);
    append(&validation, 210.0, 0.5, false, 8.0);

    LocalRecoverySolution translation_candidate;
    LocalRecoverySolution se2_candidate;
    LocalModelSelectionDiagnostic diagnostic;
    const LocalRecoverySolution selected = estimator.solveLocalValidated(
        proposal, validation, &translation_candidate, &se2_candidate,
        &diagnostic);
    ASSERT_TRUE(selected.valid);
    EXPECT_FALSE(selected.estimates_yaw);
    EXPECT_TRUE(translation_candidate.valid);
    EXPECT_TRUE(se2_candidate.valid);
    EXPECT_FALSE(estimator.localYawEstimateIsSignificant(se2_candidate));
    EXPECT_GE(selected.validation_inlier_count, 4u);
    EXPECT_TRUE(diagnostic.evaluated);
    EXPECT_EQ("translation", diagnostic.selected_model);
    EXPECT_EQ("se2_yaw_insignificant_and_rmse_margin_not_met",
              diagnostic.reason);
    EXPECT_EQ(4u, diagnostic.validation_sample_count);
    EXPECT_EQ(1u, diagnostic.validation_unique_tile_count);
    EXPECT_DOUBLE_EQ(1.0, diagnostic.validation_effective_tile_count);
    EXPECT_FALSE(diagnostic.se2_yaw_significant);
    EXPECT_FALSE(diagnostic.se2_rmse_margin_met);
    EXPECT_EQ(4u, translation_candidate.validation_statistic_count);
    EXPECT_TRUE(std::isfinite(translation_candidate.validation_chi2_sum));
    EXPECT_TRUE(std::isfinite(translation_candidate.validation_nll));
    EXPECT_LT(diagnostic.se2_yaw_sigma_raw_deg,
              diagnostic.se2_yaw_sigma_final_deg);
}

TEST(FusionRecoveryEstimatorTest, SelectsSignificantSe2WhenValidationNeedsYaw)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_pair_baseline_m = 2.0;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    config.bootstrap.yaw_sigma_floor_deg = 0.2;
    FusionRecoveryEstimator estimator(config);

    const Eigen::Vector2d translation(20.0, -5.0);
    const double yaw = loose_vpr_common::degreesToRadians(1.0);
    std::deque<LocalRecoveryObservation> proposal;
    std::deque<LocalRecoveryObservation> validation;
    const auto append = [&translation, yaw](
        std::deque<LocalRecoveryObservation>* target,
        double x, double y, double stamp) {
        const Eigen::Vector2d position_v(x, y);
        const Eigen::Vector2d position_m =
            loose_vpr_common::rotationMatrix2d(yaw) * position_v +
            translation;
        LocalRecoveryObservation sample;
        sample.observation = makeObservation(
            x, y, position_m.x(), position_m.y(), "tile_a", stamp);
        sample.predicted_camera_position_en = position_v;
        target->push_back(sample);
    };
    append(&proposal, 0.0, 0.0, 1.0);
    append(&proposal, 100.0, 1.0, 2.0);
    append(&proposal, 200.0, -1.0, 3.0);
    append(&proposal, 300.0, 0.5, 4.0);
    append(&validation, 400.0, 0.0, 5.0);
    append(&validation, 500.0, 1.0, 6.0);
    append(&validation, 600.0, -1.0, 7.0);
    append(&validation, 700.0, 0.5, 8.0);

    LocalRecoverySolution translation_candidate;
    LocalRecoverySolution se2_candidate;
    LocalModelSelectionDiagnostic diagnostic;
    const LocalRecoverySolution selected = estimator.solveLocalValidated(
        proposal, validation, &translation_candidate, &se2_candidate,
        &diagnostic);
    ASSERT_TRUE(selected.valid);
    EXPECT_TRUE(se2_candidate.valid);
    EXPECT_TRUE(estimator.localYawEstimateIsSignificant(se2_candidate));
    EXPECT_TRUE(selected.estimates_yaw);
    EXPECT_LT(se2_candidate.validation_rmse_m,
              translation_candidate.validation_rmse_m);
    EXPECT_TRUE(diagnostic.evaluated);
    EXPECT_EQ("se2", diagnostic.selected_model);
    EXPECT_EQ("translation_validation_invalid", diagnostic.reason);
    EXPECT_TRUE(diagnostic.se2_yaw_significant);
    EXPECT_FALSE(diagnostic.se2_rmse_margin_met);
    EXPECT_EQ(4u, se2_candidate.validation_statistic_count);
    EXPECT_TRUE(std::isfinite(se2_candidate.validation_chi2_sum));
    EXPECT_TRUE(std::isfinite(se2_candidate.validation_nll));
    EXPECT_EQ(proposal.size(), se2_candidate.inliers.size());
    EXPECT_EQ(proposal.size() + validation.size(), selected.inliers.size());
    EXPECT_EQ(proposal.size() + validation.size() - 1,
              selected.inliers.back());
    EXPECT_DOUBLE_EQ(se2_candidate.validation_rmse_m,
                     selected.validation_rmse_m);
}

TEST(FusionRecoveryEstimatorTest, HeldOutSamplesDoNotChangeProposalCandidates)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    FusionRecoveryEstimator estimator(config);

    const auto sample = [](double x, double offset_x, double stamp) {
        LocalRecoveryObservation observation;
        observation.predicted_camera_position_en = Eigen::Vector2d(x, 0.0);
        observation.observation = makeObservation(
            x, 0.0, x + offset_x, -3.0, "tile_a", stamp);
        return observation;
    };
    std::deque<LocalRecoveryObservation> proposal;
    std::deque<LocalRecoveryObservation> first_validation;
    std::deque<LocalRecoveryObservation> second_validation;
    for (size_t index = 0; index < 4; ++index)
    {
        proposal.push_back(sample(20.0 * index, 6.0, index + 1.0));
        first_validation.push_back(
            sample(80.0 + 20.0 * index, 6.0, index + 5.0));
        second_validation.push_back(
            sample(80.0 + 20.0 * index, 8.0, index + 5.0));
    }

    LocalRecoverySolution first_translation;
    LocalRecoverySolution first_se2;
    LocalRecoverySolution second_translation;
    LocalRecoverySolution second_se2;
    const LocalRecoverySolution first = estimator.solveLocalValidated(
        proposal, first_validation, &first_translation, &first_se2);
    const LocalRecoverySolution second = estimator.solveLocalValidated(
        proposal, second_validation, &second_translation, &second_se2);
    ASSERT_TRUE(first.valid);
    ASSERT_TRUE(second.valid);
    ASSERT_TRUE(first_translation.valid);
    ASSERT_TRUE(first_se2.valid);
    ASSERT_TRUE(second_translation.valid);
    ASSERT_TRUE(second_se2.valid);
    EXPECT_TRUE(first_translation.correction.state.isApprox(
        second_translation.correction.state, 1e-12));
    EXPECT_TRUE(first_translation.correction.covariance.isApprox(
        second_translation.correction.covariance, 1e-12));
    EXPECT_TRUE(first_se2.correction.state.isApprox(
        second_se2.correction.state, 1e-12));
    EXPECT_TRUE(first_se2.correction.covariance.isApprox(
        second_se2.correction.covariance, 1e-12));
    EXPECT_EQ(first_translation.inliers, second_translation.inliers);
    EXPECT_EQ(first_se2.inliers, second_se2.inliers);
    EXPECT_NEAR(6.0, second_translation.correction.state(0), 1e-12);
    EXPECT_NEAR(0.0, first_translation.validation_rmse_m, 1e-12);
    EXPECT_NEAR(2.0, second_translation.validation_rmse_m, 1e-12);
    EXPECT_NEAR(7.0, second.correction.state(0), 1e-12);
}

TEST(FusionRecoveryEstimatorTest, CombinedFitCannotRescueConflictingHeldOutSamples)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    FusionRecoveryEstimator estimator(config);

    const auto sample = [](double x, double offset_x, double stamp) {
        LocalRecoveryObservation observation;
        observation.predicted_camera_position_en = Eigen::Vector2d(x, 0.0);
        observation.observation = makeObservation(
            x, 0.0, x + offset_x, 0.0, "tile_a", stamp);
        return observation;
    };
    std::deque<LocalRecoveryObservation> proposal;
    std::deque<LocalRecoveryObservation> validation;
    for (size_t index = 0; index < 4; ++index)
        proposal.push_back(sample(20.0 * index, 0.0, index + 1.0));
    for (size_t index = 0; index < 8; ++index)
        validation.push_back(
            sample(80.0 + 20.0 * index, 12.0, index + 5.0));
    std::deque<LocalRecoveryObservation> combined = proposal;
    combined.insert(combined.end(), validation.begin(), validation.end());

    // A joint fit can select the larger validation cluster, but that must
    // not retroactively validate the contradictory proposal prediction.
    const LocalRecoverySolution joint = estimator.solveLocal(combined);
    ASSERT_TRUE(joint.valid);
    EXPECT_NEAR(12.0, joint.correction.state(0), 1e-12);

    LocalRecoverySolution translation;
    LocalRecoverySolution se2;
    LocalModelSelectionDiagnostic diagnostic;
    const LocalRecoverySolution selected = estimator.solveLocalValidated(
        proposal, validation, &translation, &se2, &diagnostic);
    EXPECT_FALSE(selected.valid);
    ASSERT_TRUE(translation.valid);
    EXPECT_NEAR(0.0, translation.correction.state(0), 1e-12);
    EXPECT_EQ(0u, translation.validation_inlier_count);
    EXPECT_EQ(validation.size(), translation.validation_statistic_count);
    EXPECT_GT(translation.validation_mean_chi2,
              config.measurement.innovation_chi2_gate);
    EXPECT_EQ("rejected", diagnostic.selected_model);
    EXPECT_FALSE(diagnostic.translation_valid);
    EXPECT_FALSE(diagnostic.se2_valid);
}

TEST(FusionRecoveryEstimatorTest, FinalRefitUsesCombinedIndicesAndKeepsHeldOutScores)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    FusionRecoveryEstimator estimator(config);

    const auto sample = [](double x, double offset_x, double stamp) {
        LocalRecoveryObservation observation;
        observation.predicted_camera_position_en = Eigen::Vector2d(x, 0.0);
        observation.observation = makeObservation(
            x, 0.0, x + offset_x, -3.0, "tile_a", stamp);
        return observation;
    };
    std::deque<LocalRecoveryObservation> proposal;
    std::deque<LocalRecoveryObservation> validation;
    for (size_t index = 0; index < 4; ++index)
    {
        proposal.push_back(sample(20.0 * index, 6.0, index + 1.0));
        validation.push_back(
            sample(80.0 + 20.0 * index, 8.0, index + 5.0));
    }
    validation.push_back(sample(160.0, 46.0, 9.0));

    LocalRecoverySolution translation;
    LocalRecoverySolution se2;
    LocalModelSelectionDiagnostic diagnostic;
    const LocalRecoverySolution selected = estimator.solveLocalValidated(
        proposal, validation, &translation, &se2, &diagnostic);
    ASSERT_TRUE(selected.valid);
    EXPECT_FALSE(selected.estimates_yaw);
    EXPECT_NEAR(6.0, translation.correction.state(0), 1e-12);
    EXPECT_NEAR(7.0, selected.correction.state(0), 1e-12);
    EXPECT_NEAR(1.0, selected.rmse_m, 1e-12);
    EXPECT_NEAR(2.0, selected.validation_rmse_m, 1e-12);
    EXPECT_EQ(proposal.size(), translation.inliers.size());
    ASSERT_EQ(8u, selected.inliers.size());
    for (size_t index = 0; index < selected.inliers.size(); ++index)
        EXPECT_EQ(index, selected.inliers[index]);
    EXPECT_EQ(4u, selected.validation_inlier_count);
    // The rejected observation must still contribute to held-out scores.
    EXPECT_EQ(validation.size(), selected.validation_statistic_count);
    EXPECT_DOUBLE_EQ(translation.validation_chi2_sum,
                     selected.validation_chi2_sum);
    EXPECT_DOUBLE_EQ(translation.validation_mean_chi2,
                     selected.validation_mean_chi2);
    EXPECT_DOUBLE_EQ(translation.validation_nll, selected.validation_nll);
    EXPECT_DOUBLE_EQ(translation.validation_baseline_m,
                     selected.validation_baseline_m);
    EXPECT_DOUBLE_EQ(diagnostic.translation.validation_rmse_m,
                     selected.validation_rmse_m);
    EXPECT_DOUBLE_EQ(diagnostic.translation.validation_chi2_sum,
                     selected.validation_chi2_sum);
}

TEST(FusionRecoveryEstimatorTest, RetainsProposalOneSampleShortOfValidation)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_baseline_m = 20.0;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_pair_baseline_m = 5.0;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_baseline_m = 120.0;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    FusionRecoveryEstimator estimator(config);

    std::deque<LocalRecoveryObservation> proposal;
    std::deque<LocalRecoveryObservation> validation;
    const Eigen::Vector2d correction(18.0, -4.0);
    const auto append = [&correction](
        std::deque<LocalRecoveryObservation>* target,
        double position, double stamp) {
        LocalRecoveryObservation sample;
        sample.predicted_camera_position_en =
            Eigen::Vector2d(position, 0.0);
        sample.observation = makeObservation(
            position, 0.0, position + correction.x(), correction.y(),
            "tile_" + std::to_string(static_cast<int>(stamp)), stamp);
        target->push_back(sample);
    };
    append(&proposal, 0.0, 1.0);
    append(&proposal, 4.0, 2.0);
    append(&proposal, 8.0, 3.0);
    append(&proposal, 12.0, 4.0);
    append(&validation, 20.0, 5.0);
    append(&validation, 25.0, 6.0);
    append(&validation, 30.3, 7.0);

    LocalRecoverySolution translation_candidate;
    LocalRecoverySolution se2_candidate;
    const LocalRecoverySolution selected = estimator.solveLocalValidated(
        proposal, validation, &translation_candidate, &se2_candidate);
    EXPECT_FALSE(selected.valid);
    ASSERT_TRUE(translation_candidate.valid);
    EXPECT_EQ(3u, translation_candidate.validation_inlier_count);
    EXPECT_NEAR(10.3, translation_candidate.validation_baseline_m, 1e-9);
    EXPECT_TRUE(estimator.localValidationNeedsMoreEvidence(
        translation_candidate, se2_candidate, false));
}

TEST(FusionRecoveryEstimatorTest, ResetsProposalFarFromValidationGates)
{
    FusionConfig config;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_pair_baseline_m = 5.0;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_baseline_m = 120.0;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    FusionRecoveryEstimator estimator(config);

    LocalRecoverySolution weak_candidate;
    weak_candidate.valid = true;
    weak_candidate.validation_inlier_count = 1;
    weak_candidate.validation_baseline_m = 0.0;
    weak_candidate.validation_rmse_m = 1.0;
    EXPECT_FALSE(estimator.localValidationNeedsMoreEvidence(
        weak_candidate, LocalRecoverySolution(), false));
}

TEST(FusionRecoveryEstimatorTest, CoherentContradictionOverridesNearValidation)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_baseline_m = 20.0;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_pair_baseline_m = 5.0;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_baseline_m = 120.0;
    config.bootstrap.ransac_threshold_m = 8.0;
    config.bootstrap.max_rmse_m = 5.0;
    FusionRecoveryEstimator estimator(config);

    LocalRecoverySolution near_candidate;
    near_candidate.valid = true;
    near_candidate.validation_inlier_count = 3;
    near_candidate.validation_baseline_m = 10.3;
    near_candidate.validation_rmse_m = 1.0;

    std::deque<LocalRecoveryObservation> contradictions;
    for (size_t index = 0; index < 4; ++index)
    {
        const double position = 4.0 * static_cast<double>(index);
        LocalRecoveryObservation sample;
        sample.predicted_camera_position_en =
            Eigen::Vector2d(position, 0.0);
        sample.observation = makeObservation(
            position, 0.0, position - 14.0, 6.0,
            "alternative_" + std::to_string(index), index + 1.0);
        estimator.appendLocalObservation(&contradictions, sample);
    }
    EXPECT_TRUE(estimator.postRecoveryFailureEvidenceSufficient(
        contradictions));
    EXPECT_FALSE(estimator.localValidationNeedsMoreEvidence(
        near_candidate, LocalRecoverySolution(), true));
}

TEST(FusionRecoveryEstimatorTest, UsesShortIndependentSim2ValidationBudget)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_baseline_m = 20.0;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_pair_baseline_m = 2.0;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_baseline_m = 120.0;
    FusionRecoveryEstimator estimator(config);

    std::deque<Observation> validation;
    validation.push_back(makeObservation(0.0, 0.0, 0.0, 0.0, "tile_a", 1.0));
    validation.push_back(makeObservation(4.0, 0.0, 4.0, 0.0, "tile_a", 2.0));
    validation.push_back(makeObservation(8.0, 0.0, 8.0, 0.0, "tile_b", 3.0));
    EXPECT_FALSE(estimator.shortValidationEvidenceSufficient(validation));

    validation.push_back(makeObservation(12.0, 0.0, 12.0, 0.0, "tile_b", 4.0));
    EXPECT_TRUE(estimator.shortValidationEvidenceSufficient(validation));

    validation.back().camera_position_v.x() = 6.0;
    EXPECT_FALSE(estimator.shortValidationEvidenceSufficient(validation));
}

TEST(FusionRecoveryEstimatorTest, RequiresSeparatedHealthyBaselineBeforeArming)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_sample_separation_m = 3.0;
    config.recovery.min_baseline_m = 20.0;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_pair_baseline_m = 3.0;
    config.bootstrap.min_baseline_m = 120.0;
    FusionRecoveryEstimator estimator(config);
    std::deque<Observation> healthy;

    estimator.appendObservation(
        &healthy, makeObservation(0.0, 0.0, 0.0, 0.0, "tile_a", 1.0));
    estimator.appendObservation(
        &healthy, makeObservation(4.0, 0.0, 4.0, 0.0, "tile_a", 2.0));
    estimator.appendObservation(
        &healthy, makeObservation(8.0, 0.0, 8.0, 0.0, "tile_b", 3.0));
    EXPECT_FALSE(estimator.shortValidationEvidenceSufficient(healthy));

    // A correlated frame cannot arm the monitor merely by increasing the
    // frame count; the healthy evidence must add independent geometry.
    estimator.appendObservation(
        &healthy, makeObservation(10.0, 0.0, 10.0, 0.0, "tile_b", 4.0));
    EXPECT_EQ(3u, healthy.size());
    EXPECT_FALSE(estimator.shortValidationEvidenceSufficient(healthy));

    estimator.appendObservation(
        &healthy, makeObservation(12.0, 0.0, 12.0, 0.0, "tile_c", 5.0));
    EXPECT_TRUE(estimator.shortValidationEvidenceSufficient(healthy));
}

TEST(FusionRecoveryEstimatorTest, RequiresMaterialTrackingScaleDrift)
{
    FusionConfig config;
    config.bootstrap.ransac_threshold_m = 8.0;
    FusionRecoveryEstimator estimator(config);

    // A 0.5% scale change over 120 m explains less than half the geometry
    // gate and must remain in ordinary tracking.
    EXPECT_FALSE(estimator.trackingScaleChangeIsMaterial(
        1.00, 1.005, 120.0));
    // A 5% change over the same independently observed baseline explains
    // six metres and is sufficient to classify the frozen scale as stale.
    EXPECT_TRUE(estimator.trackingScaleChangeIsMaterial(
        1.00, 1.05, 120.0));
    EXPECT_FALSE(estimator.trackingScaleChangeIsMaterial(
        0.0, 1.05, 120.0));
}

TEST(FusionRecoveryEstimatorTest, GlobalScaleConfirmationUsesChi2Consistency)
{
    FusionConfig config;
    config.measurement.innovation_chi2_gate = 9.21;
    FusionRecoveryEstimator estimator(config);

    EXPECT_EQ(ScaleConfirmationVote::kCandidate,
              estimator.scaleConfirmationVote(3.0, 10.0));
    EXPECT_EQ(ScaleConfirmationVote::kCurrent,
              estimator.scaleConfirmationVote(11.0, 2.0));
    EXPECT_EQ(ScaleConfirmationVote::kAmbiguous,
              estimator.scaleConfirmationVote(3.0, 5.0));
    EXPECT_EQ(ScaleConfirmationVote::kNeither,
              estimator.scaleConfirmationVote(10.0, 12.0));
}

TEST(FusionRecoveryEstimatorTest, AccumulatesAmbiguousGlobalScaleEvidence)
{
    FusionConfig config;
    config.measurement.innovation_chi2_gate = 9.21;
    config.bootstrap.ransac_threshold_m = 8.0;
    FusionRecoveryEstimator estimator(config);

    Observation observation = makeObservation(
        0.0, 0.0, 0.0, 0.0, "tile_a", 1.0);
    observation.covariance_en = 25.0 * Eigen::Matrix2d::Identity();
    const ScaleConfirmationEvidence evidence =
        estimator.scaleConfirmationEvidence(
            observation, Eigen::Vector2d(0.0, 0.0),
            Eigen::Vector2d(4.0, 0.0));
    ASSERT_TRUE(evidence.valid);
    EXPECT_EQ(ScaleConfirmationVote::kAmbiguous, evidence.vote);
    EXPECT_NEAR(evidence.candidate_chi2, 0.0, 1e-12);
    EXPECT_NEAR(evidence.current_chi2, 0.64, 1e-12);
    EXPECT_GT(evidence.chi2_difference, 0.0);

    // No single sample excludes the current scale, but enough independent
    // samples can make the candidate statistically decisive.
    EXPECT_EQ(ScaleConfirmationVote::kAmbiguous,
              estimator.accumulatedScaleConfirmationVote(
                  0.0, 9.0 * 0.64, true));
    EXPECT_EQ(ScaleConfirmationVote::kCandidate,
              estimator.accumulatedScaleConfirmationVote(
                  0.0, 15.0 * 0.64, true));
    EXPECT_EQ(ScaleConfirmationVote::kCurrent,
              estimator.accumulatedScaleConfirmationVote(
                  15.0 * 0.64, 0.0, true));
    EXPECT_EQ(ScaleConfirmationVote::kAmbiguous,
              estimator.accumulatedScaleConfirmationVote(
                  6.0, 6.0, true));
    EXPECT_EQ(ScaleConfirmationVote::kAmbiguous,
              estimator.accumulatedScaleConfirmationVote(
                  0.0, 15.0 * 0.64, false));

    const ScaleConfirmationEvidence inflated =
        estimator.scaleConfirmationEvidence(
            observation, Eigen::Vector2d(0.0, 0.0),
            Eigen::Vector2d(4.0, 0.0), 4.0);
    ASSERT_TRUE(inflated.valid);
    EXPECT_NEAR(inflated.chi2_difference,
                0.25 * evidence.chi2_difference, 1e-12);

    // Six metres is material for local scale tracking, but a global probe
    // must wait until the hypotheses separate by the full geometric gate.
    EXPECT_TRUE(estimator.trackingScaleChangeIsMaterial(
        1.00, 1.05, 120.0));
    EXPECT_FALSE(estimator.trackingScaleChangeIsGloballyDiscriminable(
        1.00, 1.05, 120.0));
    EXPECT_TRUE(estimator.trackingScaleChangeIsGloballyDiscriminable(
        1.00, 1.05, 120.0, true));
    EXPECT_TRUE(estimator.trackingScaleChangeIsGloballyDiscriminable(
        1.00, 1.07, 120.0));
    EXPECT_FALSE(estimator.trackingScaleChangeIsGloballyDiscriminable(
        0.0, 1.07, 120.0));
}

TEST(FusionRecoveryEstimatorTest, ShortValidationDoesNotRelaxFullSim2Solve)
{
    FusionConfig config;
    config.recovery.local_min_samples = 4;
    config.recovery.min_baseline_m = 20.0;
    config.bootstrap.min_samples = 8;
    config.bootstrap.min_unique_tiles = 3;
    config.bootstrap.min_pair_baseline_m = 2.0;
    config.bootstrap.min_sample_separation_m = 3.0;
    config.bootstrap.min_baseline_m = 120.0;
    config.bootstrap.ransac_threshold_m = 0.5;
    config.bootstrap.max_rmse_m = 0.2;
    FusionRecoveryEstimator recovery_estimator(config);
    FusionBootstrapEstimator bootstrap_estimator(config);

    const double scale = 1.08;
    const double yaw = loose_vpr_common::degreesToRadians(7.0);
    const Eigen::Vector2d translation(30.0, -12.0);
    const auto append_consistent =
        [&scale, &yaw, &translation](std::deque<Observation>* observations,
                                    double x_v, double y_v,
                                    const std::string& tile_id, double stamp) {
            const Eigen::Vector2d position_v(x_v, y_v);
            const Eigen::Vector2d position_m =
                scale * loose_vpr_common::rotationMatrix2d(yaw) * position_v +
                translation;
            observations->push_back(makeObservation(
                position_v.x(), position_v.y(), position_m.x(), position_m.y(),
                tile_id, stamp));
        };

    std::deque<Observation> validation;
    append_consistent(&validation, 160.0, 0.0, "tile_c", 9.0);
    append_consistent(&validation, 164.0, 1.0, "tile_c", 10.0);
    append_consistent(&validation, 168.0, -1.0, "tile_d", 11.0);
    append_consistent(&validation, 172.0, 0.0, "tile_d", 12.0);
    ASSERT_TRUE(recovery_estimator.shortValidationEvidenceSufficient(validation));
    EXPECT_FALSE(bootstrap_estimator.solve(validation, true).valid);

    std::deque<Observation> confirmed;
    for (size_t index = 0; index < 8; ++index)
    {
        append_consistent(
            &confirmed, 20.0 * static_cast<double>(index),
            index % 2 == 0 ? 0.0 : 2.0,
            "tile_" + std::to_string(index % 3),
            static_cast<double>(index + 1));
    }
    confirmed.insert(confirmed.end(), validation.begin(), validation.end());
    const BootstrapSolution solution = bootstrap_estimator.solve(confirmed, true);
    ASSERT_TRUE(solution.valid);
    EXPECT_GE(solution.inliers.size(), 8u);
    EXPECT_GE(solution.baseline_m, config.bootstrap.min_baseline_m);
    EXPECT_NEAR(solution.scale, scale, 1e-6);
}

TEST(FusionMeasurementAdapterTest, EnforcesPredictionContract)
{
    FusionConfig config;
    FusionMeasurementAdapter adapter(config);
    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    measurement.header.stamp = fusionTimeFromSeconds(10.0);
    measurement.header.frame_id = "camera_optical";
    measurement.contract_version =
        vpr_loose_msgs::msg::LooseVprMeasurement::CONTRACT_VERSION;
    measurement.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID;
    measurement.candidate_source =
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL;
    measurement.tile_id = "tile";
    measurement.extrinsic_valid = true;
    measurement.extrinsic_stamp = measurement.header.stamp;
    measurement.body_to_camera.rotation.w = 1.0;
    measurement.longitude_deg = 108.2;
    measurement.latitude_deg = 34.1;
    measurement.horizontal_covariance_enu[0] = 4.0;
    measurement.horizontal_covariance_enu[3] = 4.0;
    measurement.covariance_type =
        vpr_loose_msgs::msg::LooseVprMeasurement::COVARIANCE_APPROXIMATED;
    EXPECT_TRUE(adapter.validPositionMeasurement(measurement));

    measurement.candidate_source =
        vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION;
    EXPECT_FALSE(adapter.validPositionMeasurement(measurement));

    measurement.fused_prediction_valid = true;
    measurement.fused_prediction_east_m = 100.0;
    measurement.fused_prediction_north_m = 200.0;
    measurement.predicted_tile_id = "primary_tile";
    measurement.predicted_tile_distance_m = 5.0;
    measurement.tile_id = measurement.predicted_tile_id;
    EXPECT_TRUE(adapter.validPositionMeasurement(measurement));

    // Matcher may select a bounded neighbour of the primary predicted tile.
    measurement.tile_id = "neighbour_tile";
    EXPECT_TRUE(adapter.validPositionMeasurement(measurement));

    measurement.predicted_tile_id.clear();
    EXPECT_FALSE(adapter.validPositionMeasurement(measurement));
    measurement.predicted_tile_id = "primary_tile";
    measurement.predicted_tile_distance_m = -1.0;
    EXPECT_FALSE(adapter.validPositionMeasurement(measurement));
    measurement.predicted_tile_distance_m = 5.0;
    measurement.fused_prediction_east_m =
        std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(adapter.validPositionMeasurement(measurement));
}

TEST(FusionMeasurementAdapterTest, AssociatesExactExposureWithoutInterpolation)
{
    FusionConfig config;
    FusionMeasurementAdapter adapter(config);
    std::deque<OdomSample> history;
    for (int index = 0; index < 3; ++index)
    {
        OdomSample sample;
        sample.stamp = fusionTimeFromSeconds(10.0 + 0.1 * index);
        sample.position_v = Eigen::Vector3d(2.0 * index, index, 0.0);
        sample.orientation_vb = Eigen::Quaterniond::Identity();
        history.push_back(sample);
    }

    OdometryAssociation association;
    std::string reason;
    ASSERT_TRUE(adapter.associateOdometry(
        history, fusionTimeFromSeconds(10.1), &association, &reason));
    EXPECT_EQ(OdometryAssociationMode::kExact, association.mode);
    EXPECT_EQ(fusionTimeFromSeconds(10.1), association.sample.stamp);
    EXPECT_FALSE(association.linear_velocity_valid);
}

TEST(FusionMeasurementAdapterTest, RejectsNonExactTimestamp)
{
    FusionConfig config;
    FusionMeasurementAdapter adapter(config);
    std::deque<OdomSample> history(2);
    history[0].stamp = fusionTimeFromSeconds(20.0);
    history[1].stamp = fusionTimeFromSeconds(20.1);

    OdometryAssociation association;
    std::string reason;
    EXPECT_FALSE(adapter.associateOdometry(
        history, fusionTimeFromSeconds(20.05), &association, &reason));
    EXPECT_EQ("no exact optimized VIO pose at the camera timestamp", reason);
}

TEST(FusionMeasurementAdapterTest, SeparatesMatcherAndFusionCovariance)
{
    FusionConfig config;
    config.measurement.minimum_sigma_m = 2.0;
    FusionGeodesy geodesy;
    geodesy.initialize(&config.geodesy, "world");
    FusionMeasurementAdapter adapter(config);

    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    measurement.header.stamp = fusionTimeFromSeconds(10.0);
    measurement.longitude_deg = config.geodesy.origin_longitude_deg;
    measurement.latitude_deg = config.geodesy.origin_latitude_deg;
    measurement.horizontal_covariance_enu[0] = 4.0;
    measurement.horizontal_covariance_enu[1] = 1.0;
    measurement.horizontal_covariance_enu[2] = 1.0;
    measurement.horizontal_covariance_enu[3] = 9.0;
    measurement.body_to_camera.rotation.w = 1.0;

    OdomSample odometry;
    odometry.stamp = measurement.header.stamp;
    odometry.orientation_vb = Eigen::Quaterniond::Identity();
    const Observation observation =
        adapter.makeObservation(measurement, odometry, geodesy);

    EXPECT_NEAR(observation.matcher_covariance_en(0, 0), 4.0, 1e-9);
    EXPECT_NEAR(observation.matcher_covariance_en(0, 1), 1.0, 1e-9);
    EXPECT_NEAR(observation.matcher_covariance_en(1, 1), 9.0, 1e-9);
    EXPECT_NEAR(observation.covariance_en(0, 0), 8.0, 1e-9);
    EXPECT_NEAR(observation.covariance_en(0, 1), 1.0, 1e-9);
    EXPECT_NEAR(observation.covariance_en(1, 1), 13.0, 1e-9);

    Eigen::Matrix2d matcher_covariance;
    ASSERT_TRUE(adapter.matcherCovarianceEn(
        measurement, geodesy, &matcher_covariance));
    EXPECT_TRUE(matcher_covariance.isApprox(
        observation.matcher_covariance_en, 1e-12));
}

TEST(FusionMeasurementAdapterTest, WeakPrincipalSupportOnlyReducesGraphInformation)
{
    FusionConfig config;
    config.measurement.minimum_sigma_m = 5.0;
    FusionGeodesy geodesy;
    geodesy.initialize(&config.geodesy, "world");
    FusionMeasurementAdapter adapter(config);
    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    measurement.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID;
    measurement.principal_support_evaluated = true;
    measurement.header.stamp = fusionTimeFromSeconds(10.0);
    measurement.longitude_deg = config.geodesy.origin_longitude_deg;
    measurement.latitude_deg = config.geodesy.origin_latitude_deg;
    measurement.horizontal_covariance_enu = {{4.0, 1.0, 1.0, 9.0}};
    measurement.body_to_camera.rotation.w = 1.0;
    OdomSample odometry;
    odometry.stamp = measurement.header.stamp;
    odometry.orientation_vb = Eigen::Quaterniond::Identity();
    const Observation before = adapter.makeObservation(measurement, odometry, geodesy);
    Eigen::Matrix2d factor = 4.0 * before.covariance_en;
    const Eigen::Matrix2d original_factor = factor;
    EXPECT_DOUBLE_EQ(applyPrincipalSupportFactorInflation(measurement, 4.0, &factor), 4.0);
    EXPECT_TRUE(factor.isApprox(4.0 * original_factor));
    const Eigen::Vector2d residual(10.0, -3.0);
    EXPECT_NEAR(residual.dot(factor.inverse() * residual),
                0.25 * residual.dot(original_factor.inverse() * residual), 1e-10);
    const Observation after = adapter.makeObservation(measurement, odometry, geodesy);
    EXPECT_TRUE(after.covariance_en.isApprox(before.covariance_en));
    EXPECT_TRUE(after.matcher_covariance_en.isApprox(before.matcher_covariance_en));
}

TEST(FusionQualityEvidenceTest, PrincipalSupportUnknownStrongAndDisabledAreNeutral)
{
    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    measurement.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID;
    Eigen::Matrix2d covariance;
    covariance << 30.0, 2.0, 2.0, 40.0;
    const Eigen::Matrix2d original = covariance;
    EXPECT_DOUBLE_EQ(applyPrincipalSupportFactorInflation(measurement, 4.0, &covariance), 1.0);
    measurement.principal_support_evaluated = true;
    measurement.principal_support_strong = true;
    EXPECT_DOUBLE_EQ(applyPrincipalSupportFactorInflation(measurement, 4.0, &covariance), 1.0);
    measurement.principal_support_strong = false;
    EXPECT_DOUBLE_EQ(applyPrincipalSupportFactorInflation(measurement, 1.0, &covariance), 1.0);
    measurement.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_LOW_GEOMETRIC_QUALITY;
    EXPECT_DOUBLE_EQ(applyPrincipalSupportFactorInflation(measurement, 4.0, &covariance), 1.0);
    EXPECT_TRUE(covariance.isApprox(original));
}

TEST(FusionMeasurementAdapterTest, ComputesDiagnosticTemporalConsistency)
{
    FusionConfig config;
    FusionMeasurementAdapter adapter(config);

    TemporalConsistencyReference reference;
    reference.valid = true;
    reference.observation = makeObservation(
        0.0, 0.0, 10.0, 20.0, "tile_a", 1.0);
    reference.effective_covariance_en = Eigen::Matrix2d::Identity();
    reference.vio_translation_scale = 1.0;

    Observation current = makeObservation(
        3.0, 4.0, 13.0, 24.0, "tile_b", 2.0);
    const TemporalConsistencyDiagnostic consistent =
        adapter.evaluateTemporalConsistency(
            reference, current, Eigen::Matrix2d::Identity(), 0.0, 1.0);
    EXPECT_TRUE(consistent.evaluated);
    EXPECT_TRUE(consistent.reference_valid);
    EXPECT_NEAR(consistent.baseline_m, 5.0, 1e-9);
    EXPECT_TRUE(consistent.baseline_sufficient);
    EXPECT_NEAR(consistent.residual_m, 0.0, 1e-9);
    EXPECT_TRUE(consistent.consistent);

    current.camera_position_v = Eigen::Vector2d(1.0, 0.0);
    current.map_position_en = Eigen::Vector2d(11.0, 20.0);
    const TemporalConsistencyDiagnostic short_baseline =
        adapter.evaluateTemporalConsistency(
            reference, current, Eigen::Matrix2d::Identity(), 0.0, 1.0);
    EXPECT_FALSE(short_baseline.baseline_sufficient);
    EXPECT_FALSE(short_baseline.consistent);

    current.camera_position_v = Eigen::Vector2d(3.0, 4.0);
    current.map_position_en = Eigen::Vector2d(23.0, 24.0);
    const TemporalConsistencyDiagnostic inconsistent =
        adapter.evaluateTemporalConsistency(
            reference, current, Eigen::Matrix2d::Identity(), 0.0, 1.0);
    EXPECT_GT(inconsistent.residual_m, config.bootstrap.ransac_threshold_m);
    EXPECT_FALSE(inconsistent.consistent);
}

TEST(FusionTrajectoryTest, TransformsOdometryAndDeduplicatesPathStamp)
{
    FusionConfig config;
    config.frames.map_frame = "world";
    config.output.path_max_poses = 10;
    FusionTrajectory trajectory(config);

    Alignment alignment;
    alignment.state << 10.0, 20.0, loose_vpr_common::kPi / 2.0;
    nav_msgs::msg::Odometry input;
    input.header.stamp = fusionTimeFromSeconds(3.0);
    input.pose.pose.position.x = 2.0;
    input.pose.pose.position.y = 3.0;
    input.pose.pose.orientation.w = 1.0;
    input.twist.twist.linear.x = 2.0;
    const nav_msgs::msg::Odometry output =
        trajectory.transformedOdometry(input, alignment, 1.5);
    EXPECT_EQ(output.header.frame_id, "world");
    EXPECT_EQ(output.child_frame_id, "loose_vpr_body");
    EXPECT_NEAR(output.pose.pose.position.x, 7.0, 1e-9);
    EXPECT_NEAR(output.pose.pose.position.y, 22.0, 1e-9);
    EXPECT_NEAR(output.twist.twist.linear.x, 0.0, 1e-9);
    EXPECT_NEAR(output.twist.twist.linear.y, 3.0, 1e-9);

    nav_msgs::msg::Path path;
    trajectory.appendPathPose(&path, output);
    nav_msgs::msg::Odometry revised = output;
    revised.pose.pose.position.x = 8.0;
    trajectory.appendPathPose(&path, revised);
    ASSERT_EQ(path.poses.size(), 1u);
    EXPECT_DOUBLE_EQ(path.poses.front().pose.position.x, 8.0);
}

TEST(FusionTrajectoryTest, AcceleratedRecoveryOutputRemainsContinuous)
{
    FusionConfig config;
    config.output.smoothing_time_constant_sec = 3.0;
    FusionTrajectory trajectory(config);

    OdomSample first;
    first.stamp = fusionTimeFromSeconds(1.0);
    first.orientation_vb = Eigen::Quaterniond::Identity();
    GraphNode initial_target;
    initial_target.global_pose = {{0.0, 0.0, 0.0, 0.0}};
    Alignment fallback;
    SmoothedOutputState normal_state;
    SmoothedOutputState accelerated_state;
    trajectory.updateSmoothedOutput(
        first, initial_target, 1.0, Alignment(), false, fallback,
        1.0, &normal_state);
    trajectory.updateSmoothedOutput(
        first, initial_target, 1.0, Alignment(), false, fallback,
        1.0, &accelerated_state);

    OdomSample second = first;
    second.stamp = fusionTimeFromSeconds(2.0);
    GraphNode recovered_target = initial_target;
    recovered_target.global_pose[0] = 9.0;
    trajectory.updateSmoothedOutput(
        second, recovered_target, 1.0, Alignment(), false, fallback,
        1.0, &normal_state);
    trajectory.updateSmoothedOutput(
        second, recovered_target, 1.0, Alignment(), false, fallback,
        1.0 / 3.0, &accelerated_state);

    EXPECT_GT(normal_state.position_en.x(), 0.0);
    EXPECT_GT(accelerated_state.position_en.x(),
              normal_state.position_en.x());
    EXPECT_LT(accelerated_state.position_en.x(), 9.0);
}

}  // namespace
}  // namespace loose_vpr_fusion

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
