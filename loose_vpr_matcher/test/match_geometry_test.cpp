#include "loose_vpr_matcher/match_geometry.h"

#include <gtest/gtest.h>

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.hpp>

#include <cstdio>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace loose_vpr_matcher
{
namespace
{

TEST(MatchGeometryInput, LoadsContractV8ImageMaskAndVirtualIntrinsics)
{
    vpr_loose_msgs::msg::LooseVprQuery query;
    query.image_is_rectified = true;
    query.image_is_virtual_nadir = true;
    const std_msgs::msg::Header header = []() {
        std_msgs::msg::Header value;
        value.stamp.sec = 10;
        value.stamp.nanosec = 20;
        value.frame_id = "camera_optical";
        return value;
    }();
    query.image = *cv_bridge::CvImage(
        header, sensor_msgs::image_encodings::BGR8,
        cv::Mat(40, 60, CV_8UC3, cv::Scalar(10, 20, 30))).toImageMsg();
    cv::Mat source_mask(40, 60, CV_8UC1, cv::Scalar(255));
    source_mask(cv::Rect(0, 0, 5, 40)).setTo(0);
    query.valid_mask = *cv_bridge::CvImage(
        header, sensor_msgs::image_encodings::MONO8, source_mask).toImageMsg();
    query.camera_info.width = 60;
    query.camera_info.height = 40;
    query.camera_info.k = {{100.0, 0.0, 31.5,
                            0.0, 101.0, 18.5,
                            0.0, 0.0, 1.0}};

    cv::Mat image, mask, camera_matrix;
    std::string error;
    ASSERT_TRUE(loadQueryGeometry(
        query, &image, &mask, &camera_matrix, &error)) << error;
    EXPECT_EQ(cv::Size(60, 40), image.size());
    EXPECT_EQ(cv::countNonZero(source_mask), cv::countNonZero(mask));
    EXPECT_NEAR(31.5, camera_matrix.at<double>(0, 2), 1.0e-12);
    EXPECT_NEAR(18.5, camera_matrix.at<double>(1, 2), 1.0e-12);
}

TEST(MatchGeometryInput, RejectsRectifiedButNonVirtualNadirInput)
{
    vpr_loose_msgs::msg::LooseVprQuery query;
    query.image_is_rectified = true;
    query.image_is_virtual_nadir = false;
    std_msgs::msg::Header header;
    header.stamp.sec = 10;
    header.stamp.nanosec = 20;
    header.frame_id = "camera_optical";
    query.image = *cv_bridge::CvImage(
        header, sensor_msgs::image_encodings::BGR8,
        cv::Mat(40, 60, CV_8UC3, cv::Scalar::all(0))).toImageMsg();
    query.valid_mask = *cv_bridge::CvImage(
        header, sensor_msgs::image_encodings::MONO8,
        cv::Mat(40, 60, CV_8UC1, cv::Scalar(255))).toImageMsg();
    query.camera_info.width = 60;
    query.camera_info.height = 40;
    query.camera_info.k = {{100.0, 0.0, 30.0,
                            0.0, 100.0, 20.0,
                            0.0, 0.0, 1.0}};

    cv::Mat image, mask, camera_matrix;
    std::string error;
    EXPECT_FALSE(loadQueryGeometry(
        query, &image, &mask, &camera_matrix, &error));
    EXPECT_NE(std::string::npos, error.find("virtual-nadir"));
    EXPECT_TRUE(loadQueryGeometry(
        query, &image, &mask, &camera_matrix, &error, true)) << error;
}

class MatchGeometryTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        metadata_path_ = "/tmp/loose_vpr_matcher_match_geometry_test.yaml";
        cv::FileStorage storage(metadata_path_, cv::FileStorage::WRITE);
        ASSERT_TRUE(storage.isOpened());
        storage << "crs" << "EPSG:4326";
        storage << "tiles" << "[";
        storage << "{";
        storage << "tile_id" << "synthetic_tile";
        storage << "width" << 200;
        storage << "height" << 200;
        storage << "top_left_x" << 108.0;
        storage << "top_left_y" << 34.0;
        storage << "resolution_x" << 1e-5;
        storage << "resolution_y" << -1e-5;
        storage << "rotation_x" << 0.0;
        storage << "rotation_y" << 0.0;
        storage << "}";
        storage << "]";
        storage.release();

        std::string error;
        ASSERT_TRUE(georeference_.load(metadata_path_, &error)) << error;

        const std::vector<cv::Point2f> points{
            {10.0F, 10.0F}, {50.0F, 10.0F}, {90.0F, 10.0F},
            {10.0F, 50.0F}, {50.0F, 50.0F}, {90.0F, 50.0F},
            {10.0F, 90.0F}, {50.0F, 90.0F}, {90.0F, 90.0F}};
        query_features_.resize(259, points.size());
        query_features_.setZero();
        tile_.features.resize(259, points.size());
        tile_.features.setZero();
        tile_.tile_id = "synthetic_tile";
        tile_.width = 200;
        tile_.height = 200;
        for (size_t index = 0; index < points.size(); ++index)
        {
            query_features_(1, index) = points[index].x;
            query_features_(2, index) = points[index].y;
            tile_.features(1, index) = points[index].x + 20.0F;
            tile_.features(2, index) = points[index].y + 30.0F;
            matches_.emplace_back(index, index);
        }

        camera_matrix_ = (cv::Mat_<double>(3, 3) <<
            400.0, 0.0, 50.0,
            0.0, 400.0, 40.0,
            0.0, 0.0, 1.0);
        image_ = cv::Mat(100, 100, CV_8UC1, cv::Scalar(127));
        config_.min_raw_matches = 4;
        config_.min_inliers = 4;
        config_.min_inlier_ratio = 0.8;
        config_.ransac_reprojection_px = 1.0;
        config_.max_reprojection_rmse_px = 1.0;
        config_.min_inlier_coverage = 0.1;
        config_.yaw_init_min_inliers = 4;
        config_.yaw_init_min_inlier_ratio = 0.8;
        config_.yaw_init_max_affine_rmse_px = 1.0;
        config_.map_registration_sigma_m = 2.0;
        config_.minimum_sigma_m = 2.0;
    }

    void TearDown() override
    {
        std::remove(metadata_path_.c_str());
    }

    std::string metadata_path_;
    SatelliteGeoreference georeference_;
    FeatureMatrix query_features_;
    SatelliteTile tile_;
    std::vector<std::pair<int, int>> matches_;
    cv::Mat camera_matrix_;
    cv::Mat image_;
    MatcherConfig config_;
    vpr_loose_msgs::msg::LooseVprQuery query_;
};

TEST_F(MatchGeometryTest, MapsTheCameraPrincipalPointThroughTheHomography)
{
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    EXPECT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID, result.status);
    EXPECT_EQ(9, result.raw_matches);
    EXPECT_EQ(9, result.inliers);
    EXPECT_NEAR(1.0, result.ratio, 1e-9);
    EXPECT_NEAR(0.0, result.reprojection_mean_px, 1e-9);
    EXPECT_NEAR(0.0, result.reprojection_median_px, 1e-9);
    EXPECT_NEAR(0.0, result.reprojection_p95_px, 1e-9);
    EXPECT_NEAR(0.0, result.reprojection_max_px, 1e-9);
    EXPECT_NEAR(1.0, result.homography_jacobian_px(0, 0), 1e-9);
    EXPECT_NEAR(0.0, result.homography_jacobian_px(0, 1), 1e-9);
    EXPECT_NEAR(0.0, result.homography_jacobian_px(1, 0), 1e-9);
    EXPECT_NEAR(1.0, result.homography_jacobian_px(1, 1), 1e-9);
    for (const double value : result.pixel_to_enu_jacobian_m_per_px.val)
        EXPECT_TRUE(std::isfinite(value));
    for (const double value : result.query_to_enu_jacobian_m_per_px.val)
        EXPECT_TRUE(std::isfinite(value));
    for (const double value : result.projection_covariance_px.val)
        EXPECT_TRUE(std::isfinite(value));
    const cv::Matx22d expected_query_to_enu =
        result.pixel_to_enu_jacobian_m_per_px * result.homography_jacobian_px;
    for (int row = 0; row < 2; ++row)
        for (int column = 0; column < 2; ++column)
            EXPECT_NEAR(expected_query_to_enu(row, column),
                        result.query_to_enu_jacobian_m_per_px(row, column),
                        1e-12);
    EXPECT_NEAR(108.0007, result.lon, 1e-8);
    EXPECT_NEAR(33.9993, result.lat, 1e-8);
    EXPECT_TRUE(result.projection_covariance_valid);
    EXPECT_FALSE(result.covariance_fallback_used);
    EXPECT_NEAR(2.0, result.covariance_sigma_minor_m, 1e-5);
    EXPECT_NEAR(2.0, result.covariance_sigma_major_m, 1e-5);
    EXPECT_NEAR(4.0, result.covariance_enu(0, 0), 1e-4);
    EXPECT_NEAR(0.0, result.covariance_enu(0, 1), 1e-4);
    EXPECT_NEAR(4.0, result.covariance_enu(1, 1), 1e-4);
    EXPECT_TRUE(result.yaw_estimate_valid);
    EXPECT_NEAR(0.0, result.yaw_correction_deg, 1e-6);
    EXPECT_EQ(1, result.principal_inside_inlier_hull);
    EXPECT_GT(result.principal_hull_signed_distance_px, 0.0);
    EXPECT_NEAR(10.0, result.principal_nearest_inlier_distance_px, 1e-6);
    EXPECT_EQ(1, result.principal_local_inlier_count);
    EXPECT_NEAR(std::sqrt(200.0), result.principal_local_radius_px, 1e-6);
    EXPECT_FALSE(result.principal_support_strong);
    EXPECT_GT(result.principal_support_sigma_m, 0.0);
    EXPECT_GT(result.legacy_covariance_sigma_m,
              result.covariance_sigma_major_m);
}

TEST_F(MatchGeometryTest, ResamplingPreservesAnExactSupportedPrincipalPosition)
{
    config_.principal_resampling_enabled = true;
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    ASSERT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID, result.status);
    ASSERT_TRUE(result.principal_resampling.valid);
    EXPECT_NEAR(108.0007, result.lon, 1e-8);
    EXPECT_NEAR(33.9993, result.lat, 1e-8);
    EXPECT_LT(result.principal_resampling.displacement_p95_px, 1e-4);
    EXPECT_NEAR(2.0, result.covariance_sigma_major_m, 1e-4);
}

TEST(PrincipalResampling, MeasuresExtrapolationAndIsDeterministic)
{
    std::vector<cv::Point2f> query, satellite;
    for (int i = 0; i < 20; ++i)
    {
        const float x = 20.0F * (i % 5), y = 20.0F * (i / 5);
        query.emplace_back(x, y);
        satellite.emplace_back(x + 10.0F + .4F * std::sin(i * 1.7),
                               y + 20.0F + .4F * std::cos(i * 2.1));
    }
    const PrincipalResampling central = estimatePrincipalResampling(
        query, satellite, cv::Point2d(40, 30), cv::Point2d(50, 50), 64);
    const PrincipalResampling outside = estimatePrincipalResampling(
        query, satellite, cv::Point2d(200, 200), cv::Point2d(210, 220), 64);
    const PrincipalResampling repeat = estimatePrincipalResampling(
        query, satellite, cv::Point2d(200, 200), cv::Point2d(210, 220), 64);
    ASSERT_TRUE(central.valid);
    ASSERT_TRUE(outside.valid);
    EXPECT_GT(outside.displacement_p95_px, 5 * central.displacement_p95_px);
    EXPECT_GT(cv::trace(outside.covariance_px), cv::trace(central.covariance_px));
    EXPECT_DOUBLE_EQ(outside.displacement_p95_px, repeat.displacement_p95_px);
    std::vector<cv::Point2f> collinear;
    for (int i = 0; i < 12; ++i) collinear.emplace_back(i, 0);
    EXPECT_FALSE(estimatePrincipalResampling(
        collinear, collinear, cv::Point2d(20, 20), cv::Point2d(20, 20), 64).valid);
}

TEST(PrincipalModelDisagreement, ExactAffineIsCertainButPerspectiveDisagrees)
{
    std::vector<cv::Point2f> query, affine, projective;
    for (int i = 0; i < 20; ++i)
    {
        const float x = 20.0F * (i % 5), y = 20.0F * (i / 5);
        query.emplace_back(x, y);
        affine.emplace_back(x + 10, y + 20);
        projective.emplace_back((x + 10) / (1 + .003F * x),
                                (y + 20) / (1 + .003F * x));
    }
    cv::Point2d difference;
    ASSERT_TRUE(estimatePrincipalAffineDisagreement(
        query, affine, cv::Point2d(200, 200), cv::Point2d(210, 220), &difference));
    EXPECT_LT(cv::norm(difference), 1e-8);
    ASSERT_TRUE(estimatePrincipalAffineDisagreement(
        query, projective, cv::Point2d(200, 200), cv::Point2d(210/1.6, 220/1.6), &difference));
    EXPECT_GT(cv::norm(difference), 10);
}

TEST_F(MatchGeometryTest, RecordsRawMatchGeometryWithoutChangingEvaluation)
{
    std::vector<float> scores(matches_.size());
    for (size_t index = 0; index < scores.size(); ++index)
        scores[index] = 0.5F + 0.01F * static_cast<float>(index);
    CandidatePointDiagnostics diagnostics;
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_,
        georeference_, config_, &scores, &diagnostics);

    ASSERT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID, result.status);
    ASSERT_EQ(matches_.size(), diagnostics.matches.size());
    EXPECT_TRUE(diagnostics.homography_valid);
    EXPECT_EQ(tile_.width, diagnostics.satellite_width);
    EXPECT_EQ(tile_.height, diagnostics.satellite_height);
    EXPECT_NEAR(50.0, diagnostics.query_principal_point_px.x, 1e-12);
    EXPECT_NEAR(40.0, diagnostics.query_principal_point_px.y, 1e-12);
    EXPECT_NEAR(70.0, diagnostics.mapped_principal_point_px.x, 1e-6);
    EXPECT_NEAR(70.0, diagnostics.mapped_principal_point_px.y, 1e-6);
    for (size_t index = 0; index < diagnostics.matches.size(); ++index)
    {
        const MatchPointDiagnostic& point = diagnostics.matches[index];
        EXPECT_EQ(static_cast<int>(index), point.match_index);
        EXPECT_EQ(matches_[index].first, point.query_feature_index);
        EXPECT_EQ(matches_[index].second, point.satellite_feature_index);
        EXPECT_NEAR(scores[index], point.lightglue_score, 1e-7);
        EXPECT_TRUE(point.ransac_inlier);
        EXPECT_NEAR(0.0, point.residual_px.x, 1e-6);
        EXPECT_NEAR(0.0, point.residual_px.y, 1e-6);
        EXPECT_NEAR(0.0, point.residual_norm_px, 1e-6);
    }

    const CandidateEvaluation without_diagnostics = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_,
        georeference_, config_);
    EXPECT_EQ(result.status, without_diagnostics.status);
    EXPECT_EQ(result.inliers, without_diagnostics.inliers);
    EXPECT_NEAR(result.lon, without_diagnostics.lon, 1e-12);
    EXPECT_NEAR(result.lat, without_diagnostics.lat, 1e-12);
}

TEST_F(MatchGeometryTest, ReportsPrincipalPointExtrapolationOutsideInlierHull)
{
    camera_matrix_.at<double>(0, 2) = 95.0;
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    EXPECT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID, result.status);
    EXPECT_EQ(0, result.principal_inside_inlier_hull);
    EXPECT_LT(result.principal_hull_signed_distance_px, 0.0);
    EXPECT_GT(result.principal_nearest_inlier_distance_px, 0.0);
    EXPECT_FALSE(result.principal_support_strong);
    EXPECT_TRUE(result.projection_covariance_valid);
    EXPECT_FALSE(result.covariance_fallback_used);
    EXPECT_GE(result.covariance_sigma_minor_m, config_.minimum_sigma_m);
    EXPECT_GE(result.covariance_sigma_major_m,
              result.covariance_sigma_minor_m);
}

TEST_F(MatchGeometryTest, JointGatePreservesConsistentWeakExtrapolation)
{
    camera_matrix_.at<double>(0, 2) = 100.0;
    camera_matrix_.at<double>(1, 2) = 50.0;
    config_.principal_extrapolation_gate_enabled = true;
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    ASSERT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID, result.status);
    EXPECT_EQ(0, result.principal_inside_inlier_hull);
    EXPECT_EQ(1, result.principal_local_inlier_count);
    EXPECT_FALSE(result.principal_support_strong);
    EXPECT_GT(-result.principal_hull_signed_distance_px,
              .25 * result.principal_local_radius_px);
    EXPECT_LT(result.principal_model_disagreement_m, 1e-4);
    EXPECT_FALSE(result.principal_extrapolation_gate_rejected);
    EXPECT_NEAR(108.0012, result.lon, 1e-8);
    EXPECT_NEAR(33.9992, result.lat, 1e-8);
}

TEST_F(MatchGeometryTest, JointGateRejectsModelDependentWeakExtrapolation)
{
    camera_matrix_.at<double>(0, 2) = 100.0;
    camera_matrix_.at<double>(1, 2) = 50.0;
    for (int index = 0; index < query_features_.cols(); ++index)
    {
        const float x = query_features_(1, index), y = query_features_(2, index);
        tile_.features(1, index) = (x + 20.0F) / (1.0F + .02F * x);
        tile_.features(2, index) = (y + 30.0F) / (1.0F + .02F * x);
    }
    config_.principal_model_disagreement_enabled = true;
    const CandidateEvaluation control = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    ASSERT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID, control.status);
    EXPECT_GT(control.principal_model_disagreement_m, 4.0);
    EXPECT_EQ(1, control.principal_local_inlier_count);
    config_.principal_extrapolation_gate_enabled = true;
    const CandidateEvaluation rejected = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    EXPECT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_LOW_GEOMETRIC_QUALITY, rejected.status);
    EXPECT_TRUE(rejected.principal_extrapolation_gate_rejected);
    EXPECT_EQ(control.inliers, rejected.inliers);
    EXPECT_DOUBLE_EQ(control.lon, rejected.lon);
    EXPECT_DOUBLE_EQ(control.lat, rejected.lat);
    EXPECT_DOUBLE_EQ(control.covariance_sigma_major_m, rejected.covariance_sigma_major_m);
    // The independent validity switch must also work without opting in to
    // the model-disagreement covariance contribution.
    config_.principal_model_disagreement_enabled = false;
    const CandidateEvaluation gate_only = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    EXPECT_TRUE(gate_only.principal_extrapolation_gate_rejected);
}

TEST_F(MatchGeometryTest, DoesNotTreatSparseSupportDistanceAsPositionSigma)
{
    camera_matrix_.at<double>(0, 2) = 50.0;
    camera_matrix_.at<double>(1, 2) = 50.0;
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    EXPECT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID, result.status);
    EXPECT_EQ(1, result.principal_inside_inlier_hull);
    EXPECT_NEAR(0.0, result.principal_nearest_inlier_distance_px, 1e-6);
    EXPECT_EQ(1, result.principal_local_inlier_count);
    EXPECT_FALSE(result.principal_support_strong);
    EXPECT_GT(result.principal_support_sigma_m, 0.0);
    EXPECT_TRUE(result.projection_covariance_valid);
    EXPECT_FALSE(result.covariance_fallback_used);
    EXPECT_NEAR(2.0, result.covariance_sigma_major_m, 1e-5);
    EXPECT_GT(result.legacy_covariance_sigma_m,
              result.covariance_sigma_major_m);
}

TEST_F(MatchGeometryTest, ReportsPixelToLocalEnuJacobian)
{
    cv::Matx22d jacobian;
    ASSERT_TRUE(georeference_.pixelToLocalEnuJacobian(
        tile_.tile_id, 100.0, 100.0, &jacobian));
    EXPECT_GT(jacobian(0, 0), 0.0);
    EXPECT_NEAR(0.0, jacobian(1, 0), 1e-6);
    EXPECT_NEAR(0.0, jacobian(0, 1), 1e-6);
    EXPECT_LT(jacobian(1, 1), 0.0);
    EXPECT_GT(std::abs(jacobian(1, 1)), std::abs(jacobian(0, 0)));
}

TEST_F(MatchGeometryTest, PropagatesNoisyHomographyToPositiveEnuCovariance)
{
    const std::vector<cv::Point2f> perturbations{
        {0.20F, -0.10F}, {-0.15F, 0.25F}, {0.30F, 0.10F},
        {-0.25F, -0.20F}, {0.10F, 0.30F}, {-0.30F, 0.15F},
        {0.25F, -0.30F}, {-0.10F, -0.25F}, {0.15F, 0.20F}};
    for (size_t index = 0; index < perturbations.size(); ++index)
    {
        tile_.features(1, index) += perturbations[index].x;
        tile_.features(2, index) += perturbations[index].y;
    }
    config_.ransac_reprojection_px = 2.0;
    config_.max_reprojection_rmse_px = 2.0;

    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_,
        georeference_, config_);
    ASSERT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID,
              result.status);
    EXPECT_TRUE(result.projection_covariance_valid);
    EXPECT_FALSE(result.covariance_fallback_used);
    EXPECT_GT(result.covariance_sigma_minor_m, config_.minimum_sigma_m);
    EXPECT_GE(result.covariance_sigma_major_m,
              result.covariance_sigma_minor_m);
    EXPECT_NEAR(result.covariance_enu(0, 1),
                result.covariance_enu(1, 0), 1e-12);
    EXPECT_GT(cv::determinant(result.covariance_enu), 0.0);
}

TEST_F(MatchGeometryTest, ReportsPerspectiveHomographyJacobian)
{
    // Use a mild projective warp so the expected derivative is not confused
    // with the affine special case. The finite-difference check validates the
    // analytic derivative at the camera principal point.
    const cv::Matx33d expected_homography(
        1.02, 0.03, 20.0,
        -0.02, 0.98, 30.0,
        4.0e-4, -2.0e-4, 1.0);
    const std::vector<cv::Point2f> points{
        {10.0F, 10.0F}, {50.0F, 10.0F}, {90.0F, 10.0F},
        {10.0F, 50.0F}, {50.0F, 50.0F}, {90.0F, 50.0F},
        {10.0F, 90.0F}, {50.0F, 90.0F}, {90.0F, 90.0F},
        {30.0F, 30.0F}, {70.0F, 30.0F}, {30.0F, 70.0F}};
    auto map_point = [&expected_homography](const cv::Point2f& point) {
        const double denominator = expected_homography(2, 0) * point.x +
            expected_homography(2, 1) * point.y + expected_homography(2, 2);
        return cv::Point2f(
            static_cast<float>((expected_homography(0, 0) * point.x +
                                expected_homography(0, 1) * point.y +
                                expected_homography(0, 2)) / denominator),
            static_cast<float>((expected_homography(1, 0) * point.x +
                                expected_homography(1, 1) * point.y +
                                expected_homography(1, 2)) / denominator));
    };

    FeatureMatrix query_features(259, points.size());
    FeatureMatrix satellite_features(259, points.size());
    query_features.setZero();
    satellite_features.setZero();
    std::vector<std::pair<int, int>> matches;
    matches.reserve(points.size());
    for (size_t index = 0; index < points.size(); ++index)
    {
        query_features(1, index) = points[index].x;
        query_features(2, index) = points[index].y;
        const cv::Point2f mapped = map_point(points[index]);
        satellite_features(1, index) = mapped.x;
        satellite_features(2, index) = mapped.y;
        matches.emplace_back(index, index);
    }
    SatelliteTile tile = tile_;
    tile.features = satellite_features;
    tile.width = 200;
    tile.height = 200;
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features, tile, matches,
        georeference_, config_);
    ASSERT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID, result.status);

    auto map_with_estimate = [](const cv::Matx33d& homography,
                                const cv::Point2d& point) {
        const double denominator = homography(2, 0) * point.x +
            homography(2, 1) * point.y + homography(2, 2);
        return cv::Point2d(
            (homography(0, 0) * point.x + homography(0, 1) * point.y +
             homography(0, 2)) / denominator,
            (homography(1, 0) * point.x + homography(1, 1) * point.y +
             homography(1, 2)) / denominator);
    };
    // Re-estimation is numerically very close to expected_homography; use the
    // returned Jacobian itself for the finite-difference reference so this
    // test isolates the derivative implementation from RANSAC normalization.
    const cv::Point2d principal(camera_matrix_.at<double>(0, 2),
                                camera_matrix_.at<double>(1, 2));
    const cv::Matx33d estimated_homography = [&]() {
        std::vector<cv::Point2f> query_points(points);
        std::vector<cv::Point2f> satellite_points;
        satellite_points.reserve(points.size());
        for (const cv::Point2f& point : points) satellite_points.push_back(map_point(point));
        return cv::Matx33d(cv::findHomography(query_points, satellite_points,
                                              0));
    }();
    const double epsilon = 1.0e-3;
    const cv::Point2d base = map_with_estimate(estimated_homography, principal);
    const cv::Point2d dx = map_with_estimate(
        estimated_homography, cv::Point2d(principal.x + epsilon, principal.y));
    const cv::Point2d dy = map_with_estimate(
        estimated_homography, cv::Point2d(principal.x, principal.y + epsilon));
    EXPECT_NEAR(result.homography_jacobian_px(0, 0),
                (dx.x - base.x) / epsilon, 1e-3);
    EXPECT_NEAR(result.homography_jacobian_px(1, 0),
                (dx.y - base.y) / epsilon, 1e-3);
    EXPECT_NEAR(result.homography_jacobian_px(0, 1),
                (dy.x - base.x) / epsilon, 1e-3);
    EXPECT_NEAR(result.homography_jacobian_px(1, 1),
                (dy.y - base.y) / epsilon, 1e-3);
}

TEST_F(MatchGeometryTest, RejectsUnsupportedPrincipalPointExtrapolation)
{
    camera_matrix_.at<double>(0, 2) = 150.0;
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    EXPECT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_LOW_GEOMETRIC_QUALITY,
              result.status);
    EXPECT_EQ(0, result.principal_inside_inlier_hull);
    EXPECT_EQ(0, result.principal_local_inlier_count);
    EXPECT_FALSE(result.principal_support_strong);
}

TEST_F(MatchGeometryTest, RejectsAnOtherwiseValidMatchWithInsufficientCoverage)
{
    config_.min_inlier_coverage = 0.9;
    const CandidateEvaluation result = evaluateCandidate(
        query_, image_, camera_matrix_, query_features_, tile_, matches_, georeference_, config_);
    EXPECT_EQ(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_LOW_GEOMETRIC_QUALITY,
              result.status);
    EXPECT_EQ(9, result.inliers);
    EXPECT_LT(result.coverage, config_.min_inlier_coverage);
}

}  // namespace
}  // namespace loose_vpr_matcher
