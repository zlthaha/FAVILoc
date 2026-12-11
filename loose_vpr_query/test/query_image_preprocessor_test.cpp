#include "loose_vpr_query/query_image_preprocessor.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace loose_vpr_query
{
namespace
{

QueryImagePreprocessorConfig testConfig()
{
    QueryImagePreprocessorConfig config;
    config.input_size = cv::Size(80, 60);
    config.camera_matrix = (cv::Mat_<double>(3, 3) <<
        70.0, 0.0, 39.5,
        0.0, 70.0, 29.5,
        0.0, 0.0, 1.0);
    config.distortion = cv::Mat::zeros(1, 5, CV_64F);
    config.distortion_model = "plumb_bob";
    config.input_is_rectified = true;
    return config;
}

Eigen::Matrix3d downCamera(double heading_rad, double tilt_rad)
{
    const Eigen::Vector3d down(0.0, 0.0, -1.0);
    const Eigen::Vector3d x(std::cos(heading_rad), std::sin(heading_rad), 0.0);
    const Eigen::Vector3d y = down.cross(x);
    Eigen::Matrix3d nadir;
    nadir.col(0) = x;
    nadir.col(1) = y;
    nadir.col(2) = down;
    return nadir * Eigen::AngleAxisd(tilt_rad, Eigen::Vector3d::UnitX()).toRotationMatrix();
}

TEST(QueryImagePreprocessor, NadirInputKeepsGeometryAndReferencePoint)
{
    QueryImagePreprocessor preprocessor(testConfig());
    const cv::Mat image(60, 80, CV_8UC3, cv::Scalar(20, 80, 160));
    ProcessedQueryImage output;
    std::string error;
    const Eigen::Quaterniond orientation(downCamera(0.7, 0.0));
    ASSERT_TRUE(preprocessor.process(
        image, orientation, false, 0.0, &output, &error)) << error;
    EXPECT_TRUE(output.virtual_nadir);
    EXPECT_FALSE(output.north_rotation_applied);
    EXPECT_EQ(image.size(), output.image.size());
    EXPECT_NEAR(39.5, output.camera_matrix.at<double>(0, 2), 1.0e-9);
    EXPECT_NEAR(29.5, output.camera_matrix.at<double>(1, 2), 1.0e-9);
    EXPECT_EQ(255, output.valid_mask.at<uint8_t>(30, 40));
    EXPECT_GE(output.composite_map_ms, 0.0);
    EXPECT_GE(output.composite_remap_ms, 0.0);
    EXPECT_GT(output.valid_mask_ratio, 0.0);
    EXPECT_LE(output.valid_mask_ratio, 1.0);
}

TEST(QueryImagePreprocessor, GsdResizePrecedesWarpAndScalesPixelCentres)
{
    auto config = testConfig();
    config.gsd_downsample_factor = 2;
    const cv::Mat original_k = config.camera_matrix.clone();
    QueryImagePreprocessor preprocessor(config);
    cv::Mat image(60, 80, CV_8UC3);
    cv::randu(image, 0, 255);
    ProcessedQueryImage output;
    std::string error;
    ASSERT_TRUE(preprocessor.process(image, Eigen::Quaterniond(downCamera(0.7, 0.0)),
                                    false, 0.0, &output, &error)) << error;
    EXPECT_EQ(cv::Size(40, 30), output.image.size());
    EXPECT_EQ(output.image.size(), output.valid_mask.size());
    EXPECT_NEAR(35., output.camera_matrix.at<double>(0, 0), 1e-12);
    EXPECT_NEAR(19.5, output.camera_matrix.at<double>(0, 2), 1e-12);
    EXPECT_NEAR(14.5, output.camera_matrix.at<double>(1, 2), 1e-12);
    cv::Mat resized;
    cv::resize(image, resized, output.image.size(), 0., 0., cv::INTER_AREA);
    EXPECT_EQ(0., cv::norm(resized, output.image, cv::NORM_INF));
    EXPECT_EQ(0., cv::norm(original_k, config.camera_matrix, cv::NORM_INF));
}

TEST(QueryImagePreprocessor, GsdResizeUsesRoundedAxisScalesAndKeepsTiltGeometry)
{
    auto config = testConfig();
    config.input_size = cv::Size(83, 61);
    config.gsd_downsample_factor = 3;
    QueryImagePreprocessor preprocessor(config);
    ProcessedQueryImage output;
    std::string error;
    const Eigen::Matrix3d rc = downCamera(0.3, 0.12);
    ASSERT_TRUE(preprocessor.process(cv::Mat(61, 83, CV_8UC3, cv::Scalar::all(100)),
                                    Eigen::Quaterniond(rc), true, 35., &output, &error)) << error;
    EXPECT_NEAR(70.*28./83., output.camera_matrix.at<double>(0, 0), 1e-12);
    EXPECT_NEAR(70.*20./61., output.camera_matrix.at<double>(1, 1), 1e-12);
    const int px = cvRound(output.camera_matrix.at<double>(0, 2));
    const int py = cvRound(output.camera_matrix.at<double>(1, 2));
    EXPECT_EQ(255, output.valid_mask.at<uint8_t>(py, px));
    EXPECT_TRUE(output.virtual_nadir);
    EXPECT_TRUE(output.north_rotation_applied);
}

TEST(QueryImagePreprocessor, InvalidGsdDivisorsCannotAlterGeometry)
{
    auto config = testConfig();
    config.gsd_downsample_factor = 0;
    EXPECT_THROW(QueryImagePreprocessor{config}, std::invalid_argument);
    config.gsd_downsample_factor = 10000;
    EXPECT_THROW(QueryImagePreprocessor{config}, std::invalid_argument);
}

TEST(QueryReferenceTilt, ReferenceWorldYawDoesNotChangeRectification)
{
    const Eigen::Quaterniond vio(downCamera(0.7, 0.08));
    const Eigen::Quaterniond reference(downCamera(-1.3, 0.18));
    const Eigen::Quaterniond yaw_changed =
        Eigen::Quaterniond(Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitZ()))*reference;
    Eigen::Quaterniond a, b;
    std::string error;
    ASSERT_TRUE(cameraOrientationWithReferenceTilt(vio, reference, &a, &error)) << error;
    ASSERT_TRUE(cameraOrientationWithReferenceTilt(vio, yaw_changed, &b, &error)) << error;
    EXPECT_LT(a.angularDistance(b), 1.0e-12);
    const Eigen::Vector3d x_vio = vio.toRotationMatrix().col(0);
    const Eigen::Vector3d x_out = a.toRotationMatrix().col(0);
    EXPECT_NEAR(std::atan2(x_vio.y(), x_vio.x()),
                std::atan2(x_out.y(), x_out.x()), 1.0e-12);
    EXPECT_LT((a.conjugate()*Eigen::Vector3d::UnitZ()-
               reference.conjugate()*Eigen::Vector3d::UnitZ()).norm(), 1.0e-12);
}

TEST(QueryReferenceTilt, IdenticalInclinationKeepsImageAndPrincipalGeometry)
{
    const Eigen::Quaterniond vio(downCamera(0.6, 0.12));
    const Eigen::Quaterniond reference =
        Eigen::Quaterniond(Eigen::AngleAxisd(-1.9, Eigen::Vector3d::UnitZ()))*vio;
    Eigen::Quaterniond selected;
    std::string error;
    ASSERT_TRUE(cameraOrientationWithReferenceTilt(vio, reference, &selected, &error)) << error;
    QueryImagePreprocessor preprocessor(testConfig());
    const cv::Mat image(60, 80, CV_8UC3, cv::Scalar(20, 80, 160));
    ProcessedQueryImage control, trial;
    ASSERT_TRUE(preprocessor.process(image, vio, true, 35., &control, &error)) << error;
    ASSERT_TRUE(preprocessor.process(image, selected, true, 35., &trial, &error)) << error;
    ASSERT_EQ(control.image.size(), trial.image.size());
    EXPECT_LT(cv::norm(control.camera_matrix, trial.camera_matrix), 1.0e-10);
    EXPECT_EQ(0., cv::norm(control.image, trial.image, cv::NORM_INF));
}

TEST(QueryReferenceTilt, InvalidReferenceCannotBecomeAnAvailableAttitude)
{
    const Eigen::Quaterniond vio(downCamera(0.6, 0.12));
    Eigen::Quaterniond output;
    std::string error;
    EXPECT_FALSE(cameraOrientationWithReferenceTilt(
        vio, Eigen::Quaterniond(0., 0., 0., 0.), &output, &error));
    EXPECT_FALSE(error.empty());
    EXPECT_FALSE(cameraOrientationWithReferenceTilt(vio, vio, nullptr, &error));
}

TEST(QueryImagePreprocessor, TiltedInputExpandsCanvasAndKeepsNadirReferenceValid)
{
    QueryImagePreprocessor preprocessor(testConfig());
    cv::Mat image(60, 80, CV_8UC3);
    for (int row = 0; row < image.rows; ++row)
        for (int column = 0; column < image.cols; ++column)
            image.at<cv::Vec3b>(row, column) = cv::Vec3b(column, row, 100);
    ProcessedQueryImage output;
    std::string error;
    const Eigen::Quaterniond orientation(downCamera(-0.4, 0.12));
    ASSERT_TRUE(preprocessor.process(
        image, orientation, false, 0.0, &output, &error)) << error;
    EXPECT_TRUE(output.virtual_nadir);
    EXPECT_FALSE(output.north_rotation_applied);
    EXPECT_GE(output.image.cols, image.cols);
    const int reference_x = cvRound(output.camera_matrix.at<double>(0, 2));
    const int reference_y = cvRound(output.camera_matrix.at<double>(1, 2));
    ASSERT_GE(reference_x, 0);
    ASSERT_GE(reference_y, 0);
    ASSERT_LT(reference_x, output.valid_mask.cols);
    ASSERT_LT(reference_y, output.valid_mask.rows);
    EXPECT_EQ(255, output.valid_mask.at<uint8_t>(reference_y, reference_x));
    EXPECT_GT(output.valid_mask_ratio, 0.0);
    EXPECT_LT(output.valid_mask_ratio, 1.0);
}

TEST(QueryImagePreprocessor, TiltBeyondLegacyMatcherGateRemainsObservable)
{
    QueryImagePreprocessor preprocessor(testConfig());
    const cv::Mat image(60, 80, CV_8UC3, cv::Scalar(20, 80, 160));
    ProcessedQueryImage output;
    std::string error;
    const Eigen::Quaterniond orientation(
        downCamera(0.4, 15.0 * M_PI / 180.0));
    ASSERT_TRUE(preprocessor.process(
        image, orientation, false, 0.0, &output, &error)) << error;
    EXPECT_TRUE(output.virtual_nadir);
    const int reference_x = cvRound(output.camera_matrix.at<double>(0, 2));
    const int reference_y = cvRound(output.camera_matrix.at<double>(1, 2));
    ASSERT_GE(reference_x, 0);
    ASSERT_GE(reference_y, 0);
    ASSERT_LT(reference_x, output.valid_mask.cols);
    ASSERT_LT(reference_y, output.valid_mask.rows);
    EXPECT_EQ(255, output.valid_mask.at<uint8_t>(reference_y, reference_x));
}

TEST(QueryImagePreprocessor, KnownNorthRotationMatchesExpandedImageRotation)
{
    QueryImagePreprocessor preprocessor(testConfig());
    cv::Mat image(60, 80, CV_8UC3, cv::Scalar::all(0));
    cv::circle(image, cv::Point(64, 18), 4, cv::Scalar(20, 180, 250), -1);
    cv::rectangle(image, cv::Rect(9, 39, 12, 8), cv::Scalar(210, 40, 30), -1);
    const Eigen::Quaterniond orientation(downCamera(0.35, 0.0));
    ProcessedQueryImage unrotated;
    ProcessedQueryImage north_up;
    std::string error;
    ASSERT_TRUE(preprocessor.process(
        image, orientation, false, 0.0, &unrotated, &error)) << error;
    ASSERT_TRUE(preprocessor.process(
        image, orientation, true, 90.0, &north_up, &error)) << error;
    ASSERT_TRUE(north_up.north_rotation_applied);

    const cv::Point2f centre((unrotated.image.cols - 1) / 2.0F,
                             (unrotated.image.rows - 1) / 2.0F);
    cv::Mat affine = cv::getRotationMatrix2D(centre, 90.0, 1.0);
    const std::vector<cv::Point2f> corners{
        {0.0F, 0.0F},
        {static_cast<float>(unrotated.image.cols - 1), 0.0F},
        {static_cast<float>(unrotated.image.cols - 1),
         static_cast<float>(unrotated.image.rows - 1)},
        {0.0F, static_cast<float>(unrotated.image.rows - 1)}};
    std::vector<cv::Point2f> transformed;
    cv::transform(corners, transformed, affine);
    double min_x = transformed.front().x;
    double min_y = transformed.front().y;
    double max_x = transformed.front().x;
    double max_y = transformed.front().y;
    for (const cv::Point2f& point : transformed)
    {
        min_x = std::min(min_x, static_cast<double>(point.x));
        min_y = std::min(min_y, static_cast<double>(point.y));
        max_x = std::max(max_x, static_cast<double>(point.x));
        max_y = std::max(max_y, static_cast<double>(point.y));
    }
    affine.at<double>(0, 2) -= min_x;
    affine.at<double>(1, 2) -= min_y;
    const cv::Size reference_size(
        static_cast<int>(std::ceil(max_x - min_x - 1.0e-9)) + 1,
        static_cast<int>(std::ceil(max_y - min_y - 1.0e-9)) + 1);
    cv::Mat reference;
    cv::warpAffine(unrotated.image, reference, affine, reference_size,
                   cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    ASSERT_EQ(reference.size(), north_up.image.size());
    EXPECT_LT(cv::norm(reference, north_up.image, cv::NORM_L1) /
                  static_cast<double>(reference.total() * reference.channels()),
              1.0);
}

TEST(QueryImagePreprocessor, PlumbBobInputIsRectifiedInCompositeRemap)
{
    QueryImagePreprocessorConfig config = testConfig();
    config.input_is_rectified = false;
    config.distortion = (cv::Mat_<double>(1, 5) << -0.12, 0.03, 0.001, -0.001, 0.0);
    QueryImagePreprocessor preprocessor(config);
    cv::Mat image(60, 80, CV_8UC3);
    for (int row = 0; row < image.rows; ++row)
        for (int column = 0; column < image.cols; ++column)
            image.at<cv::Vec3b>(row, column) = cv::Vec3b(column, row, 100);
    ProcessedQueryImage output;
    std::string error;
    ASSERT_TRUE(preprocessor.process(
        image, Eigen::Quaterniond(downCamera(0.0, 0.0)),
        true, -25.0, &output, &error)) << error;
    EXPECT_TRUE(output.virtual_nadir);
    EXPECT_TRUE(output.north_rotation_applied);
    EXPECT_FALSE(output.image.empty());
    EXPECT_EQ(output.image.size(), output.valid_mask.size());
    EXPECT_GT(output.valid_mask_ratio, 0.4);
    EXPECT_LT(output.valid_mask_ratio, 1.0);
}

TEST(QueryImagePreprocessor, EquidistantInputUsesTheSameCompositeContract)
{
    QueryImagePreprocessorConfig config = testConfig();
    config.input_is_rectified = false;
    config.distortion_model = "equidistant";
    config.distortion = (cv::Mat_<double>(1, 4) << -0.03, 0.005, 0.0, 0.0);
    QueryImagePreprocessor preprocessor(config);
    const cv::Mat image(60, 80, CV_8UC3, cv::Scalar(10, 80, 150));
    ProcessedQueryImage output;
    std::string error;
    ASSERT_TRUE(preprocessor.process(
        image, Eigen::Quaterniond(downCamera(0.2, 0.05)),
        true, 35.0, &output, &error)) << error;
    EXPECT_TRUE(output.virtual_nadir);
    EXPECT_TRUE(output.north_rotation_applied);
    EXPECT_GT(output.valid_mask_ratio, 0.3);
    const int reference_x = cvRound(output.camera_matrix.at<double>(0, 2));
    const int reference_y = cvRound(output.camera_matrix.at<double>(1, 2));
    EXPECT_EQ(255, output.valid_mask.at<uint8_t>(reference_y, reference_x));
}

}  // namespace
}  // namespace loose_vpr_query
