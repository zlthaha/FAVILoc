#include "loose_vpr_matcher/query_image_rotation.h"

#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

namespace loose_vpr_matcher
{
namespace
{

TEST(QueryImageRotation, ExpandsCanvasAndPreservesAllPixelsAtRightAngle)
{
    cv::Mat input(3, 5, CV_8UC1);
    for (int row = 0; row < input.rows; ++row)
        for (int col = 0; col < input.cols; ++col)
            input.at<uint8_t>(row, col) = static_cast<uint8_t>(row * input.cols + col + 1);

    ExpandedRotationResult result;
    std::string error;
    const cv::Mat valid_mask(input.size(), CV_8UC1, cv::Scalar(255));
    ASSERT_TRUE(rotateImageExpanded(input, valid_mask, 90.0, 0, &result, &error)) << error;
    EXPECT_EQ(3, result.image.cols);
    EXPECT_EQ(5, result.image.rows);
    EXPECT_EQ(input.total(), static_cast<size_t>(cv::countNonZero(result.valid_mask)));
    EXPECT_EQ(input.total(), static_cast<size_t>(cv::countNonZero(result.image)));
}

TEST(QueryImageRotation, RotatesPrincipalPointWithTheSameAffine)
{
    const cv::Mat input(60, 100, CV_8UC1, cv::Scalar(127));
    ExpandedRotationResult rotation;
    std::string error;
    const cv::Mat valid_mask(input.size(), CV_8UC1, cv::Scalar(255));
    ASSERT_TRUE(rotateImageExpanded(input, valid_mask, 37.0, 3, &rotation, &error)) << error;
    EXPECT_GT(rotation.image.cols, input.cols);
    EXPECT_GT(rotation.image.rows, input.rows);
    EXPECT_GT(cv::countNonZero(rotation.valid_mask), 0);
    EXPECT_LT(cv::countNonZero(rotation.valid_mask), rotation.valid_mask.rows * rotation.valid_mask.cols);

    cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
        400.0, 0.0, 41.0,
        0.0, 405.0, 22.0,
        0.0, 0.0, 1.0);
    cv::Mat rotated_camera_matrix;
    ASSERT_TRUE(transformCameraPrincipalPoint(
        camera_matrix, rotation.affine, &rotated_camera_matrix, &error)) << error;

    const cv::Matx23d affine(rotation.affine);
    const double expected_x = affine(0, 0) * 41.0 + affine(0, 1) * 22.0 + affine(0, 2);
    const double expected_y = affine(1, 0) * 41.0 + affine(1, 1) * 22.0 + affine(1, 2);
    EXPECT_NEAR(expected_x, rotated_camera_matrix.at<double>(0, 2), 1e-9);
    EXPECT_NEAR(expected_y, rotated_camera_matrix.at<double>(1, 2), 1e-9);
    EXPECT_DOUBLE_EQ(400.0, rotated_camera_matrix.at<double>(0, 0));
    EXPECT_DOUBLE_EQ(405.0, rotated_camera_matrix.at<double>(1, 1));
}

TEST(QueryImageRotation, PreservesPreexistingInvalidPixels)
{
    const cv::Mat input(30, 40, CV_8UC1, cv::Scalar(127));
    cv::Mat valid_mask(input.size(), CV_8UC1, cv::Scalar(255));
    valid_mask(cv::Rect(0, 0, 10, input.rows)).setTo(0);
    ExpandedRotationResult rotation;
    std::string error;
    ASSERT_TRUE(rotateImageExpanded(input, valid_mask, 0.0, 0,
                                    &rotation, &error)) << error;
    EXPECT_EQ(cv::countNonZero(valid_mask), cv::countNonZero(rotation.valid_mask));
    EXPECT_EQ(0, cv::countNonZero(
        rotation.valid_mask(cv::Rect(0, 0, 10, input.rows))));
}

TEST(QueryImageRotation, SkipsDuplicateNorthRotationAndRetainsYawSweep)
{
    EXPECT_EQ(std::vector<double>({0.0}),
              matcherRotationCandidates(true, true, 42.0, true));
    EXPECT_EQ(std::vector<double>({42.0}),
              matcherRotationCandidates(true, false, 42.0, true));
    const std::vector<double> sweep =
        matcherRotationCandidates(false, false, 0.0, true);
    ASSERT_EQ(8U, sweep.size());
    EXPECT_DOUBLE_EQ(0.0, sweep.front());
    EXPECT_DOUBLE_EQ(180.0, sweep.back());
}

}  // namespace
}  // namespace loose_vpr_matcher
