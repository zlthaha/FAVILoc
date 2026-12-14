#include "loose_vpr_matcher/query_image_rotation.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace loose_vpr_matcher
{

bool rotateImageExpanded(const cv::Mat& input, const cv::Mat& input_valid_mask,
                         double rotation_deg, int mask_erosion_px,
                         ExpandedRotationResult* result, std::string* error)
{
    if (!result || input.empty() || input_valid_mask.type() != CV_8UC1 ||
        input_valid_mask.size() != input.size() ||
        !std::isfinite(rotation_deg) || mask_erosion_px < 0)
    {
        if (error) *error = "invalid expanded-rotation input";
        return false;
    }

    // OpenCV transforms pixel centres. Using (size-1)/2 and bounding the
    // corner pixel centres avoids losing a row/column at exact 90/180deg.
    const cv::Point2f centre((input.cols - 1) / 2.0F, (input.rows - 1) / 2.0F);
    cv::Mat affine = cv::getRotationMatrix2D(centre, rotation_deg, 1.0);
    const cv::Matx23d transform(affine);
    const std::array<cv::Point2d, 4> corners{{
        cv::Point2d(0.0, 0.0),
        cv::Point2d(static_cast<double>(input.cols - 1), 0.0),
        cv::Point2d(static_cast<double>(input.cols - 1), static_cast<double>(input.rows - 1)),
        cv::Point2d(0.0, static_cast<double>(input.rows - 1))}};

    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const cv::Point2d& corner : corners)
    {
        const double x = transform(0, 0) * corner.x + transform(0, 1) * corner.y + transform(0, 2);
        const double y = transform(1, 0) * corner.x + transform(1, 1) * corner.y + transform(1, 2);
        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x);
        max_y = std::max(max_y, y);
    }
    if (!std::isfinite(min_x) || !std::isfinite(min_y) || !std::isfinite(max_x) || !std::isfinite(max_y))
    {
        if (error) *error = "expanded rotation produced a non-finite image bound";
        return false;
    }

    affine.at<double>(0, 2) -= min_x;
    affine.at<double>(1, 2) -= min_y;
    const int output_width = std::max(1, static_cast<int>(std::ceil(max_x - min_x - 1e-9)) + 1);
    const int output_height = std::max(1, static_cast<int>(std::ceil(max_y - min_y - 1e-9)) + 1);
    const cv::Size output_size(output_width, output_height);

    cv::warpAffine(input, result->image, affine, output_size, cv::INTER_LINEAR,
                   cv::BORDER_CONSTANT, cv::Scalar::all(0));
    cv::warpAffine(input_valid_mask, result->valid_mask, affine, output_size, cv::INTER_NEAREST,
                   cv::BORDER_CONSTANT, cv::Scalar(0));
    if (mask_erosion_px > 0)
    {
        const int kernel_size = 2 * mask_erosion_px + 1;
        const cv::Mat kernel = cv::getStructuringElement(
            cv::MORPH_RECT, cv::Size(kernel_size, kernel_size));
        cv::erode(result->valid_mask, result->valid_mask, kernel, cv::Point(-1, -1), 1,
                  cv::BORDER_CONSTANT, cv::Scalar(0));
    }
    result->affine = affine;
    return true;
}

bool transformCameraPrincipalPoint(const cv::Mat& input_camera_matrix, const cv::Mat& affine,
                                   cv::Mat* output_camera_matrix, std::string* error)
{
    if (!output_camera_matrix || input_camera_matrix.rows != 3 || input_camera_matrix.cols != 3 ||
        affine.rows != 2 || affine.cols != 3)
    {
        if (error) *error = "invalid camera matrix or image affine transform";
        return false;
    }
    cv::Mat camera_matrix;
    input_camera_matrix.convertTo(camera_matrix, CV_64F);
    cv::Mat affine64;
    affine.convertTo(affine64, CV_64F);
    const double cx = camera_matrix.at<double>(0, 2);
    const double cy = camera_matrix.at<double>(1, 2);
    const double rotated_cx = affine64.at<double>(0, 0) * cx + affine64.at<double>(0, 1) * cy +
                              affine64.at<double>(0, 2);
    const double rotated_cy = affine64.at<double>(1, 0) * cx + affine64.at<double>(1, 1) * cy +
                              affine64.at<double>(1, 2);
    if (!std::isfinite(rotated_cx) || !std::isfinite(rotated_cy))
    {
        if (error) *error = "rotated camera principal point is non-finite";
        return false;
    }
    camera_matrix.at<double>(0, 2) = rotated_cx;
    camera_matrix.at<double>(1, 2) = rotated_cy;
    *output_camera_matrix = camera_matrix;
    return true;
}

std::vector<double> matcherRotationCandidates(bool north_rotation_valid,
                                              bool north_rotation_applied,
                                              double north_rotation_deg,
                                              bool yaw_init_sweep_enabled)
{
    if (north_rotation_applied) return {0.0};
    if (north_rotation_valid) return {north_rotation_deg};
    std::vector<double> rotations{0.0};
    if (yaw_init_sweep_enabled)
        rotations.insert(rotations.end(), {-135.0, -90.0, -45.0, 45.0, 90.0, 135.0, 180.0});
    return rotations;
}

}  // namespace loose_vpr_matcher
