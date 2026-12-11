#include "loose_vpr_query/query_image_preprocessor.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace loose_vpr_query
{
namespace
{

constexpr double kMinimumProjectiveDepth = 1.0e-8;
constexpr int kMaximumExpansionFactor = 4;

double elapsedMilliseconds(const std::chrono::steady_clock::time_point& started)
{
    return std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
}

bool finiteMatrix(const cv::Mat& matrix)
{
    return !matrix.empty() && cv::checkRange(matrix, true, nullptr);
}

cv::Mat eigenToCv(const Eigen::Matrix3d& matrix)
{
    cv::Mat result(3, 3, CV_64F);
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            result.at<double>(row, column) = matrix(row, column);
    return result;
}

double snapNearInteger(double value)
{
    const double rounded = std::round(value);
    return std::abs(value - rounded) < 1.0e-6 ? rounded : value;
}

}  // namespace

QueryImagePreprocessor::QueryImagePreprocessor(
    const QueryImagePreprocessorConfig& config)
    : config_(config), original_input_size_(config.input_size)
{
    config_.camera_matrix.convertTo(config_.camera_matrix, CV_64F);
    config_.distortion.convertTo(config_.distortion, CV_64F);
    if (config_.input_size.width <= 0 || config_.input_size.height <= 0 ||
        config_.camera_matrix.rows != 3 || config_.camera_matrix.cols != 3 ||
        !finiteMatrix(config_.camera_matrix) ||
        config_.camera_matrix.at<double>(0, 0) <= 0.0 ||
        config_.camera_matrix.at<double>(1, 1) <= 0.0)
    {
        throw std::invalid_argument("invalid query camera calibration");
    }
    if (config_.gsd_downsample_factor < 1)
        throw std::invalid_argument("gsd_downsample_factor must be a positive integer");
    if (config_.gsd_downsample_factor > 1)
    {
        const cv::Size sampled(
            cvRound(config_.input_size.width / static_cast<double>(config_.gsd_downsample_factor)),
            cvRound(config_.input_size.height / static_cast<double>(config_.gsd_downsample_factor)));
        if (sampled.width < 8 || sampled.height < 8)
            throw std::invalid_argument("GSD resize would make the input smaller than 8 pixels");
        const double sx = static_cast<double>(sampled.width) / config_.input_size.width;
        const double sy = static_cast<double>(sampled.height) / config_.input_size.height;
        // Match cv::resize's pixel-centre convention, including dimension
        // rounding. Distortion remains in normalized coordinates, unchanged.
        config_.camera_matrix = config_.camera_matrix.clone();
        config_.camera_matrix.row(0) *= sx;
        config_.camera_matrix.row(1) *= sy;
        config_.camera_matrix.at<double>(0, 2) += 0.5 * sx - 0.5;
        config_.camera_matrix.at<double>(1, 2) += 0.5 * sy - 0.5;
        config_.input_size = sampled;
    }
    if (config_.input_is_rectified) return;
    if (!finiteMatrix(config_.distortion))
        throw std::invalid_argument("invalid query distortion coefficients");
    if (config_.distortion_model == "equidistant")
    {
        if (config_.distortion.total() < 4)
            throw std::invalid_argument(
                "equidistant calibration needs four coefficients");
    }
    else if (config_.distortion_model != "plumb_bob")
    {
        throw std::invalid_argument(
            "unsupported query distortion model: " + config_.distortion_model);
    }
}

bool cameraOrientationWithReferenceTilt(
    const Eigen::Quaterniond& orientation_vins_camera,
    const Eigen::Quaterniond& orientation_reference_camera,
    Eigen::Quaterniond* output, std::string* error)
{
    if (!output ||
        !loose_vpr_common::isFiniteNonzeroQuaternion(orientation_vins_camera) ||
        !loose_vpr_common::isFiniteNonzeroQuaternion(orientation_reference_camera))
    {
        if (error) *error = "invalid camera orientation for reference tilt";
        return false;
    }
    const Eigen::Vector3d vio_x =
        orientation_vins_camera.normalized().toRotationMatrix().col(0);
    const Eigen::Vector3d reference_x =
        orientation_reference_camera.normalized().toRotationMatrix().col(0);
    if (vio_x.head<2>().norm() < 1.0e-6 ||
        reference_x.head<2>().norm() < 1.0e-6)
    {
        if (error) *error = "camera image x-axis has no stable heading";
        return false;
    }
    const double heading_delta = std::atan2(vio_x.y(), vio_x.x()) -
        std::atan2(reference_x.y(), reference_x.x());
    *output = (Eigen::Quaterniond(Eigen::AngleAxisd(
        heading_delta, Eigen::Vector3d::UnitZ())) *
        orientation_reference_camera.normalized()).normalized();
    return true;
}

bool QueryImagePreprocessor::targetRotation(
    const Eigen::Quaterniond& orientation_vins_camera,
    bool north_rotation_valid, double north_rotation_deg,
    Eigen::Matrix3d* rotation_target_camera, std::string* error) const
{
    if (!rotation_target_camera ||
        !loose_vpr_common::isFiniteNonzeroQuaternion(orientation_vins_camera) ||
        !std::isfinite(north_rotation_deg))
    {
        if (error) *error = "query camera orientation or North rotation is invalid";
        return false;
    }
    const Eigen::Matrix3d rotation_vins_camera =
        orientation_vins_camera.normalized().toRotationMatrix();
    Eigen::Vector3d target_x = rotation_vins_camera.col(0);
    target_x.z() = 0.0;
    if (!target_x.allFinite() || target_x.head<2>().norm() < 1.0e-6)
    {
        if (error) *error = "camera image x-axis has no stable horizontal heading";
        return false;
    }
    target_x.normalize();
    if (north_rotation_valid)
    {
        const double angle = loose_vpr_common::degreesToRadians(north_rotation_deg);
        const Eigen::Matrix2d image_rotation =
            loose_vpr_common::rotationMatrix2d(-angle);
        target_x.head<2>() = image_rotation * target_x.head<2>();
    }
    const Eigen::Vector3d target_z(0.0, 0.0, -1.0);
    const Eigen::Vector3d target_y = target_z.cross(target_x).normalized();
    Eigen::Matrix3d rotation_vins_target;
    rotation_vins_target.col(0) = target_x;
    rotation_vins_target.col(1) = target_y;
    rotation_vins_target.col(2) = target_z;
    *rotation_target_camera =
        rotation_vins_target.transpose() * rotation_vins_camera;
    return rotation_target_camera->allFinite();
}

bool QueryImagePreprocessor::initializeCompositeMap(
    const Eigen::Matrix3d& rotation_target_camera,
    cv::Mat* map_x, cv::Mat* map_y, cv::Mat* output_camera_matrix,
    cv::Size* output_size, std::string* error) const
{
    if (!map_x || !map_y || !output_camera_matrix || !output_size)
    {
        if (error) *error = "composite remap output is null";
        return false;
    }
    std::vector<cv::Point2f> source_boundary;
    source_boundary.reserve(2 * (config_.input_size.width + config_.input_size.height));
    for (int column = 0; column < config_.input_size.width; ++column)
    {
        source_boundary.emplace_back(static_cast<float>(column), 0.0F);
        source_boundary.emplace_back(static_cast<float>(column),
                                     static_cast<float>(config_.input_size.height - 1));
    }
    for (int row = 1; row + 1 < config_.input_size.height; ++row)
    {
        source_boundary.emplace_back(0.0F, static_cast<float>(row));
        source_boundary.emplace_back(static_cast<float>(config_.input_size.width - 1),
                                     static_cast<float>(row));
    }
    std::vector<cv::Point2f> normalized_boundary;
    if (config_.input_is_rectified)
    {
        cv::undistortPoints(source_boundary, normalized_boundary,
                            config_.camera_matrix, cv::Mat());
    }
    else if (config_.distortion_model == "equidistant")
    {
        cv::fisheye::undistortPoints(source_boundary, normalized_boundary,
                                     config_.camera_matrix, config_.distortion);
    }
    else
    {
        cv::undistortPoints(source_boundary, normalized_boundary,
                            config_.camera_matrix, config_.distortion);
    }

    double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
    min_x = min_y = std::numeric_limits<double>::infinity();
    max_x = max_y = -std::numeric_limits<double>::infinity();
    for (const cv::Point2f& point : normalized_boundary)
    {
        const Eigen::Vector3d target_ray = rotation_target_camera *
            Eigen::Vector3d(point.x, point.y, 1.0);
        if (!target_ray.allFinite() || target_ray.z() <= kMinimumProjectiveDepth)
        {
            if (error) *error = "composite remap crosses the camera horizon";
            return false;
        }
        const cv::Matx31d projected = cv::Matx33d(config_.camera_matrix) *
            cv::Matx31d(target_ray.x(), target_ray.y(), target_ray.z());
        const double x = projected(0) / projected(2);
        const double y = projected(1) / projected(2);
        if (!std::isfinite(x) || !std::isfinite(y))
        {
            if (error) *error = "composite remap has non-finite image bounds";
            return false;
        }
        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x);
        max_y = std::max(max_y, y);
    }
    if (normalized_boundary.empty())
    {
        if (error) *error = "composite remap has no source-image boundary";
        return false;
    }
    min_x = snapNearInteger(min_x);
    min_y = snapNearInteger(min_y);
    max_x = snapNearInteger(max_x);
    max_y = snapNearInteger(max_y);
    const double origin_x = std::floor(min_x);
    const double origin_y = std::floor(min_y);
    output_size->width =
        static_cast<int>(std::ceil(max_x) - origin_x + 1.0);
    output_size->height =
        static_cast<int>(std::ceil(max_y) - origin_y + 1.0);
    if (output_size->width <= 0 || output_size->height <= 0 ||
        output_size->width > kMaximumExpansionFactor * config_.input_size.width ||
        output_size->height > kMaximumExpansionFactor * config_.input_size.height)
    {
        if (error) *error = "composite-remap output canvas is unbounded";
        return false;
    }

    cv::Mat translation = cv::Mat::eye(3, 3, CV_64F);
    translation.at<double>(0, 2) = -origin_x;
    translation.at<double>(1, 2) = -origin_y;
    *output_camera_matrix = translation * config_.camera_matrix;
    const cv::Mat rectification = eigenToCv(rotation_target_camera);
    if (!config_.input_is_rectified && config_.distortion_model == "equidistant")
    {
        cv::fisheye::initUndistortRectifyMap(
            config_.camera_matrix, config_.distortion, rectification,
            *output_camera_matrix, *output_size, CV_32FC1, *map_x, *map_y);
    }
    else
    {
        const cv::Mat distortion = config_.input_is_rectified
            ? cv::Mat() : config_.distortion;
        cv::initUndistortRectifyMap(
            config_.camera_matrix, distortion, rectification,
            *output_camera_matrix, *output_size, CV_32FC1, *map_x, *map_y);
    }
    return finiteMatrix(*map_x) && finiteMatrix(*map_y);
}

bool QueryImagePreprocessor::process(
    const cv::Mat& input,
    const Eigen::Quaterniond& orientation_vins_camera,
    bool north_rotation_valid,
    double north_rotation_deg,
    ProcessedQueryImage* output,
    std::string* error) const
{
    if (!output || input.empty() || input.size() != original_input_size_)
    {
        if (error) *error = "query image does not match the configured input geometry";
        return false;
    }
    *output = ProcessedQueryImage{};
    cv::Mat sampled_input = input;
    if (config_.gsd_downsample_factor > 1)
    {
        const auto resize_started = std::chrono::steady_clock::now();
        cv::resize(input, sampled_input, config_.input_size, 0.0, 0.0, cv::INTER_AREA);
        output->input_resize_ms = elapsedMilliseconds(resize_started);
    }
    Eigen::Matrix3d rotation_target_camera;
    if (!targetRotation(orientation_vins_camera, north_rotation_valid,
                        north_rotation_deg, &rotation_target_camera, error))
        return false;

    const auto map_started = std::chrono::steady_clock::now();
    cv::Mat map_x, map_y;
    cv::Size output_size;
    if (!initializeCompositeMap(rotation_target_camera, &map_x, &map_y,
                                &output->camera_matrix, &output_size, error))
        return false;
    output->composite_map_ms = elapsedMilliseconds(map_started);

    const auto remap_started = std::chrono::steady_clock::now();
    cv::remap(sampled_input, output->image, map_x, map_y, cv::INTER_LINEAR,
              cv::BORDER_CONSTANT, cv::Scalar::all(0));
    const cv::Mat source_mask(config_.input_size, CV_8UC1, cv::Scalar(255));
    cv::remap(source_mask, output->valid_mask, map_x, map_y, cv::INTER_NEAREST,
              cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::erode(output->valid_mask, output->valid_mask, cv::Mat(),
              cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
    output->composite_remap_ms = elapsedMilliseconds(remap_started);

    const int reference_x = cvRound(output->camera_matrix.at<double>(0, 2));
    const int reference_y = cvRound(output->camera_matrix.at<double>(1, 2));
    if (reference_x < 0 || reference_y < 0 ||
        reference_x >= output->valid_mask.cols ||
        reference_y >= output->valid_mask.rows ||
        output->valid_mask.at<uint8_t>(reference_y, reference_x) == 0)
    {
        if (error) *error = "gravity-down reference ray is outside the source image";
        return false;
    }
    output->virtual_nadir = true;
    output->north_rotation_applied = north_rotation_valid;
    output->valid_mask_ratio =
        static_cast<double>(cv::countNonZero(output->valid_mask)) /
        std::max<size_t>(1, output->valid_mask.total());
    return true;
}

}  // namespace loose_vpr_query
