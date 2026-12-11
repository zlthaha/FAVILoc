#pragma once

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <string>

namespace loose_vpr_query
{

// Keep the VIO camera x-axis heading while taking only the reference camera's
// inclination. The reference world's yaw is intentionally discarded.
bool cameraOrientationWithReferenceTilt(
    const Eigen::Quaterniond& orientation_vins_camera,
    const Eigen::Quaterniond& orientation_reference_camera,
    Eigen::Quaterniond* output, std::string* error);

struct QueryImagePreprocessorConfig
{
    cv::Size input_size;
    cv::Mat camera_matrix;
    cv::Mat distortion;
    std::string distortion_model;
    bool input_is_rectified = false;
    // Dataset-specific integer raw-image divisor, before any geometric warp.
    // 1 preserves native resolution. The later network resize is unchanged.
    int gsd_downsample_factor = 1;
};

struct ProcessedQueryImage
{
    cv::Mat image;
    cv::Mat valid_mask;
    cv::Mat camera_matrix;
    bool virtual_nadir = false;
    bool north_rotation_applied = false;
    double composite_map_ms = 0.0;
    double input_resize_ms = 0.0;
    double composite_remap_ms = 0.0;
    double valid_mask_ratio = 0.0;
};

// Map one selected distorted VPR frame directly into its final rectified
// virtual camera. A known North-up yaw is included in the same inverse map;
// without a yaw prior the output remains virtual-nadir but not North-up so the
// Matcher can retain its initialization sweep.
class QueryImagePreprocessor
{
public:
    explicit QueryImagePreprocessor(const QueryImagePreprocessorConfig& config);

    bool process(const cv::Mat& input,
                 const Eigen::Quaterniond& orientation_vins_camera,
                 bool north_rotation_valid,
                 double north_rotation_deg,
                 ProcessedQueryImage* output,
                 std::string* error) const;

private:
    bool targetRotation(const Eigen::Quaterniond& orientation_vins_camera,
                        bool north_rotation_valid, double north_rotation_deg,
                        Eigen::Matrix3d* rotation_target_camera,
                        std::string* error) const;
    bool initializeCompositeMap(
        const Eigen::Matrix3d& rotation_target_camera,
        cv::Mat* map_x, cv::Mat* map_y, cv::Mat* output_camera_matrix,
        cv::Size* output_size, std::string* error) const;

    QueryImagePreprocessorConfig config_;
    cv::Size original_input_size_;
};

}  // namespace loose_vpr_query
