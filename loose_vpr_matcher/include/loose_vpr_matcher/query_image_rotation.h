#pragma once

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace loose_vpr_matcher
{

struct ExpandedRotationResult
{
    cv::Mat image;
    cv::Mat valid_mask;
    cv::Mat affine;
};

// Rotate about the input image centre and enlarge the destination canvas so
// that every source pixel remains representable. valid_mask is 255 only in
// pixels originating from the source image; mask_erosion_px additionally
// excludes a band next to the padding boundary.
bool rotateImageExpanded(const cv::Mat& input, const cv::Mat& input_valid_mask,
                         double rotation_deg, int mask_erosion_px,
                         ExpandedRotationResult* result, std::string* error = nullptr);

// Apply the image-space affine transform to the camera principal point. Other
// intrinsic entries are preserved because the matcher only consumes cx/cy.
bool transformCameraPrincipalPoint(const cv::Mat& input_camera_matrix, const cv::Mat& affine,
                                   cv::Mat* output_camera_matrix, std::string* error = nullptr);

// Return only rotations that Matcher still has to apply. Query-applied
// North-up pixels use zero; unknown yaw optionally retains the legacy sweep.
std::vector<double> matcherRotationCandidates(bool north_rotation_valid,
                                              bool north_rotation_applied,
                                              double north_rotation_deg,
                                              bool yaw_init_sweep_enabled);

}  // namespace loose_vpr_matcher
