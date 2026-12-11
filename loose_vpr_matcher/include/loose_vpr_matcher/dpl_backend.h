#pragma once

#include "loose_vpr_matcher/satellite_feature_cache.h"

#include <opencv2/core.hpp>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace loose_vpr_matcher
{

struct DplBackendConfig
{
    std::string superpoint_onnx;
    std::string superpoint_engine;
    std::string lightglue_onnx;
    std::string lightglue_engine;
    int max_keypoints = 512;
    float keypoint_threshold = 0.004F;
    int remove_borders = 4;
    int resize_long_edge = 512;
    float match_threshold = 0.1F;
};

struct DplMatchTiming
{
    double feature_normalization_ms = 0.0;
    double lightglue_ms = 0.0;
};

class DplBackend
{
public:
    explicit DplBackend(const DplBackendConfig& config);
    ~DplBackend();
    // Initialize only SuperPoint for offline satellite-cache generation.
    // Online matching should continue to use initialize(), which also loads
    // LightGlue.
    bool initializeSuperPointOnly(std::string* error = nullptr);
    bool initialize(std::string* error = nullptr);
    bool extract(const cv::Mat& image, const cv::Mat& valid_mask,
                 FeatureMatrix* features, std::string* error = nullptr);
    bool match(const FeatureMatrix& query, int query_width, int query_height,
               const FeatureMatrix& satellite, int satellite_width, int satellite_height,
               float minimum_score,
               std::vector<std::pair<int, int>>* matches,
               std::vector<float>* scores, std::string* error = nullptr,
               DplMatchTiming* timing = nullptr);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace loose_vpr_matcher
