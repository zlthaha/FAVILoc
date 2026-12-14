#include "loose_vpr_matcher/dpl_backend.h"

#include "feature_utils.h"
#include "light_glue.h"
#include "super_point.h"

#include <cuda_runtime_api.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

namespace loose_vpr_matcher
{

struct DplBackend::Impl
{
    explicit Impl(const DplBackendConfig& cfg) : config(cfg) {}
    DplBackendConfig config;
    std::unique_ptr<SuperPoint> superpoint;
    std::unique_ptr<SuperPointLightGlue> lightglue;
};

DplBackend::DplBackend(const DplBackendConfig& config) : impl_(new Impl(config)) {}
DplBackend::~DplBackend() = default;

bool DplBackend::initializeSuperPointOnly(std::string* error)
{
    int device_count = 0;
    cudaError_t cuda_status = cudaGetDeviceCount(&device_count);
    if (cuda_status != cudaSuccess || device_count < 1)
    {
        if (error)
        {
            std::ostringstream stream;
            stream << "CUDA preflight failed before TensorRT initialization: ";
            if (cuda_status != cudaSuccess)
                stream << cudaGetErrorString(cuda_status) << " (" << static_cast<int>(cuda_status) << ')';
            else
                stream << "no CUDA-capable device is visible";
            *error = stream.str();
        }
        return false;
    }

    cuda_status = cudaSetDevice(0);
    if (cuda_status == cudaSuccess) cuda_status = cudaFree(nullptr);
    if (cuda_status != cudaSuccess)
    {
        if (error)
        {
            std::ostringstream stream;
            stream << "CUDA context preflight failed before TensorRT initialization: "
                   << cudaGetErrorString(cuda_status) << " (" << static_cast<int>(cuda_status) << ')';
            *error = stream.str();
        }
        return false;
    }

    if (impl_->superpoint) return true;

    SuperPointConfig sp;
    sp.max_keypoints = impl_->config.max_keypoints;
    sp.keypoint_threshold = impl_->config.keypoint_threshold;
    sp.remove_borders = impl_->config.remove_borders;
    sp.resize_long_edge = impl_->config.resize_long_edge;
    sp.resize_width = impl_->config.resize_long_edge;
    sp.resize_height = impl_->config.resize_long_edge;
    sp.input_tensor_names.push_back("input");
    sp.output_tensor_names.push_back("scores");
    sp.output_tensor_names.push_back("descriptors");
    sp.onnx_file = impl_->config.superpoint_onnx;
    sp.engine_file = impl_->config.superpoint_engine;

    impl_->superpoint.reset(new SuperPoint(sp));
    if (!impl_->superpoint->build())
    {
        if (error) *error = "failed to build/deserialize VINS-Fusion SuperPoint";
        impl_->superpoint.reset();
        return false;
    }

    return true;
}

bool DplBackend::initialize(std::string* error)
{
    if (!initializeSuperPointOnly(error)) return false;
    if (impl_->lightglue) return true;

    PointMatcherConfig lg;
    lg.matcher = 0;
    lg.dla_core = -1;
    lg.match_threshold = impl_->config.match_threshold;
    lg.input_tensor_names = {"keypoints_0", "keypoints_1", "descriptors_0", "descriptors_1"};
    lg.output_tensor_names = {"scores"};
    lg.onnx_file = impl_->config.lightglue_onnx;
    lg.engine_file = impl_->config.lightglue_engine;
    impl_->lightglue.reset(new SuperPointLightGlue(lg));
    if (!impl_->lightglue->build())
    {
        if (error) *error = "failed to build/deserialize VINS-Fusion LightGlue";
        impl_->lightglue.reset();
        impl_->superpoint.reset();
        return false;
    }
    return true;
}

bool DplBackend::extract(const cv::Mat& image, const cv::Mat& valid_mask,
                         FeatureMatrix* features, std::string* error)
{
    if (!features || image.empty() || !impl_->superpoint)
    {
        if (error) *error = "SuperPoint backend is not initialized or image is empty";
        return false;
    }
    if (!valid_mask.empty() &&
        (valid_mask.type() != CV_8UC1 || valid_mask.size() != image.size()))
    {
        if (error) *error = "SuperPoint valid mask must be CV_8UC1 and match the query image size";
        return false;
    }
    cv::Mat gray;
    if (image.channels() == 1)
        gray = image;
    else if (image.channels() == 3)
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    else if (image.channels() == 4)
        cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
    else
    {
        if (error) *error = "unsupported image channel count";
        return false;
    }
    if (gray.depth() != CV_8U)
        gray.convertTo(gray, CV_8U);

    Eigen::Matrix<float, 259, Eigen::Dynamic> raw;
    if (!impl_->superpoint->infer(gray, raw))
    {
        if (error) *error = "SuperPoint inference failed";
        return false;
    }
    int kept = 0;
    features->resize(259, raw.cols());
    for (int i = 0; i < raw.cols(); ++i)
    {
        const float x = raw(1, i);
        const float y = raw(2, i);
        if (x < 1.0F || y < 1.0F || x >= gray.cols - 1.0F || y >= gray.rows - 1.0F)
            continue;
        if (!valid_mask.empty())
        {
            const int mask_x = std::max(0, std::min(valid_mask.cols - 1, cvRound(x)));
            const int mask_y = std::max(0, std::min(valid_mask.rows - 1, cvRound(y)));
            if (valid_mask.at<uint8_t>(mask_y, mask_x) == 0) continue;
        }
        features->col(kept++) = raw.col(i);
    }
    features->conservativeResize(259, kept);
    return true;
}

bool DplBackend::match(const FeatureMatrix& query, int query_width, int query_height,
                       const FeatureMatrix& satellite, int satellite_width, int satellite_height,
                       float minimum_score,
                       std::vector<std::pair<int, int>>* matches,
                       std::vector<float>* scores, std::string* error,
                       DplMatchTiming* timing)
{
    if (timing) *timing = DplMatchTiming{};
    if (!matches || !scores || !impl_->lightglue || query.cols() == 0 || satellite.cols() == 0 ||
        !std::isfinite(minimum_score) || minimum_score < 0.0F || minimum_score > 1.0F)
    {
        if (error) *error = "LightGlue backend is not initialized or match inputs are invalid";
        return false;
    }
    matches->clear();
    scores->clear();

    const auto normalization_started = std::chrono::steady_clock::now();
    const float scale = 0.5F;
    Eigen::Matrix<float, 259, Eigen::Dynamic> nq = query;
    Eigen::Matrix<float, 259, Eigen::Dynamic> ns = satellite;
    const float qinv = scale / static_cast<float>(std::max(query_width, query_height));
    const float sinv = scale / static_cast<float>(std::max(satellite_width, satellite_height));
    for (int i = 0; i < query.cols(); ++i)
    {
        nq(1, i) = (query(1, i) - query_width / 2.0F) * qinv;
        nq(2, i) = (query(2, i) - query_height / 2.0F) * qinv;
    }
    for (int i = 0; i < satellite.cols(); ++i)
    {
        ns(1, i) = (satellite(1, i) - satellite_width / 2.0F) * sinv;
        ns(2, i) = (satellite(2, i) - satellite_height / 2.0F) * sinv;
    }
    if (timing)
    {
        timing->feature_normalization_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - normalization_started).count();
    }

    Eigen::Matrix<int, Eigen::Dynamic, 2> match_index;
    Eigen::Matrix<float, Eigen::Dynamic, 1> match_score;
    const auto lightglue_started = std::chrono::steady_clock::now();
    const bool inferred = impl_->lightglue->infer(
        nq.bottomRows(258), ns.bottomRows(258), match_index, match_score);
    if (timing)
    {
        timing->lightglue_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - lightglue_started).count();
    }
    if (!inferred)
    {
        if (error) *error = "LightGlue inference failed";
        return false;
    }
    for (int i = 0; i < match_index.rows(); ++i)
    {
        const float score = match_score(i);
        const int q = match_index(i, 0);
        const int s = match_index(i, 1);
        if (!std::isfinite(score) || score < minimum_score ||
            q < 0 || q >= query.cols() || s < 0 || s >= satellite.cols())
            continue;
        matches->emplace_back(q, s);
        scores->push_back(score);
    }
    return true;
}

}  // namespace loose_vpr_matcher
