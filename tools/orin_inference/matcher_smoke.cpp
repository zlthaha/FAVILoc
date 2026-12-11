#include "light_glue.h"
#include "super_point.h"

#include <cuda_runtime_api.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using Clock = std::chrono::steady_clock;

struct Options
{
    std::string superpoint_onnx;
    std::string superpoint_engine;
    std::string lightglue_onnx;
    std::string lightglue_engine;
    std::string report;
    int warmup = 3;
    int repeats = 20;
};

struct Stats
{
    double median = 0.0;
    double p95 = 0.0;
    double p99 = 0.0;
    double mean = 0.0;
};

void require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

Options parse_args(int argc, char** argv)
{
    Options options;
    for (int i = 1; i < argc; ++i)
    {
        const std::string key(argv[i]);
        if (key == "--help")
        {
            std::cout << "Usage: matcher_smoke --superpoint-onnx FILE --superpoint-engine FILE "
                         "--lightglue-onnx FILE --lightglue-engine FILE --report FILE "
                         "[--warmup N] [--repeats N]\n";
            std::exit(0);
        }
        require(i + 1 < argc, "missing value for " + key);
        const std::string value(argv[++i]);
        if (key == "--superpoint-onnx") options.superpoint_onnx = value;
        else if (key == "--superpoint-engine") options.superpoint_engine = value;
        else if (key == "--lightglue-onnx") options.lightglue_onnx = value;
        else if (key == "--lightglue-engine") options.lightglue_engine = value;
        else if (key == "--report") options.report = value;
        else if (key == "--warmup") options.warmup = std::stoi(value);
        else if (key == "--repeats") options.repeats = std::stoi(value);
        else throw std::runtime_error("unknown option: " + key);
    }
    require(!options.superpoint_onnx.empty() && !options.superpoint_engine.empty() &&
                !options.lightglue_onnx.empty() && !options.lightglue_engine.empty() &&
                !options.report.empty(),
            "all model and report paths are required");
    require(options.warmup >= 0 && options.repeats >= 1, "warmup must be >= 0 and repeats >= 1");
    return options;
}

Stats summarize(std::vector<double> values)
{
    std::sort(values.begin(), values.end());
    const auto percentile = [&values](double fraction) {
        const size_t index = static_cast<size_t>(std::ceil(fraction * values.size())) - 1;
        return values[std::min(index, values.size() - 1)];
    };
    return {percentile(0.5), percentile(0.95), percentile(0.99),
            std::accumulate(values.begin(), values.end(), 0.0) / values.size()};
}

void require_finite(const Eigen::Matrix<float, 259, Eigen::Dynamic>& features)
{
    require(features.rows() == 259, "SuperPoint returned wrong feature row count");
    require(features.allFinite(), "SuperPoint returned non-finite features");
    for (int i = 0; i < features.cols(); ++i)
    {
        const float norm = features.block(3, i, 256, 1).norm();
        require(std::isfinite(norm) && (features.cols() == 0 || norm > 0.5F),
                "SuperPoint returned invalid descriptor norm");
    }
}

Eigen::Matrix<float, 258, Eigen::Dynamic> synthetic_features(int count, float phase)
{
    Eigen::Matrix<float, 258, Eigen::Dynamic> features(258, count);
    for (int i = 0; i < count; ++i)
    {
        features(0, i) = -0.48F + 0.96F * static_cast<float>(i + 1) / static_cast<float>(count + 1);
        features(1, i) = 0.48F - 0.96F * static_cast<float>((i * 37) % count + 1) /
                                          static_cast<float>(count + 1);
        for (int d = 0; d < 256; ++d)
            features(d + 2, i) = std::sin((i + 1) * (d + 3) * 0.013F + phase);
        features.col(i).tail(256).normalize();
    }
    return features;
}

struct LightGlueResult
{
    int points = 0;
    int matches = 0;
    Stats timing;
};

bool valid_string(const std::string& value)
{
    return value.find_first_of("\\\"\n\r\t") == std::string::npos;
}
}  // namespace

int main(int argc, char** argv)
{
    try
    {
        const Options options = parse_args(argc, argv);
        int device = 0;
        require(cudaGetDevice(&device) == cudaSuccess, "cannot query active CUDA device");
        cudaDeviceProp properties{};
        require(cudaGetDeviceProperties(&properties, device) == cudaSuccess, "cannot query CUDA device");

        SuperPointConfig sp_config;
        sp_config.max_keypoints = 512;
        sp_config.keypoint_threshold = 0.004F;
        sp_config.remove_borders = 4;
        sp_config.resize_width = 512;
        sp_config.resize_height = 512;
        sp_config.resize_long_edge = 752;
        sp_config.input_tensor_names = {"input"};
        sp_config.output_tensor_names = {"scores", "descriptors"};
        sp_config.onnx_file = options.superpoint_onnx;
        sp_config.engine_file = options.superpoint_engine;
        SuperPoint superpoint(sp_config);
        require(superpoint.build(), "failed to build or load SuperPoint engine");

        cv::Mat image(480, 752, CV_8UC1);
        cv::RNG rng(20261025);
        rng.fill(image, cv::RNG::UNIFORM, 0, 256);
        cv::GaussianBlur(image, image, cv::Size(3, 3), 0.7);
        Eigen::Matrix<float, 259, Eigen::Dynamic> sp_features;
        std::vector<double> sp_ms;
        int sp_points = -1;
        for (int i = -options.warmup; i < options.repeats; ++i)
        {
            const auto start = Clock::now();
            require(superpoint.infer(image, sp_features), "SuperPoint inference failed");
            const double elapsed = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
            require_finite(sp_features);
            require(sp_features.cols() <= 512, "SuperPoint exceeded max_keypoints");
            if (sp_points >= 0) require(sp_features.cols() == sp_points, "SuperPoint output is not repeatable");
            sp_points = sp_features.cols();
            if (i >= 0) sp_ms.push_back(elapsed);
        }
        const Stats sp_stats = summarize(sp_ms);

        PointMatcherConfig lg_config;
        lg_config.dla_core = -1;
        lg_config.match_threshold = 0.1F;
        lg_config.input_tensor_names = {"keypoints_0", "keypoints_1", "descriptors_0", "descriptors_1"};
        lg_config.output_tensor_names = {"scores"};
        lg_config.onnx_file = options.lightglue_onnx;
        lg_config.engine_file = options.lightglue_engine;
        SuperPointLightGlue lightglue(lg_config);
        require(lightglue.build(), "failed to build or load LightGlue engine");

        std::vector<LightGlueResult> lg_results;
        const std::vector<int> point_counts{1, 128, 256, 512, 1024};
        for (const int count : point_counts)
        {
            const auto features0 = synthetic_features(count, 0.0F);
            const auto features1 = synthetic_features(count, 0.07F);
            Eigen::Matrix<int, Eigen::Dynamic, 2> indices;
            Eigen::Matrix<float, Eigen::Dynamic, 1> scores;
            std::vector<double> timings;
            int match_count = -1;
            for (int i = -options.warmup; i < options.repeats; ++i)
            {
                const auto start = Clock::now();
                require(lightglue.infer(features0, features1, indices, scores),
                        "LightGlue inference failed at point count " + std::to_string(count));
                const double elapsed = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
                require(indices.cols() == 2 && scores.rows() == indices.rows(), "LightGlue output shape mismatch");
                require(scores.allFinite(), "LightGlue returned non-finite match scores");
                for (int j = 0; j < indices.rows(); ++j)
                    require(indices(j, 0) >= 0 && indices(j, 0) < count &&
                                indices(j, 1) >= 0 && indices(j, 1) < count,
                            "LightGlue returned an out-of-range match index");
                if (match_count >= 0) require(indices.rows() == match_count, "LightGlue output is not repeatable");
                match_count = indices.rows();
                if (i >= 0) timings.push_back(elapsed);
            }
            lg_results.push_back({count, match_count, summarize(timings)});
        }

        require(valid_string(properties.name), "CUDA device name contains unsupported JSON characters");
        std::ofstream report(options.report);
        require(report.good(), "cannot create report: " + options.report);
        report << std::fixed << std::setprecision(4);
        report << "{\n  \"passed\": true,\n  \"device\": \"" << properties.name << "\",\n"
               << "  \"tensorrt_runtime_version\": " << getInferLibVersion() << ",\n"
               << "  \"input\": \"synthetic grayscale image 480x752\",\n"
               << "  \"warmup\": " << options.warmup << ",\n  \"repeats\": " << options.repeats << ",\n"
               << "  \"superpoint\": {\"keypoints\": " << sp_points
               << ", \"median_ms\": " << sp_stats.median << ", \"p95_ms\": " << sp_stats.p95
               << ", \"p99_ms\": " << sp_stats.p99 << ", \"mean_ms\": " << sp_stats.mean << "},\n"
               << "  \"lightglue\": [\n";
        for (size_t i = 0; i < lg_results.size(); ++i)
        {
            const auto& result = lg_results[i];
            report << "    {\"points_per_image\": " << result.points << ", \"matches\": " << result.matches
                   << ", \"median_ms\": " << result.timing.median << ", \"p95_ms\": " << result.timing.p95
                   << ", \"p99_ms\": " << result.timing.p99 << ", \"mean_ms\": " << result.timing.mean << "}"
                   << (i + 1 == lg_results.size() ? "\n" : ",\n");
        }
        report << "  ]\n}\n";
        report.close();
        require(report.good(), "failed writing report");
        std::cout << "SuperPoint: " << sp_points << " points, median=" << sp_stats.median
                  << " ms, p95=" << sp_stats.p95 << " ms\n";
        for (const auto& result : lg_results)
            std::cout << "LightGlue N=" << result.points << ": " << result.matches
                      << " matches, median=" << result.timing.median << " ms, p95=" << result.timing.p95 << " ms\n";
        std::cout << "Report: " << options.report << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "matcher_smoke failed: " << error.what() << std::endl;
        return 1;
    }
}
