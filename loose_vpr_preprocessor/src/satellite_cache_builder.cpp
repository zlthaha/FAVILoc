#include "loose_vpr_matcher/dpl_backend.h"
#include "loose_vpr_matcher/satellite_georeference.h"

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sys/stat.h>
#include <sys/types.h>
#include <string>

namespace
{

std::string parentDir(const std::string& path)
{
    const std::string::size_type slash = path.find_last_of('/');
    return slash == std::string::npos ? "." : path.substr(0, slash);
}

std::string resolvePath(const std::string& base, const std::string& path)
{
    if (!path.empty() && path.front() == '/') return path;
    return base.empty() ? path : base + "/" + path;
}

bool ensureDirectory(const std::string& path)
{
    if (path.empty() || path == ".") return true;
    std::string current;
    if (path.front() == '/') current = "/";
    size_t begin = path.front() == '/' ? 1 : 0;
    while (begin <= path.size())
    {
        const size_t end = path.find('/', begin);
        const std::string part = path.substr(begin, end == std::string::npos ? std::string::npos : end - begin);
        if (!part.empty())
        {
            if (!current.empty() && current.back() != '/') current += '/';
            current += part;
            if (mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) return false;
        }
        if (end == std::string::npos) break;
        begin = end + 1;
    }
    return true;
}

bool writeValue(std::ofstream& output, const void* data, size_t size)
{
    output.write(static_cast<const char*>(data), static_cast<std::streamsize>(size));
    return output.good();
}

bool writeTile(const std::string& path, const cv::Mat& image,
               const Eigen::Matrix<float, 259, Eigen::Dynamic>& features,
               double center_lon, double center_lat, double side_length_m)
{
    if (!ensureDirectory(parentDir(path))) return false;
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output.is_open()) return false;

    const char magic[8] = {'S', 'A', 'T', 'F', 'C', '0', '1', '\0'};
    const uint32_t version = 1;
    const uint32_t width = static_cast<uint32_t>(image.cols);
    const uint32_t height = static_cast<uint32_t>(image.rows);
    const uint32_t feature_dim = 256;
    const uint32_t num_features = static_cast<uint32_t>(features.cols());
    const uint32_t header_padding = 0;  // FileHeader ABI aligns its doubles to byte 32.
    if (!writeValue(output, magic, sizeof(magic)) ||
        !writeValue(output, &version, sizeof(version)) ||
        !writeValue(output, &width, sizeof(width)) ||
        !writeValue(output, &height, sizeof(height)) ||
        !writeValue(output, &feature_dim, sizeof(feature_dim)) ||
        !writeValue(output, &num_features, sizeof(num_features)) ||
        !writeValue(output, &header_padding, sizeof(header_padding)) ||
        !writeValue(output, &center_lon, sizeof(center_lon)) ||
        !writeValue(output, &center_lat, sizeof(center_lat)) ||
        !writeValue(output, &side_length_m, sizeof(side_length_m)))
        return false;

    // The legacy SATFC01 ABI includes LLH fields.  This module intentionally
    // does not load DSM: write explicit zero placeholders and valid=0; current
    // loose matcher uses only image coordinates and descriptors.
    const double zero = 0.0;
    const uint8_t invalid_llh = 0;
    for (int i = 0; i < features.cols(); ++i)
    {
        const float score = features(0, i);
        const float x = features(1, i);
        const float y = features(2, i);
        if (!std::isfinite(score) || !std::isfinite(x) || !std::isfinite(y)) return false;
        if (!writeValue(output, &score, sizeof(score)) ||
            !writeValue(output, &x, sizeof(x)) ||
            !writeValue(output, &y, sizeof(y)))
            return false;
        for (int j = 0; j < 256; ++j)
        {
            const float value = features(j + 3, i);
            if (!std::isfinite(value) || !writeValue(output, &value, sizeof(value))) return false;
        }
        if (!writeValue(output, &zero, sizeof(zero)) ||
            !writeValue(output, &zero, sizeof(zero)) ||
            !writeValue(output, &zero, sizeof(zero)) ||
            !writeValue(output, &invalid_llh, sizeof(invalid_llh)))
            return false;
    }
    return output.good();
}

bool validateCache(const std::string& index_path, const std::string& metadata_path)
{
    loose_vpr_matcher::SatelliteFeatureCache cache;
    loose_vpr_matcher::SatelliteGeoreference geo;
    std::string error;
    if (!cache.loadIndex(index_path, &error) || !geo.load(metadata_path, &error))
    {
        std::cerr << error << '\n';
        return false;
    }
    if (cache.tileCount() != geo.tileCount()) return false;
    size_t feature_count = 0;
    size_t empty_tiles = 0;
    for (const std::string& id : cache.tileIds())
    {
        auto tile = cache.loadTile(id, &error);
        if (!tile || !geo.validateTile(id, tile->width, tile->height, &error))
        {
            std::cerr << id << ": " << error << '\n';
            return false;
        }
        if (!tile->features.allFinite()) return false;
        for (int i = 0; i < tile->features.cols(); ++i)
        {
            if (tile->features(1, i) < 0.0F || tile->features(2, i) < 0.0F ||
                tile->features(1, i) >= tile->width || tile->features(2, i) >= tile->height)
                return false;
        }
        double lon = 0.0, lat = 0.0;
        if (!geo.pixelToWGS84(id, tile->width * 0.5, tile->height * 0.5, &lon, &lat) ||
            std::abs(lon - tile->center_lon_deg) > 1e-8 ||
            std::abs(lat - tile->center_lat_deg) > 1e-8)
        {
            std::cerr << "Georeferenced center differs from cache header: " << id << '\n';
            return false;
        }
        feature_count += tile->features.cols();
        if (tile->features.cols() == 0) ++empty_tiles;
    }
    std::cout << "Validated " << cache.tileCount() << " tiles, " << feature_count
              << " SuperPoint features, " << empty_tiles << " empty feature caches using online readers.\n";
    return true;
}

}  // namespace

int main(int argc, char** argv)
{
    const cv::String keys =
        "{help h usage ? |      | print this message }"
        "{index          |      | Matcher SAT feature index.yaml }"
        "{validate-only  |false | validate existing caches with online readers }"
        "{metadata       |      | satellite georeference YAML for validation }"
        "{superpoint-onnx|      | SuperPoint ONNX model }"
        "{superpoint-engine|    | TensorRT engine path (built if missing) }"
        "{max-keypoints  |512   | maximum keypoints per tile }"
        "{keypoint-threshold|0.004| SuperPoint score threshold }"
        "{remove-borders |4     | SuperPoint border }"
        "{resize-long-edge|512  | SuperPoint inference long edge }";
    cv::CommandLineParser parser(argc, argv, keys);
    parser.about("Build SATFC01 SuperPoint caches using the online DPL implementation.");
    if (parser.has("help"))
    {
        parser.printMessage();
        return 0;
    }

    const std::string index_path = parser.get<std::string>("index");
    if (parser.get<bool>("validate-only"))
    {
        const std::string metadata = parser.get<std::string>("metadata");
        if (!parser.check() || index_path.empty() || metadata.empty()) return 2;
        return validateCache(index_path, metadata) ? 0 : 7;
    }
    const std::string onnx_path = parser.get<std::string>("superpoint-onnx");
    const std::string engine_path = parser.get<std::string>("superpoint-engine");
    const int max_keypoints = parser.get<int>("max-keypoints");
    const float keypoint_threshold = parser.get<float>("keypoint-threshold");
    const int remove_borders = parser.get<int>("remove-borders");
    const int resize_long_edge = parser.get<int>("resize-long-edge");
    if (!parser.check() || index_path.empty() || onnx_path.empty() || engine_path.empty() ||
        max_keypoints <= 0 || !std::isfinite(keypoint_threshold) || keypoint_threshold < 0.0F ||
        keypoint_threshold > 1.0F || remove_borders < 0 || resize_long_edge < 104 || resize_long_edge > 1500)
    {
        parser.printErrors();
        return 2;
    }

    cv::FileStorage index(index_path, cv::FileStorage::READ);
    if (!index.isOpened() || index["tiles"].type() != cv::FileNode::SEQ)
    {
        std::cerr << "Cannot read Matcher cache index: " << index_path << '\n';
        return 2;
    }

    loose_vpr_matcher::DplBackendConfig config;
    config.max_keypoints = max_keypoints;
    config.keypoint_threshold = keypoint_threshold;
    config.remove_borders = remove_borders;
    config.resize_long_edge = resize_long_edge;
    config.superpoint_onnx = onnx_path;
    config.superpoint_engine = engine_path;
    if (!ensureDirectory(parentDir(engine_path)))
    {
        std::cerr << "Cannot create SuperPoint engine directory.\n";
        return 3;
    }
    loose_vpr_matcher::DplBackend extractor(config);
    std::string backend_error;
    if (!extractor.initializeSuperPointOnly(&backend_error))
    {
        std::cerr << "Failed to build or load SuperPoint TensorRT engine: " << backend_error << '\n';
        return 3;
    }

    const std::string index_dir = parentDir(index_path);
    int processed = 0;
    for (auto it = index["tiles"].begin(); it != index["tiles"].end(); ++it)
    {
        std::string tile_id, cache_file, image_file;
        int width = 0, height = 0;
        double center_lon = 0.0, center_lat = 0.0, side_length_m = 0.0;
        (*it)["tile_id"] >> tile_id;
        (*it)["file"] >> cache_file;
        (*it)["image_file"] >> image_file;
        (*it)["width"] >> width;
        (*it)["height"] >> height;
        (*it)["center_lon"] >> center_lon;
        (*it)["center_lat"] >> center_lat;
        (*it)["side_length_m"] >> side_length_m;
        if (tile_id.empty() || cache_file.empty() || image_file.empty() || width <= 0 || height <= 0)
        {
            std::cerr << "Invalid tile entry in index.yaml.\n";
            return 4;
        }

        const std::string image_path = resolvePath(index_dir, image_file);
        const std::string output_path = resolvePath(index_dir, cache_file);
        cv::Mat image = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
        if (image.empty() || image.cols != width || image.rows != height)
        {
            std::cerr << "Failed to read tile or dimension mismatch: " << image_path << '\n';
            return 4;
        }
        loose_vpr_matcher::FeatureMatrix features;
        if (!extractor.extract(image, cv::Mat(), &features, &backend_error))
        {
            std::cerr << "SuperPoint extraction failed for " << tile_id << ": " << backend_error << '\n';
            return 5;
        }
        if (!writeTile(output_path, image, features, center_lon, center_lat, side_length_m))
        {
            std::cerr << "Failed to write SATFC01 cache: " << output_path << '\n';
            return 6;
        }
        ++processed;
        if (processed % 100 == 0)
            std::cout << "SuperPoint caches " << processed << " tiles\n" << std::flush;
    }

    if (processed == 0)
    {
        std::cerr << "No tiles found in index.yaml.\n";
        return 4;
    }
    std::cout << "Built " << processed << " SuperPoint SATFC01 caches.\n";
    return 0;
}
