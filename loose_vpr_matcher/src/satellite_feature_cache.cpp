#include "loose_vpr_matcher/satellite_feature_cache.h"

#include <opencv2/core.hpp>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <sstream>

namespace loose_vpr_matcher
{
namespace
{
struct FileHeader
{
    char magic[8];
    uint32_t version;
    uint32_t width;
    uint32_t height;
    uint32_t feature_dim;
    uint32_t num_features;
    double center_lon;
    double center_lat;
    double side_length_m;
};
static_assert(sizeof(FileHeader) == 56, "SATFC01 header ABI must match VINS-Fusion");

bool readExact(std::ifstream& stream, void* data, std::streamsize size)
{
    stream.read(static_cast<char*>(data), size);
    return stream.good();
}

}  // namespace

SatelliteFeatureCache::SatelliteFeatureCache(size_t max_loaded_tiles)
    : max_loaded_tiles_(std::max<size_t>(1, max_loaded_tiles)) {}

std::string SatelliteFeatureCache::parentDir(const std::string& path)
{
    const size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? "." : path.substr(0, slash);
}

std::string SatelliteFeatureCache::resolvePath(const std::string& base, const std::string& path)
{
    if (path.empty() || path.front() == '/') return path;
    return base + "/" + path;
}

bool SatelliteFeatureCache::loadIndex(const std::string& index_path, std::string* error)
{
    cv::FileStorage fs(index_path, cv::FileStorage::READ);
    if (!fs.isOpened())
    {
        if (error) *error = "failed to open cache index: " + index_path;
        return false;
    }
    const cv::FileNode tiles = fs["tiles"];
    if (tiles.empty() || tiles.type() != cv::FileNode::SEQ)
    {
        if (error) *error = "cache index has no tiles sequence";
        return false;
    }

    std::unordered_map<std::string, TileInfo> next;
    const std::string base = parentDir(index_path);
    for (auto it = tiles.begin(); it != tiles.end(); ++it)
    {
        TileInfo info;
        (*it)["tile_id"] >> info.tile_id;
        (*it)["file"] >> info.cache_file;
        (*it)["width"] >> info.width;
        (*it)["height"] >> info.height;
        (*it)["center_lon"] >> info.center_lon_deg;
        (*it)["center_lat"] >> info.center_lat_deg;
        (*it)["side_length_m"] >> info.side_length_m;
        if (info.tile_id.empty() || info.cache_file.empty()) continue;
        info.cache_file = resolvePath(base, info.cache_file);
        next[info.tile_id] = info;
    }
    if (next.empty())
    {
        if (error) *error = "cache index contains no usable tile entries";
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    index_.swap(next);
    loaded_.clear();
    lru_.clear();
    return true;
}

bool SatelliteFeatureCache::hasTile(const std::string& tile_id) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return index_.find(tile_id) != index_.end();
}

bool SatelliteFeatureCache::getTileDimensions(const std::string& tile_id, int* width, int* height) const
{
    if (width == nullptr || height == nullptr) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = index_.find(tile_id);
    if (it == index_.end()) return false;
    *width = it->second.width;
    *height = it->second.height;
    return *width > 0 && *height > 0;
}

std::vector<std::string> SatelliteFeatureCache::tileIds() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> ids;
    ids.reserve(index_.size());
    for (const auto& entry : index_) ids.push_back(entry.first);
    return ids;
}

size_t SatelliteFeatureCache::tileCount() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return index_.size();
}

std::shared_ptr<const SatelliteTile> SatelliteFeatureCache::loadTile(
    const std::string& tile_id, std::string* error, bool* cache_hit)
{
    if (cache_hit) *cache_hit = false;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto info_it = index_.find(tile_id);
    if (info_it == index_.end())
    {
        if (error) *error = "tile_id is absent from cache index: " + tile_id;
        return nullptr;
    }
    const auto cached = loaded_.find(tile_id);
    if (cached != loaded_.end())
    {
        lru_.erase(cached->second.position);
        lru_.push_front(tile_id);
        cached->second.position = lru_.begin();
        if (cache_hit) *cache_hit = true;
        return cached->second.tile;
    }

    std::shared_ptr<SatelliteTile> tile(new SatelliteTile());
    if (!readTile(info_it->second, tile.get(), error)) return nullptr;
    lru_.push_front(tile_id);
    loaded_[tile_id] = {tile, lru_.begin()};
    while (loaded_.size() > max_loaded_tiles_)
    {
        const std::string evicted = lru_.back();
        lru_.pop_back();
        loaded_.erase(evicted);
    }
    return tile;
}

bool SatelliteFeatureCache::readTile(const TileInfo& info, SatelliteTile* tile, std::string* error) const
{
    std::ifstream input(info.cache_file, std::ios::binary);
    if (!input.is_open())
    {
        if (error) *error = "failed to open .sfc: " + info.cache_file;
        return false;
    }
    FileHeader header{};
    if (!readExact(input, &header, sizeof(header)) ||
        std::memcmp(header.magic, "SATFC01\0", 8) != 0 || header.version != 1 || header.feature_dim != 256)
    {
        if (error) *error = "invalid SATFC01 header: " + info.cache_file;
        return false;
    }
    tile->tile_id = info.tile_id;
    tile->width = static_cast<int>(header.width);
    tile->height = static_cast<int>(header.height);
    tile->center_lon_deg = header.center_lon;
    tile->center_lat_deg = header.center_lat;
    tile->side_length_m = header.side_length_m;
    const int count = static_cast<int>(header.num_features);
    tile->features.resize(259, count);
    tile->llh.resize(count);
    tile->llh_valid.resize(count, 0);
    for (int i = 0; i < count; ++i)
    {
        float score = 0.0F, x = 0.0F, y = 0.0F;
        float descriptor[256];
        double lon = 0.0, lat = 0.0, alt = 0.0;
        uint8_t valid = 0;
        if (!readExact(input, &score, sizeof(score)) || !readExact(input, &x, sizeof(x)) ||
            !readExact(input, &y, sizeof(y)) || !readExact(input, descriptor, sizeof(descriptor)) ||
            !readExact(input, &lon, sizeof(lon)) || !readExact(input, &lat, sizeof(lat)) ||
            !readExact(input, &alt, sizeof(alt)) || !readExact(input, &valid, sizeof(valid)))
        {
            if (error) *error = "truncated .sfc record: " + info.cache_file;
            return false;
        }
        tile->features(0, i) = score;
        tile->features(1, i) = x;
        tile->features(2, i) = y;
        for (int j = 0; j < 256; ++j) tile->features(3 + j, i) = descriptor[j];
        tile->llh[i] = Eigen::Vector3d(lon, lat, alt);
        tile->llh_valid[i] = valid ? 1 : 0;
    }
    return true;
}

}  // namespace loose_vpr_matcher
