#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace loose_vpr_matcher
{

using FeatureMatrix = Eigen::Matrix<float, 259, Eigen::Dynamic>;

struct SatelliteTile
{
    std::string tile_id;
    int width = 0;
    int height = 0;
    double center_lon_deg = 0.0;
    double center_lat_deg = 0.0;
    double side_length_m = 0.0;
    FeatureMatrix features;
    std::vector<Eigen::Vector3d> llh;
    std::vector<uint8_t> llh_valid;
};

class SatelliteFeatureCache
{
public:
    explicit SatelliteFeatureCache(size_t max_loaded_tiles = 2);
    bool loadIndex(const std::string& index_path, std::string* error = nullptr);
    bool hasTile(const std::string& tile_id) const;
    bool getTileDimensions(const std::string& tile_id, int* width, int* height) const;
    std::vector<std::string> tileIds() const;
    std::shared_ptr<const SatelliteTile> loadTile(const std::string& tile_id,
                                                  std::string* error = nullptr,
                                                  bool* cache_hit = nullptr);
    size_t tileCount() const;

private:
    struct TileInfo
    {
        std::string tile_id;
        std::string cache_file;
        int width = 0;
        int height = 0;
        double center_lon_deg = 0.0;
        double center_lat_deg = 0.0;
        double side_length_m = 0.0;
    };
    struct LruEntry
    {
        std::shared_ptr<SatelliteTile> tile;
        std::list<std::string>::iterator position;
    };

    bool readTile(const TileInfo& info, SatelliteTile* tile, std::string* error) const;
    static std::string parentDir(const std::string& path);
    static std::string resolvePath(const std::string& base, const std::string& path);

    size_t max_loaded_tiles_;
    mutable std::mutex mutex_;
    std::unordered_map<std::string, TileInfo> index_;
    std::unordered_map<std::string, LruEntry> loaded_;
    std::list<std::string> lru_;
};

}  // namespace loose_vpr_matcher
