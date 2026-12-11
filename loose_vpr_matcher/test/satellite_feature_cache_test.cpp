#include "loose_vpr_matcher/satellite_feature_cache.h"

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>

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
static_assert(sizeof(FileHeader) == 56, "test cache header must match SATFC01");

void writeEmptyTile(const std::string& path, double longitude)
{
    FileHeader header{};
    std::memcpy(header.magic, "SATFC01\0", 8);
    header.version = 1;
    header.width = 1024;
    header.height = 1024;
    header.feature_dim = 256;
    header.num_features = 0;
    header.center_lon = longitude;
    header.center_lat = 34.0;
    header.side_length_m = 120.0;
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(output.is_open());
    output.write(reinterpret_cast<const char*>(&header), sizeof(header));
    ASSERT_TRUE(output.good());
}

TEST(SatelliteFeatureCache, ReportsLruHitsAndEvictions)
{
    const std::string index_path = "/tmp/loose_vpr_matcher_cache_test.yaml";
    const std::string tile_a_path = "/tmp/loose_vpr_matcher_cache_a.sfc";
    const std::string tile_b_path = "/tmp/loose_vpr_matcher_cache_b.sfc";
    writeEmptyTile(tile_a_path, 108.0);
    writeEmptyTile(tile_b_path, 108.1);

    cv::FileStorage storage(index_path, cv::FileStorage::WRITE);
    ASSERT_TRUE(storage.isOpened());
    storage << "tiles" << "[";
    storage << "{" << "tile_id" << "tile_a" << "file" << tile_a_path
            << "width" << 1024 << "height" << 1024 << "}";
    storage << "{" << "tile_id" << "tile_b" << "file" << tile_b_path
            << "width" << 1024 << "height" << 1024 << "}";
    storage << "]";
    storage.release();

    SatelliteFeatureCache cache(1);
    std::string error;
    ASSERT_TRUE(cache.loadIndex(index_path, &error)) << error;

    bool cache_hit = true;
    ASSERT_TRUE(cache.loadTile("tile_a", &error, &cache_hit)) << error;
    EXPECT_FALSE(cache_hit);
    ASSERT_TRUE(cache.loadTile("tile_a", &error, &cache_hit)) << error;
    EXPECT_TRUE(cache_hit);
    ASSERT_TRUE(cache.loadTile("tile_b", &error, &cache_hit)) << error;
    EXPECT_FALSE(cache_hit);
    ASSERT_TRUE(cache.loadTile("tile_a", &error, &cache_hit)) << error;
    EXPECT_FALSE(cache_hit);

    std::remove(index_path.c_str());
    std::remove(tile_a_path.c_str());
    std::remove(tile_b_path.c_str());
}

}  // namespace
}  // namespace loose_vpr_matcher
