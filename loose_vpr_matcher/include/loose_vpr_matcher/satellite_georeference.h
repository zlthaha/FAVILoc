#pragma once

#include <ogr_spatialref.h>
#include <opencv2/core.hpp>

#include <string>
#include <unordered_map>

namespace loose_vpr_matcher
{

// Immutable per-tile raster georeference loaded from the tile generator's
// metadata.yaml. Coordinates are passed to the affine without a half-pixel
// shift, matching the established .sfc preprocessing convention.
class SatelliteGeoreference
{
public:
    SatelliteGeoreference() = default;
    ~SatelliteGeoreference();

    SatelliteGeoreference(const SatelliteGeoreference&) = delete;
    SatelliteGeoreference& operator=(const SatelliteGeoreference&) = delete;

    bool load(const std::string& metadata_path, std::string* error = nullptr);
    bool validateTile(const std::string& tile_id, int width, int height,
                      std::string* error = nullptr) const;
    bool pixelToWGS84(const std::string& tile_id, double pixel_x, double pixel_y,
                      double* longitude_deg, double* latitude_deg) const;
    // Local-East/North metres produced by one-pixel perturbations in the
    // raster x/y directions, evaluated at the requested pixel.
    bool pixelToLocalEnuJacobian(const std::string& tile_id, double pixel_x,
                                 double pixel_y, cv::Matx22d* jacobian) const;
    bool metresPerPixel(const std::string& tile_id, double pixel_x, double pixel_y,
                        double* metres_per_pixel) const;
    size_t tileCount() const { return tiles_.size(); }

private:
    struct TileAffine
    {
        int width = 0;
        int height = 0;
        double top_left_x = 0.0;
        double top_left_y = 0.0;
        double resolution_x = 0.0;
        double resolution_y = 0.0;
        double rotation_x = 0.0;
        double rotation_y = 0.0;
    };

    bool sourceToWGS84(double source_x, double source_y,
                       double* longitude_deg, double* latitude_deg) const;
    static bool isWGS84Like(const std::string& crs);
    void clearTransform();

    std::unordered_map<std::string, TileAffine> tiles_;
    std::string source_crs_;
    bool source_is_wgs84_like_ = false;
    OGRCoordinateTransformation* to_wgs84_ = nullptr;
};

}  // namespace loose_vpr_matcher
