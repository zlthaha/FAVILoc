#include "loose_vpr_matcher/satellite_georeference.h"

#include "loose_vpr_common/planar_math.h"

#include <gdal_version.h>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <sstream>

namespace loose_vpr_matcher
{
namespace
{
constexpr double kWgs84SemiMajorAxisM = 6378137.0;
constexpr double kWgs84EccentricitySquared = 6.6943799901413165e-3;

bool readString(const cv::FileNode& node, const std::string& key, std::string* value)
{
    const cv::FileNode field = node[key];
    if (field.empty()) return false;
    field >> *value;
    return !value->empty();
}

bool readDouble(const cv::FileNode& node, const std::string& key, double* value)
{
    const cv::FileNode field = node[key];
    if (field.empty()) return false;
    *value = static_cast<double>(field);
    return std::isfinite(*value);
}

bool readInt(const cv::FileNode& node, const std::string& key, int* value)
{
    const cv::FileNode field = node[key];
    if (field.empty()) return false;
    *value = static_cast<int>(field);
    return *value > 0;
}

std::string normalizedCrs(std::string crs)
{
    crs.erase(std::remove_if(crs.begin(), crs.end(),
                             [](unsigned char c) {
                                 return std::isspace(c) || c == '_' || c == '-';
                             }),
              crs.end());
    std::transform(crs.begin(), crs.end(), crs.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return crs;
}

}  // namespace

SatelliteGeoreference::~SatelliteGeoreference()
{
    clearTransform();
}

void SatelliteGeoreference::clearTransform()
{
    if (to_wgs84_ != nullptr)
    {
        OCTDestroyCoordinateTransformation(to_wgs84_);
        to_wgs84_ = nullptr;
    }
}

bool SatelliteGeoreference::isWGS84Like(const std::string& crs)
{
    const std::string value = normalizedCrs(crs);
    return value == "epsg:4326" || value == "epsg4326" || value == "wgs84" ||
           value == "epsg:4490" || value == "epsg4490" || value == "cgcs2000";
}

bool SatelliteGeoreference::load(const std::string& metadata_path, std::string* error)
{
    clearTransform();
    tiles_.clear();
    source_crs_.clear();
    source_is_wgs84_like_ = false;

    cv::FileStorage fs(metadata_path, cv::FileStorage::READ);
    if (!fs.isOpened())
    {
        if (error) *error = "failed to open satellite metadata: " + metadata_path;
        return false;
    }
    if (!readString(fs.root(), "crs", &source_crs_))
    {
        int epsg = 0;
        const cv::FileNode epsg_node = fs["epsg"];
        if (epsg_node.empty())
        {
            if (error) *error = "satellite metadata has no root crs or epsg: " + metadata_path;
            return false;
        }
        epsg = static_cast<int>(epsg_node);
        if (epsg <= 0)
        {
            if (error) *error = "satellite metadata has invalid epsg: " + metadata_path;
            return false;
        }
        source_crs_ = "EPSG:" + std::to_string(epsg);
    }

    const cv::FileNode tile_nodes = fs["tiles"];
    if (tile_nodes.empty() || tile_nodes.type() != cv::FileNode::SEQ)
    {
        if (error) *error = "satellite metadata has no tiles sequence: " + metadata_path;
        return false;
    }

    for (auto it = tile_nodes.begin(); it != tile_nodes.end(); ++it)
    {
        TileAffine affine;
        std::string tile_id;
        if (!readString(*it, "tile_id", &tile_id) ||
            !readInt(*it, "width", &affine.width) ||
            !readInt(*it, "height", &affine.height) ||
            !readDouble(*it, "top_left_x", &affine.top_left_x) ||
            !readDouble(*it, "top_left_y", &affine.top_left_y) ||
            !readDouble(*it, "resolution_x", &affine.resolution_x) ||
            !readDouble(*it, "resolution_y", &affine.resolution_y) ||
            !readDouble(*it, "rotation_x", &affine.rotation_x) ||
            !readDouble(*it, "rotation_y", &affine.rotation_y))
        {
            if (error) *error = "satellite metadata contains an incomplete tile affine";
            tiles_.clear();
            return false;
        }
        const double determinant = affine.resolution_x * affine.resolution_y -
                                   affine.rotation_x * affine.rotation_y;
        if (std::abs(determinant) < 1e-18)
        {
            if (error) *error = "satellite metadata has a singular affine for tile: " + tile_id;
            tiles_.clear();
            return false;
        }
        if (!tiles_.emplace(tile_id, affine).second)
        {
            if (error) *error = "satellite metadata has duplicate tile_id: " + tile_id;
            tiles_.clear();
            return false;
        }
    }
    if (tiles_.empty())
    {
        if (error) *error = "satellite metadata contains no valid tiles: " + metadata_path;
        return false;
    }

    source_is_wgs84_like_ = isWGS84Like(source_crs_);
    if (source_is_wgs84_like_) return true;

    OGRSpatialReference source_srs;
    OGRSpatialReference wgs84_srs;
    if (source_srs.SetFromUserInput(source_crs_.c_str()) != OGRERR_NONE ||
        wgs84_srs.SetWellKnownGeogCS("WGS84") != OGRERR_NONE)
    {
        if (error) *error = "failed to parse metadata CRS or WGS84: " + source_crs_;
        tiles_.clear();
        return false;
    }
#if GDAL_VERSION_MAJOR >= 3
    source_srs.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
    wgs84_srs.SetAxisMappingStrategy(OAMS_TRADITIONAL_GIS_ORDER);
#endif
    to_wgs84_ = OGRCreateCoordinateTransformation(&source_srs, &wgs84_srs);
    if (to_wgs84_ == nullptr)
    {
        if (error) *error = "failed to create metadata CRS to WGS84 transform: " + source_crs_;
        tiles_.clear();
        return false;
    }
    return true;
}

bool SatelliteGeoreference::validateTile(const std::string& tile_id, int width, int height,
                                         std::string* error) const
{
    const auto it = tiles_.find(tile_id);
    if (it == tiles_.end())
    {
        if (error) *error = "cache tile is absent from satellite metadata: " + tile_id;
        return false;
    }
    if (it->second.width != width || it->second.height != height)
    {
        if (error)
        {
            std::ostringstream stream;
            stream << "satellite metadata/cache dimension mismatch for " << tile_id
                   << ": metadata=" << it->second.width << "x" << it->second.height
                   << ", cache=" << width << "x" << height;
            *error = stream.str();
        }
        return false;
    }
    return true;
}

bool SatelliteGeoreference::sourceToWGS84(double source_x, double source_y,
                                          double* longitude_deg, double* latitude_deg) const
{
    if (source_is_wgs84_like_)
    {
        *longitude_deg = source_x;
        *latitude_deg = source_y;
        return std::isfinite(*longitude_deg) && std::isfinite(*latitude_deg);
    }
    if (to_wgs84_ == nullptr) return false;
    double x = source_x;
    double y = source_y;
    double z = 0.0;
    if (!to_wgs84_->Transform(1, &x, &y, &z)) return false;
    *longitude_deg = x;
    *latitude_deg = y;
    return std::isfinite(*longitude_deg) && std::isfinite(*latitude_deg);
}

bool SatelliteGeoreference::pixelToWGS84(const std::string& tile_id, double pixel_x, double pixel_y,
                                         double* longitude_deg, double* latitude_deg) const
{
    if (longitude_deg == nullptr || latitude_deg == nullptr ||
        !std::isfinite(pixel_x) || !std::isfinite(pixel_y)) return false;
    const auto it = tiles_.find(tile_id);
    if (it == tiles_.end()) return false;
    const TileAffine& affine = it->second;
    const double source_x = affine.top_left_x + affine.resolution_x * pixel_x +
                            affine.rotation_x * pixel_y;
    const double source_y = affine.top_left_y + affine.rotation_y * pixel_x +
                            affine.resolution_y * pixel_y;
    return sourceToWGS84(source_x, source_y, longitude_deg, latitude_deg);
}

bool SatelliteGeoreference::pixelToLocalEnuJacobian(
    const std::string& tile_id, double pixel_x, double pixel_y,
    cv::Matx22d* jacobian) const
{
    if (jacobian == nullptr) return false;
    double lon = 0.0, lat = 0.0;
    double x_lon = 0.0, x_lat = 0.0;
    double y_lon = 0.0, y_lat = 0.0;
    if (!pixelToWGS84(tile_id, pixel_x, pixel_y, &lon, &lat) ||
        !pixelToWGS84(tile_id, pixel_x + 1.0, pixel_y, &x_lon, &x_lat) ||
        !pixelToWGS84(tile_id, pixel_x, pixel_y + 1.0, &y_lon, &y_lat))
        return false;

    const double latitude_rad = loose_vpr_common::degreesToRadians(lat);
    const double sin_latitude = std::sin(latitude_rad);
    const double curvature = std::sqrt(
        1.0 - kWgs84EccentricitySquared * sin_latitude * sin_latitude);
    if (!std::isfinite(curvature) || curvature <= 0.0) return false;
    const double prime_vertical_radius_m = kWgs84SemiMajorAxisM / curvature;
    const double meridional_radius_m =
        kWgs84SemiMajorAxisM * (1.0 - kWgs84EccentricitySquared) /
        (curvature * curvature * curvature);

    const auto local_delta = [lon, lat, latitude_rad, prime_vertical_radius_m,
                              meridional_radius_m](double other_lon,
                                                   double other_lat) {
        const double delta_lon = loose_vpr_common::degreesToRadians(
            std::remainder(other_lon - lon, 360.0));
        const double delta_lat = loose_vpr_common::degreesToRadians(other_lat - lat);
        return cv::Vec2d(
            prime_vertical_radius_m * std::cos(latitude_rad) * delta_lon,
            meridional_radius_m * delta_lat);
    };
    const cv::Vec2d x_delta = local_delta(x_lon, x_lat);
    const cv::Vec2d y_delta = local_delta(y_lon, y_lat);
    *jacobian = cv::Matx22d(
        x_delta[0], y_delta[0],
        x_delta[1], y_delta[1]);
    for (const double value : jacobian->val)
        if (!std::isfinite(value)) return false;
    return std::abs(cv::determinant(*jacobian)) > 1e-12;
}

bool SatelliteGeoreference::metresPerPixel(const std::string& tile_id, double pixel_x, double pixel_y,
                                           double* metres_per_pixel) const
{
    if (metres_per_pixel == nullptr) return false;
    cv::Matx22d jacobian;
    if (!pixelToLocalEnuJacobian(tile_id, pixel_x, pixel_y, &jacobian)) return false;
    const double horizontal = cv::norm(cv::Vec2d(jacobian(0, 0), jacobian(1, 0)));
    const double vertical = cv::norm(cv::Vec2d(jacobian(0, 1), jacobian(1, 1)));
    *metres_per_pixel = 0.5 * (horizontal + vertical);
    return std::isfinite(*metres_per_pixel) && *metres_per_pixel > 0.0;
}

}  // namespace loose_vpr_matcher
