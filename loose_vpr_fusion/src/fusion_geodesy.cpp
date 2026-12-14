#include "loose_vpr_fusion/fusion_geodesy.h"

#include "loose_vpr_fusion/fusion_types.h"

#include "loose_vpr_common/planar_math.h"

#include <Geocentric.hpp>
#include <LocalCartesian.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include "loose_vpr_fusion/ros2_logging.h"

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace loose_vpr_fusion
{

struct FusionGeodesy::Impl
{
    GeographicLib::Geocentric earth = GeographicLib::Geocentric::WGS84();
    GeographicLib::LocalCartesian converter;
    nav_msgs::msg::Path ground_truth_path;
    bool initialized = false;
    bool origin_from_ground_truth = false;
};

FusionGeodesy::FusionGeodesy() : impl_(new Impl()) {}

FusionGeodesy::~FusionGeodesy() = default;

void FusionGeodesy::initialize(FusionGeodesyConfig* config,
                               const std::string& map_frame)
{
    if (!config) throw std::invalid_argument("fusion geodesy config is null");

    std::vector<RawGroundTruthPose> raw_poses;
    if (!config->ground_truth_file.empty())
    {
        std::ifstream stream(config->ground_truth_file);
        if (!stream.is_open())
        {
            FUSION_WARN("[LooseVprFusion] cannot open GT file '%s'; using configured ENU origin",
                     config->ground_truth_file.c_str());
        }
        else
        {
            std::string line;
            size_t line_number = 0;
            while (std::getline(stream, line))
            {
                ++line_number;
                if (!line.empty() && line.back() == '\r') line.pop_back();
                const size_t first = line.find_first_not_of(" \t");
                if (first == std::string::npos || line[first] == '#') continue;

                std::istringstream parser(line);
                double timestamp = 0.0;
                Eigen::Vector3d position;
                double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
                if (!(parser >> timestamp >> position.x() >> position.y() >> position.z() >>
                      qx >> qy >> qz >> qw))
                {
                    FUSION_WARN_THROTTLE(2.0,
                                      "[LooseVprFusion] skip malformed GT line %zu",
                                      line_number);
                    continue;
                }

                Eigen::Quaterniond orientation(qw, qx, qy, qz);
                if (!std::isfinite(timestamp) || !position.allFinite() ||
                    !orientation.coeffs().allFinite() || orientation.norm() < 0.5 ||
                    position.norm() < 1.0e6)
                {
                    FUSION_WARN_THROTTLE(2.0,
                                      "[LooseVprFusion] skip invalid ECEF-TUM GT line %zu",
                                      line_number);
                    continue;
                }
                orientation.normalize();
                raw_poses.push_back({fusionTimeFromSeconds(timestamp), position, orientation});
            }
        }
    }

    if (!raw_poses.empty())
    {
        double first_latitude = 0.0;
        double first_longitude = 0.0;
        double first_altitude = 0.0;
        impl_->earth.Reverse(raw_poses.front().position_ecef.x(),
                             raw_poses.front().position_ecef.y(),
                             raw_poses.front().position_ecef.z(),
                             first_latitude, first_longitude, first_altitude);
        if (std::isfinite(first_latitude) && std::isfinite(first_longitude) &&
            std::isfinite(first_altitude))
        {
            config->origin_latitude_deg = first_latitude;
            config->origin_longitude_deg = first_longitude;
            config->origin_altitude_m = first_altitude;
            impl_->origin_from_ground_truth = true;
        }
    }

    impl_->converter.Reset(config->origin_latitude_deg,
                           config->origin_longitude_deg,
                           config->origin_altitude_m);
    impl_->initialized = true;
    impl_->ground_truth_path = nav_msgs::msg::Path();
    impl_->ground_truth_path.header.frame_id = map_frame;
    if (raw_poses.empty()) return;

    const double latitude_rad =
        loose_vpr_common::degreesToRadians(config->origin_latitude_deg);
    const double longitude_rad =
        loose_vpr_common::degreesToRadians(config->origin_longitude_deg);
    Eigen::Matrix3d rotation_ecef_enu;
    rotation_ecef_enu <<
        -std::sin(longitude_rad), -std::sin(latitude_rad) * std::cos(longitude_rad),
         std::cos(latitude_rad) * std::cos(longitude_rad),
         std::cos(longitude_rad), -std::sin(latitude_rad) * std::sin(longitude_rad),
         std::cos(latitude_rad) * std::sin(longitude_rad),
         0.0, std::cos(latitude_rad), std::sin(latitude_rad);
    const Eigen::Matrix3d rotation_enu_ecef = rotation_ecef_enu.transpose();

    for (const RawGroundTruthPose& raw : raw_poses)
    {
        double latitude = 0.0;
        double longitude = 0.0;
        double altitude = 0.0;
        impl_->earth.Reverse(raw.position_ecef.x(), raw.position_ecef.y(),
                             raw.position_ecef.z(), latitude, longitude, altitude);
        double east = 0.0;
        double north = 0.0;
        double up = 0.0;
        impl_->converter.Forward(latitude, longitude, altitude, east, north, up);
        Eigen::Quaterniond orientation_enu_body(
            rotation_enu_ecef * raw.orientation_ecef_body.toRotationMatrix());
        orientation_enu_body.normalize();

        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = raw.stamp;
        pose.header.frame_id = map_frame;
        pose.pose.position.x = east;
        pose.pose.position.y = north;
        pose.pose.position.z = up;
        pose.pose.orientation.x = orientation_enu_body.x();
        pose.pose.orientation.y = orientation_enu_body.y();
        pose.pose.orientation.z = orientation_enu_body.z();
        pose.pose.orientation.w = orientation_enu_body.w();
        impl_->ground_truth_path.poses.push_back(pose);
    }
    impl_->ground_truth_path.header.stamp =
        impl_->ground_truth_path.poses.back().header.stamp;
    FUSION_INFO("[LooseVprFusion] loaded %zu ECEF-TUM GT poses; GT first pose defines ENU origin",
             impl_->ground_truth_path.poses.size());
}

bool FusionGeodesy::originFromGroundTruth() const
{
    return impl_->origin_from_ground_truth;
}

const nav_msgs::msg::Path& FusionGeodesy::groundTruthPath() const
{
    return impl_->ground_truth_path;
}

void FusionGeodesy::forward(double latitude_deg, double longitude_deg,
                            double altitude_m, double* east_m, double* north_m,
                            double* up_m,
                            std::vector<double>* tangent_rotation) const
{
    if (!impl_->initialized)
        throw std::runtime_error("fusion geodesy is not initialized");
    if (!east_m || !north_m || !up_m)
        throw std::invalid_argument("fusion geodesy output is null");

    if (tangent_rotation)
    {
        tangent_rotation->assign(9, 0.0);
        impl_->converter.Forward(latitude_deg, longitude_deg, altitude_m,
                                 *east_m, *north_m, *up_m,
                                 *tangent_rotation);
    }
    else
    {
        impl_->converter.Forward(latitude_deg, longitude_deg, altitude_m,
                                 *east_m, *north_m, *up_m);
    }
}

}  // namespace loose_vpr_fusion
