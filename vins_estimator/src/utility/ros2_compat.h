#pragma once

#include <cassert>
#include <cstdlib>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/channel_float32.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace std_msgs
{
using Bool = msg::Bool;
using ColorRGBA = msg::ColorRGBA;
using Float32 = msg::Float32;
using Header = msg::Header;
using BoolConstPtr = msg::Bool::ConstSharedPtr;
}

namespace sensor_msgs
{
using ChannelFloat32 = msg::ChannelFloat32;
using Image = msg::Image;
using Imu = msg::Imu;
using ImuConstPtr = msg::Imu::ConstSharedPtr;
using NavSatFix = msg::NavSatFix;
using NavSatFixConstPtr = msg::NavSatFix::ConstSharedPtr;
using NavSatStatus = msg::NavSatStatus;
using PointCloud = msg::PointCloud;
using PointCloudConstPtr = msg::PointCloud::ConstSharedPtr;
}

namespace geometry_msgs
{
using Point = msg::Point;
using Point32 = msg::Point32;
using PointStamped = msg::PointStamped;
using PoseStamped = msg::PoseStamped;
}

namespace nav_msgs
{
using Odometry = msg::Odometry;
using Path = msg::Path;
}

namespace visualization_msgs
{
using Marker = msg::Marker;
using MarkerArray = msg::MarkerArray;
}

inline rclcpp::Logger vinsRosLogger()
{
    return rclcpp::get_logger("vins_estimator");
}

#define ROS_DEBUG(...) RCLCPP_DEBUG(vinsRosLogger(), __VA_ARGS__)
#define ROS_INFO(...) RCLCPP_INFO(vinsRosLogger(), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(vinsRosLogger(), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(vinsRosLogger(), __VA_ARGS__)
#define ROS_DEBUG_STREAM(message) RCLCPP_DEBUG_STREAM(vinsRosLogger(), message)
#define ROS_INFO_STREAM(message) RCLCPP_INFO_STREAM(vinsRosLogger(), message)
#define ROS_WARN_STREAM(message) RCLCPP_WARN_STREAM(vinsRosLogger(), message)
#define ROS_ERROR_STREAM(message) RCLCPP_ERROR_STREAM(vinsRosLogger(), message)
#define ROS_ASSERT(expression) assert(expression)
#define ROS_BREAK() std::abort()

template <typename MessageT>
class RosPublisher
{
public:
    using SharedPtr = typename rclcpp::Publisher<MessageT>::SharedPtr;

    RosPublisher& operator=(SharedPtr publisher)
    {
        publisher_ = std::move(publisher);
        return *this;
    }

    explicit operator bool() const { return static_cast<bool>(publisher_); }
    void publish(const MessageT& message) const { publisher_->publish(message); }

private:
    SharedPtr publisher_;
};
