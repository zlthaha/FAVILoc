#pragma once

#include "loose_vpr_matcher/loose_vpr_matcher_core.h"

#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vpr_loose_msgs/msg/loose_vpr_measurement.hpp>
#include <vpr_loose_msgs/msg/loose_vpr_query.hpp>
#include <vpr_loose_msgs/msg/loose_vpr_retrieval.hpp>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>

namespace loose_vpr_matcher
{

class LooseVprMatcher
{
public:
    explicit LooseVprMatcher(const rclcpp::Node::SharedPtr& node);
    ~LooseVprMatcher();

private:
    struct Configuration
    {
        MatcherConfig matcher;
        std::string query_topic = "/loose_vpr/query";
        std::string retrieval_topic = "/loose_vpr/retrieval";
        std::string extrinsic_topic = "/vins_estimator/extrinsic";
        std::string measurement_topic = "/loose_vpr/measurement";
        std::string visualization_topic = "/loose_vpr/visualization/vpr_match";
        bool publish_visualization = true;
        int visualization_height = 480;
        size_t visualization_cache_size = 8;
    };

    // Configuration and ROS interface setup.
    void loadConfiguration();
    void validateConfiguration() const;
    void initializeRosInterfaces();

    // ROS callbacks forward associated inputs to the asynchronous matcher core
    // and publish completed measurements without running GPU work inline.
    void loadVisualizationIndex(const std::string& index_path);
    void queryCallback(const vpr_loose_msgs::msg::LooseVprQuery::ConstSharedPtr& query);
    void retrievalCallback(const vpr_loose_msgs::msg::LooseVprRetrieval::ConstSharedPtr& retrieval);
    void extrinsicCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& extrinsic);
    void drainCompleted();
    void publishVisualization(const vpr_loose_msgs::msg::LooseVprMeasurement& measurement);

    rclcpp::Node::SharedPtr node_;
    std::unique_ptr<LooseVprMatcherCore> core_;
    rclcpp::Subscription<vpr_loose_msgs::msg::LooseVprQuery>::SharedPtr query_sub_;
    rclcpp::Subscription<vpr_loose_msgs::msg::LooseVprRetrieval>::SharedPtr retrieval_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr extrinsic_sub_;
    rclcpp::Publisher<vpr_loose_msgs::msg::LooseVprMeasurement>::SharedPtr publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr combined_image_publisher_;
    rclcpp::TimerBase::SharedPtr drain_timer_;
    Configuration config_;
    std::unordered_map<std::string, vpr_loose_msgs::msg::LooseVprQuery::ConstSharedPtr> visualization_queries_;
    std::deque<std::string> visualization_order_;
    std::unordered_map<std::string, std::string> satellite_images_;
    std::string current_visualization_tile_id_;
    cv::Mat current_visualization_image_;
};

}  // namespace loose_vpr_matcher
