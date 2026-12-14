#pragma once

#include "loose_vpr_matcher/loose_vpr_matcher_core.h"

#include <nav_msgs/Odometry.h>
#include <opencv2/core.hpp>
#include <ros/ros.h>
#include <vpr_loose_msgs/LooseVprMeasurement.h>
#include <vpr_loose_msgs/LooseVprQuery.h>
#include <vpr_loose_msgs/LooseVprRetrieval.h>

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
    explicit LooseVprMatcher(const ros::NodeHandle& nh);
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
    void queryCallback(const vpr_loose_msgs::LooseVprQueryConstPtr& query);
    void retrievalCallback(const vpr_loose_msgs::LooseVprRetrievalConstPtr& retrieval);
    void extrinsicCallback(const nav_msgs::OdometryConstPtr& extrinsic);
    void drainCompleted(const ros::TimerEvent&);
    void publishVisualization(const vpr_loose_msgs::LooseVprMeasurement& measurement);

    ros::NodeHandle nh_;
    std::unique_ptr<LooseVprMatcherCore> core_;
    ros::Subscriber query_sub_;
    ros::Subscriber retrieval_sub_;
    ros::Subscriber extrinsic_sub_;
    ros::Publisher publisher_;
    ros::Publisher combined_image_publisher_;
    ros::Timer drain_timer_;
    Configuration config_;
    std::unordered_map<std::string, vpr_loose_msgs::LooseVprQueryConstPtr> visualization_queries_;
    std::deque<std::string> visualization_order_;
    std::unordered_map<std::string, std::string> satellite_images_;
    std::string current_visualization_tile_id_;
    cv::Mat current_visualization_image_;
};

}  // namespace loose_vpr_matcher
