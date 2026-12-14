#pragma once

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Bool.h>
#include <vpr_loose_msgs/LooseVprMeasurement.h>
#include <vpr_loose_msgs/LooseVprQuery.h>

#include "loose_vpr_query/query_image_preprocessor.h"

#include <Eigen/Geometry>

#include <opencv2/core.hpp>

#include <cstdint>
#include <deque>
#include <fstream>
#include <mutex>
#include <memory>
#include <string>

namespace loose_vpr_query
{

class LooseVprQuery
{
public:
    explicit LooseVprQuery(const ros::NodeHandle& private_nh);
    ~LooseVprQuery();

private:
    struct Configuration
    {
        std::string image_topic = "/frontend_image";
        std::string vio_odom_topic = "/vins_estimator/odometry";
        std::string extrinsic_topic = "/vins_estimator/extrinsic";
        std::string restart_topic = "/vins_estimator/restart";
        std::string query_topic = "/loose_vpr/query";
        std::string yaw_feedback_topic = "/loose_vpr/measurement";
        std::string preprocessing_diagnostics_file;
        std::string nadir_tilt_source = "vio";
        std::string imu_orientation_topic = "/imu/data";
        std::string imu_orientation_frame;
        double imu_orientation_max_gap_sec = 0.05;
        bool input_image_is_rectified = false;
        int gsd_downsample_factor = 1;
        bool yaw_prior_valid = false;
        double yaw_prior_deg = 0.0;
        double yaw_delta_sign = 1.0;
        double query_min_interval_sec = 1.0;
        double odom_history_sec = 5.0;
        double image_history_sec = 5.0;
        int image_queue_size = 60;
    };

    struct YawState
    {
        bool initialized = false;
        double reference_rotation_deg = 0.0;
        double reference_camera_yaw_deg = 0.0;
        uint8_t rotation_source =
            vpr_loose_msgs::LooseVprQuery::ROTATION_SOURCE_NONE;
    };

    struct OdomSample
    {
        ros::Time stamp;
        Eigen::Quaterniond orientation_vb;
    };

    struct ExtrinsicSample
    {
        ros::Time stamp;
        Eigen::Quaterniond orientation_bc;
    };

    struct PublishedQueryState
    {
        uint32_t epoch;
        uint64_t query_id;
        double camera_yaw_deg;
    };

    struct ExactQueryState
    {
        Eigen::Quaterniond orientation_vb;
        Eigen::Quaterniond orientation_vc;
        Eigen::Quaterniond rectification_orientation_vc;
        Eigen::Quaterniond reference_orientation_body = Eigen::Quaterniond::Identity();
        double imu_bracket_sec = 0.0;
        double gravity_difference_deg = 0.0;
        double camera_yaw_deg;
    };

    struct QueryPreprocessingDiagnostics
    {
        int input_width = 0;
        int input_height = 0;
        int output_width = 0;
        int output_height = 0;
        double valid_mask_ratio = 0.0;
        double image_conversion_ms = 0.0;
        double input_resize_ms = 0.0;
        double composite_map_ms = 0.0;
        double composite_remap_ms = 0.0;
        double total_ms = 0.0;
        ExactQueryState state;
    };

    // Configuration and ROS interface setup.
    void loadConfiguration();
    void loadCameraCalibration(const cv::FileStorage& vins_config);
    void validateConfiguration() const;
    void initializeDiagnostics();
    void initializeRosInterfaces();

    // Validate inputs, update synchronized state, and try Query publication.
    void restartCallback(const std_msgs::BoolConstPtr& restart);
    void imageCallback(const sensor_msgs::ImageConstPtr& image);
    void odometryCallback(const nav_msgs::OdometryConstPtr& odometry);
    void extrinsicCallback(const nav_msgs::OdometryConstPtr& extrinsic);
    void imuOrientationCallback(const sensor_msgs::ImuConstPtr& imu);
    void yawFeedbackCallback(
        const vpr_loose_msgs::LooseVprMeasurementConstPtr& measurement);

    // Locked methods require mutex_ to be held by the caller.
    void resetEpochLocked(const char* reason);
    void pruneHistoryLocked(const ros::Time& latest_stamp);
    bool findExactQueryStateLocked(
        const ros::Time& image_stamp,
        ExactQueryState* state) const;
    bool findPublishableQueryLocked(
        sensor_msgs::ImageConstPtr* image,
        ExactQueryState* state) const;

    // North-up propagation and query construction.
    void initializeYawFromPriorLocked(double camera_yaw_deg);
    double northRotationDegLocked(double camera_yaw_deg) const;
    bool populateProcessedImage(
        const sensor_msgs::ImageConstPtr& image,
        const ExactQueryState& state,
        bool north_rotation_valid,
        double north_rotation_deg,
        vpr_loose_msgs::LooseVprQuery* query,
        QueryPreprocessingDiagnostics* diagnostics,
        std::string* error) const;
    void finalizeQueryLocked(
        const sensor_msgs::ImageConstPtr& image,
        const ExactQueryState& state,
        bool north_rotation_valid,
        double north_rotation_deg,
        uint8_t north_rotation_source,
        vpr_loose_msgs::LooseVprQuery* query);
    void recordPublishedQueryLocked(
        const vpr_loose_msgs::LooseVprQuery& query,
        double camera_yaw_deg);
    void recordPreprocessingDiagnostics(
        const vpr_loose_msgs::LooseVprQuery& query,
        const QueryPreprocessingDiagnostics& diagnostics);
    void publishReadyQuery();

    ros::NodeHandle private_nh_;
    ros::Subscriber image_subscriber_;
    ros::Subscriber odometry_subscriber_;
    ros::Subscriber extrinsic_subscriber_;
    ros::Subscriber imu_orientation_subscriber_;
    ros::Subscriber yaw_feedback_subscriber_;
    ros::Subscriber restart_subscriber_;
    ros::Publisher query_publisher_;

    std::mutex mutex_;
    std::deque<OdomSample> odometry_history_;
    std::deque<ExtrinsicSample> extrinsic_history_;
    std::deque<OdomSample> imu_orientation_history_;
    std::string imu_orientation_frame_;
    std::deque<sensor_msgs::ImageConstPtr> image_history_;
    std::deque<PublishedQueryState> published_query_states_;
    sensor_msgs::CameraInfo camera_info_template_;
    std::unique_ptr<QueryImagePreprocessor> image_preprocessor_;
    std::ofstream preprocessing_diagnostics_stream_;
    size_t preprocessing_diagnostics_pending_rows_ = 0;
    Configuration config_;
    YawState yaw_state_;
    ros::Time last_image_stamp_;
    ros::Time last_published_image_stamp_;
    uint32_t vio_epoch_ = 1;
    uint64_t query_id_ = 0;

    std::string vins_frame_;
};

}  // namespace loose_vpr_query
