#include "loose_vpr_query/loose_vpr_query.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <stdexcept>

namespace loose_vpr_query
{

LooseVprQuery::LooseVprQuery(const ros::NodeHandle& private_nh)
    : private_nh_(private_nh)
{
    // Read the VINS camera configuration and ROS parameters before exposing
    // any subscriptions or publishers.
    loadConfiguration();
    initializeDiagnostics();
    initializeRosInterfaces();

    ROS_INFO("Loose VPR query bridge ready: frontend_image=%s optimized_odom=%s extrinsic=%s restart=%s query=%s; exact timestamps and virtual-nadir output required, yaw_prior=%s %.2fdeg",
             config_.image_topic.c_str(), config_.vio_odom_topic.c_str(), config_.extrinsic_topic.c_str(),
             config_.restart_topic.c_str(),
             config_.query_topic.c_str(),
             config_.yaw_prior_valid ? "enabled" : "disabled",
             config_.yaw_prior_deg);
    ROS_INFO("[LooseVprQuery] virtual-nadir tilt source=%s; VIO attitude metadata and heading retained",
             config_.nadir_tilt_source.c_str());
    ROS_INFO("[LooseVprQuery] raw-image GSD divisor=%d; resize before rectification with scaled intrinsics; network resize unchanged",
             config_.gsd_downsample_factor);
}

LooseVprQuery::~LooseVprQuery()
{
    if (preprocessing_diagnostics_stream_.is_open())
    {
        preprocessing_diagnostics_stream_.flush();
        preprocessing_diagnostics_stream_.close();
    }
}

void LooseVprQuery::loadConfiguration()
{
    std::string vins_config_file;
    if (!private_nh_.getParam("vins_config_file", vins_config_file) || vins_config_file.empty())
        throw std::runtime_error("~vins_config_file is required");

    cv::FileStorage vins_config(vins_config_file, cv::FileStorage::READ);
    if (!vins_config.isOpened())
        throw std::runtime_error("cannot open VINS configuration: " + vins_config_file);

    // Read the camera calibration and projection parameters from the VINS configuration file.
    const std::string default_image_topic = loadCameraCalibration(vins_config);
    vins_config.release();

    private_nh_.param<std::string>("image_topic", config_.image_topic, default_image_topic);
    private_nh_.param<std::string>("vio_odom_topic", config_.vio_odom_topic, "/vins_estimator/odometry");
    private_nh_.param<std::string>("extrinsic_topic", config_.extrinsic_topic, "/vins_estimator/extrinsic");
    private_nh_.param<std::string>("restart_topic", config_.restart_topic, "/vins_estimator/restart");
    private_nh_.param<std::string>("query_topic", config_.query_topic, "/loose_vpr/query");
    private_nh_.param<std::string>("yaw_feedback_topic", config_.yaw_feedback_topic, "/loose_vpr/measurement");
    private_nh_.param<std::string>("preprocessing_diagnostics_file",
                                   config_.preprocessing_diagnostics_file, "");
    private_nh_.param<std::string>("nadir_tilt_source", config_.nadir_tilt_source, "vio");
    private_nh_.param<std::string>("imu_orientation_topic", config_.imu_orientation_topic, "/imu/data");
    private_nh_.param<std::string>("imu_orientation_frame", config_.imu_orientation_frame, "");
    private_nh_.param("imu_orientation_max_gap_sec", config_.imu_orientation_max_gap_sec, 0.05);
    private_nh_.param("input_image_is_rectified", config_.input_image_is_rectified, false);
    private_nh_.param("gsd_downsample_factor", config_.gsd_downsample_factor, 1);
    if (config_.gsd_downsample_factor < 1)
        throw std::runtime_error("~gsd_downsample_factor must be a positive integer");
    private_nh_.param("query_min_interval_sec", config_.query_min_interval_sec, 1.0);
    private_nh_.param("yaw_prior_valid", config_.yaw_prior_valid, false);
    private_nh_.param("yaw_prior_deg", config_.yaw_prior_deg, 0.0);
    private_nh_.param("yaw_delta_sign", config_.yaw_delta_sign, 1.0);
    private_nh_.param("odom_history_sec", config_.odom_history_sec, 5.0);
    private_nh_.param("image_history_sec", config_.image_history_sec, 5.0);
    private_nh_.param("image_queue_size", config_.image_queue_size, 60);

    validateConfiguration();

    QueryImagePreprocessorConfig image_config;
    image_config.input_size = cv::Size(camera_info_template_.width, camera_info_template_.height);
    image_config.camera_matrix = cv::Mat(3, 3, CV_64F);
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            image_config.camera_matrix.at<double>(row, column) =
                camera_info_template_.K[row * 3 + column];
    image_config.distortion = cv::Mat(camera_info_template_.D, true);
    image_config.distortion_model = camera_info_template_.distortion_model;
    image_config.input_is_rectified = config_.input_image_is_rectified;
    image_config.gsd_downsample_factor = config_.gsd_downsample_factor;
    image_preprocessor_.reset(new QueryImagePreprocessor(image_config));
}

void LooseVprQuery::initializeDiagnostics()
{
    if (config_.preprocessing_diagnostics_file.empty()) return;
    preprocessing_diagnostics_stream_.open(
        config_.preprocessing_diagnostics_file, std::ios::out | std::ios::trunc);
    if (!preprocessing_diagnostics_stream_.is_open())
        throw std::runtime_error("failed to open query preprocessing diagnostics file: " +
                                 config_.preprocessing_diagnostics_file);
    preprocessing_diagnostics_stream_
        << "# timestamp\tvio_epoch\tquery_id\tinput_width\tinput_height"
        << "\toutput_width\toutput_height\tvalid_mask_ratio"
        << "\timage_conversion_ms\tcomposite_map_ms\tcomposite_remap_ms\ttotal_ms"
        << "\timage_is_virtual_nadir\tnorth_rotation_valid\tnorth_rotation_applied"
        << "\tnorth_rotation_deg\tnadir_tilt_source\timu_bracket_sec\tgravity_difference_deg"
        << "\tvio_body_qx\tvio_body_qy\tvio_body_qz\tvio_body_qw"
        << "\tvio_camera_qx\tvio_camera_qy\tvio_camera_qz\tvio_camera_qw"
        << "\trectification_camera_qx\trectification_camera_qy\trectification_camera_qz\trectification_camera_qw"
        << "\treference_body_qx\treference_body_qy\treference_body_qz\treference_body_qw"
        << "\tgsd_downsample_factor\tinput_resize_ms\n";
    preprocessing_diagnostics_stream_.flush();
    ROS_INFO("[LooseVprQuery] preprocessing diagnostics: %s",
             config_.preprocessing_diagnostics_file.c_str());
}

std::string LooseVprQuery::loadCameraCalibration(const cv::FileStorage& vins_config)
{
    const std::string default_image_topic = static_cast<std::string>(vins_config["image_topic"]);
    if (default_image_topic.empty())
        throw std::runtime_error("VINS configuration has no image_topic");

    const std::string model_type = static_cast<std::string>(vins_config["model_type"]);
    const int width = static_cast<int>(vins_config["image_width"]);
    const int height = static_cast<int>(vins_config["image_height"]);
    if (width <= 0 || height <= 0)
        throw std::runtime_error("VINS configuration has invalid image_width/image_height");

    const cv::FileNode projection = vins_config["projection_parameters"];
    const bool is_kannala_brandt = model_type == "KANNALA_BRANDT";
    const double fx = static_cast<double>(projection[is_kannala_brandt ? "mu" : "fx"]);
    const double fy = static_cast<double>(projection[is_kannala_brandt ? "mv" : "fy"]);
    const double cx = static_cast<double>(projection[is_kannala_brandt ? "u0" : "cx"]);
    const double cy = static_cast<double>(projection[is_kannala_brandt ? "v0" : "cy"]);
    if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(cx) || !std::isfinite(cy) || fx <= 0.0 || fy <= 0.0)
        throw std::runtime_error("VINS configuration has invalid pinhole projection parameters");

    camera_info_template_.width = width;
    camera_info_template_.height = height;
    camera_info_template_.K = {{fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0}};
    camera_info_template_.R = {{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
    camera_info_template_.P = {{fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0}};

    const cv::FileNode distortion = vins_config["distortion_parameters"];
    if (model_type == "PINHOLE")
    {
        camera_info_template_.distortion_model = "plumb_bob";
        camera_info_template_.D = {
            static_cast<double>(distortion["k1"]), static_cast<double>(distortion["k2"]),
            static_cast<double>(distortion["p1"]), static_cast<double>(distortion["p2"]), 0.0};
    }
    else if (model_type == "KANNALA_BRANDT")
    {
        camera_info_template_.distortion_model = "equidistant";
        camera_info_template_.D = {
            static_cast<double>(distortion["k2"]), static_cast<double>(distortion["k3"]),
            static_cast<double>(distortion["k4"]), static_cast<double>(distortion["k5"])};
    }
    else
    {
        throw std::runtime_error("unsupported VINS camera model for loose Query preprocessing: " + model_type);
    }
    for (const double coefficient : camera_info_template_.D)
        if (!std::isfinite(coefficient)) throw std::runtime_error("VINS configuration has invalid distortion coefficients");

    const cv::FileNode estimate_extrinsic_node = vins_config["estimate_extrinsic"];
    const int estimate_extrinsic = estimate_extrinsic_node.empty() ? 0 : static_cast<int>(estimate_extrinsic_node);
    if (estimate_extrinsic != 0)
    {
        ROS_INFO("[LooseVprQuery] VINS online extrinsic estimation is enabled; B<-C is intentionally resolved downstream");
    }
    return default_image_topic;
}

void LooseVprQuery::validateConfiguration() const
{
    if (config_.image_topic.empty() || config_.vio_odom_topic.empty() ||
        config_.extrinsic_topic.empty() || config_.restart_topic.empty() ||
        config_.query_topic.empty() ||
        (!config_.yaw_prior_valid && config_.yaw_feedback_topic.empty()) ||
        config_.query_min_interval_sec < 0.0 ||
        !std::isfinite(config_.yaw_prior_deg) ||
        (config_.yaw_delta_sign != 1.0 && config_.yaw_delta_sign != -1.0) ||
        config_.odom_history_sec <= 0.0 || config_.image_history_sec <= 0.0 ||
        config_.image_queue_size < 1)
    {
        throw std::runtime_error("one or more loose VPR query parameters are invalid");
    }
    if ((config_.nadir_tilt_source != "vio" && config_.nadir_tilt_source != "imu_orientation") ||
        (config_.nadir_tilt_source == "imu_orientation" && config_.imu_orientation_topic.empty()) ||
        !std::isfinite(config_.imu_orientation_max_gap_sec) || config_.imu_orientation_max_gap_sec <= 0.0)
        throw std::runtime_error("invalid virtual-nadir tilt source or IMU orientation parameters");
}

void LooseVprQuery::initializeRosInterfaces()
{
    // subscribe to topics and advertise query publisher
    image_subscriber_ = private_nh_.subscribe(
        config_.image_topic, 30, &LooseVprQuery::imageCallback, this);
    odometry_subscriber_ = private_nh_.subscribe(
        config_.vio_odom_topic, 500, &LooseVprQuery::odometryCallback, this);
    extrinsic_subscriber_ = private_nh_.subscribe(
        config_.extrinsic_topic, 500, &LooseVprQuery::extrinsicCallback, this);
    if (config_.nadir_tilt_source == "imu_orientation")
        imu_orientation_subscriber_ = private_nh_.subscribe(
            config_.imu_orientation_topic, 1000, &LooseVprQuery::imuOrientationCallback, this);
    if (!config_.yaw_prior_valid)
    {
        yaw_feedback_subscriber_ = private_nh_.subscribe(
            config_.yaw_feedback_topic, 20, &LooseVprQuery::yawFeedbackCallback, this);
    }
    restart_subscriber_ = private_nh_.subscribe(
        config_.restart_topic, 10, &LooseVprQuery::restartCallback, this);
    query_publisher_ = private_nh_.advertise<vpr_loose_msgs::LooseVprQuery>(
        config_.query_topic, 10);
}

void LooseVprQuery::resetEpochLocked(const char* reason)
{
    if (vio_epoch_ == std::numeric_limits<uint32_t>::max())
        vio_epoch_ = 1;
    else
        ++vio_epoch_;
    query_id_ = 0;
    odometry_history_.clear();
    extrinsic_history_.clear();
    imu_orientation_history_.clear();
    imu_orientation_frame_.clear();
    image_history_.clear();
    published_query_states_.clear();
    yaw_state_ = YawState{};
    vins_frame_.clear();
    last_image_stamp_ = ros::Time(0);
    last_published_image_stamp_ = ros::Time(0);
    ROS_WARN("[LooseVprQuery] begin VIO epoch %u: %s", vio_epoch_, reason);
}

void LooseVprQuery::restartCallback(const std_msgs::BoolConstPtr& restart)
{
    if (!restart->data) return;
    std::lock_guard<std::mutex> lock(mutex_);
    resetEpochLocked("received VINS restart");
}

void LooseVprQuery::imageCallback(const sensor_msgs::ImageConstPtr& image)
{
    if (image->width != camera_info_template_.width || image->height != camera_info_template_.height)
    {
        ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] drop image size %ux%u; calibration is %ux%u",
                          image->width, image->height, camera_info_template_.width, camera_info_template_.height);
        return;
    }

    {
        // Protect shared state and history buffers.
        std::lock_guard<std::mutex> lock(mutex_);
        // Reset the VIO epoch when image time moves backwards.
        if (!last_image_stamp_.isZero() && image->header.stamp < last_image_stamp_)
            resetEpochLocked("image timestamp moved backwards");
        last_image_stamp_ = image->header.stamp;
        image_history_.push_back(image);
        while (static_cast<int>(image_history_.size()) > config_.image_queue_size)
            image_history_.pop_front();
        // Remove stale odometry and extrinsic samples.
        pruneHistoryLocked(image->header.stamp);
    }
    publishReadyQuery();
}

void LooseVprQuery::odometryCallback(const nav_msgs::OdometryConstPtr& odometry)
{
    if (odometry->header.frame_id.empty())
    {
        ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] ignore odometry with an empty world frame");
        return;
    }
    Eigen::Quaterniond orientation(odometry->pose.pose.orientation.w, odometry->pose.pose.orientation.x,
                                   odometry->pose.pose.orientation.y, odometry->pose.pose.orientation.z);
    // check that the orientation quaternion is finite and has a non-zero norm before normalizing it
    if (!loose_vpr_common::isFiniteNonzeroQuaternion(orientation))
    {
        ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] ignore odometry with invalid orientation");
        return;
    }
    orientation.normalize();// normalize the quaternion to ensure it represents a valid rotation

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!odometry_history_.empty() && odometry->header.stamp < odometry_history_.back().stamp)
            resetEpochLocked("VINS odometry timestamp moved backwards");
        if (vins_frame_.empty())
        {
            vins_frame_ = odometry->header.frame_id;
            ROS_INFO("[LooseVprQuery] established VINS world frame '%s' for epoch %u",
                     vins_frame_.c_str(), vio_epoch_);
        }
        else if (odometry->header.frame_id != vins_frame_)
        {
            ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] ignore odometry in frame '%s'; epoch %u uses '%s'",
                              odometry->header.frame_id.c_str(), vio_epoch_, vins_frame_.c_str());
            return;
        }
        odometry_history_.push_back({odometry->header.stamp, orientation});
        pruneHistoryLocked(odometry->header.stamp);
    }
    publishReadyQuery();
}

void LooseVprQuery::extrinsicCallback(const nav_msgs::OdometryConstPtr& extrinsic)
{
    Eigen::Quaterniond orientation(extrinsic->pose.pose.orientation.w,
                                   extrinsic->pose.pose.orientation.x,
                                   extrinsic->pose.pose.orientation.y,
                                   extrinsic->pose.pose.orientation.z);
    if (!loose_vpr_common::isFiniteNonzeroQuaternion(orientation))
    {
        ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] ignore extrinsic with invalid rotation");
        return;
    }
    orientation.normalize();

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!extrinsic_history_.empty() && extrinsic->header.stamp < extrinsic_history_.back().stamp)
        {
            ROS_WARN("[LooseVprQuery] extrinsic timestamp moved backwards; clearing exact-pair history");
            extrinsic_history_.clear();
        }
        if (!extrinsic_history_.empty() && extrinsic->header.stamp == extrinsic_history_.back().stamp)
            extrinsic_history_.back() = {extrinsic->header.stamp, orientation};
        else
            extrinsic_history_.push_back({extrinsic->header.stamp, orientation});
        pruneHistoryLocked(extrinsic->header.stamp);
    }
    publishReadyQuery();
}

void LooseVprQuery::imuOrientationCallback(const sensor_msgs::ImuConstPtr& imu)
{
    Eigen::Quaterniond orientation(imu->orientation.w, imu->orientation.x,
                                   imu->orientation.y, imu->orientation.z);
    if (imu->header.stamp.isZero() || imu->header.frame_id.empty() ||
        imu->orientation_covariance[0] < 0.0 ||
        !loose_vpr_common::isFiniteNonzeroQuaternion(orientation))
    {
        ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] ignore unavailable IMU attitude");
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if ((!config_.imu_orientation_frame.empty() &&
             imu->header.frame_id != config_.imu_orientation_frame) ||
            (!imu_orientation_frame_.empty() &&
             imu->header.frame_id != imu_orientation_frame_))
        {
            ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] ignore unexpected IMU attitude frame '%s'",
                              imu->header.frame_id.c_str());
            return;
        }
        imu_orientation_frame_ = imu->header.frame_id;
        if (!imu_orientation_history_.empty() &&
            imu->header.stamp < imu_orientation_history_.back().stamp)
            imu_orientation_history_.clear();
        const OdomSample sample{imu->header.stamp, orientation.normalized()};
        if (!imu_orientation_history_.empty() &&
            imu->header.stamp == imu_orientation_history_.back().stamp)
            imu_orientation_history_.back() = sample;
        else
            imu_orientation_history_.push_back(sample);
        while (!imu_orientation_history_.empty() &&
               (imu->header.stamp-imu_orientation_history_.front().stamp).toSec() > config_.odom_history_sec)
            imu_orientation_history_.pop_front();
    }
    publishReadyQuery();
}

void LooseVprQuery::yawFeedbackCallback(
    const vpr_loose_msgs::LooseVprMeasurementConstPtr& measurement)
{
    if (!measurement || measurement->contract_version != vpr_loose_msgs::LooseVprMeasurement::CONTRACT_VERSION ||
        measurement->status != vpr_loose_msgs::LooseVprMeasurement::STATUS_VALID ||
        !measurement->yaw_initialization_valid ||
        !std::isfinite(measurement->initialized_north_rotation_deg))
    {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    // ignore yaw feedback if the yaw is already initialized or the VIO epoch does not match
    if (yaw_state_.initialized || measurement->vio_epoch != vio_epoch_) return;
    const auto state = std::find_if(
        published_query_states_.begin(), published_query_states_.end(),
        [&measurement](const PublishedQueryState& candidate) {
            return candidate.epoch == measurement->vio_epoch && candidate.query_id == measurement->query_id;
        });
    if (state == published_query_states_.end())
    {
        ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] ignore yaw feedback without retained query state");
        return;
    }

    yaw_state_.initialized = true;
    yaw_state_.reference_rotation_deg =
        loose_vpr_common::normalizeAngleDegrees(
            measurement->initialized_north_rotation_deg);
    yaw_state_.reference_camera_yaw_deg = state->camera_yaw_deg;
    yaw_state_.rotation_source = vpr_loose_msgs::LooseVprQuery::ROTATION_SOURCE_MATCHER;//the north rotation source
    ROS_WARN("[LooseVprQuery] initialized north rotation from matcher: epoch=%u query=%lu rotation=%.2fdeg camera_yaw=%.2fdeg",
             vio_epoch_, static_cast<unsigned long>(measurement->query_id),
             yaw_state_.reference_rotation_deg, yaw_state_.reference_camera_yaw_deg);
}

void LooseVprQuery::pruneHistoryLocked(const ros::Time& latest_stamp)
{
    while (!odometry_history_.empty() &&
           (latest_stamp - odometry_history_.front().stamp).toSec() > config_.odom_history_sec)
    {
        odometry_history_.pop_front();
    }
    while (!extrinsic_history_.empty() &&
           (latest_stamp - extrinsic_history_.front().stamp).toSec() > config_.odom_history_sec)
    {
        extrinsic_history_.pop_front();
    }
    while (!image_history_.empty() &&
           (latest_stamp - image_history_.front()->header.stamp).toSec() > config_.image_history_sec)
    {
        image_history_.pop_front();
    }
    while (!image_history_.empty() && !last_published_image_stamp_.isZero() &&
           image_history_.front()->header.stamp <= last_published_image_stamp_)
    {
        image_history_.pop_front();
    }
}

bool LooseVprQuery::findExactQueryStateLocked(
    const ros::Time& image_stamp,
    ExactQueryState* state) const
{
    const OdomSample* matched_odometry = nullptr;
    for (const OdomSample& sample : odometry_history_)
    {
        if (sample.stamp == image_stamp)
        {
            matched_odometry = &sample;
            break;
        }
    }
    if (!matched_odometry) return false;

    for (const ExtrinsicSample& extrinsic : extrinsic_history_)
    {
        if (extrinsic.stamp != image_stamp) continue;
        const Eigen::Quaterniond orientation_vc =
            (matched_odometry->orientation_vb * extrinsic.orientation_bc).normalized();
        const double camera_yaw_deg = loose_vpr_common::normalizeAngleDegrees(
            loose_vpr_common::quaternionYawDegrees(orientation_vc));
        if (!std::isfinite(camera_yaw_deg)) return false;
        state->orientation_vb = matched_odometry->orientation_vb;
        state->orientation_vc = orientation_vc;
        state->rectification_orientation_vc = orientation_vc;
        state->reference_orientation_body = matched_odometry->orientation_vb;
        if (config_.nadir_tilt_source == "imu_orientation")
        {
            const auto upper = std::lower_bound(
                imu_orientation_history_.begin(), imu_orientation_history_.end(), image_stamp,
                [](const OdomSample& sample, const ros::Time& stamp) { return sample.stamp < stamp; });
            if (upper == imu_orientation_history_.end()) return false;
            if (upper->stamp == image_stamp)
                state->reference_orientation_body = upper->orientation_vb;
            else
            {
                if (upper == imu_orientation_history_.begin()) return false;
                const auto lower = std::prev(upper);
                const double gap = (upper->stamp-lower->stamp).toSec();
                if (gap <= 0.0 || gap > config_.imu_orientation_max_gap_sec) return false;
                const double alpha = (image_stamp-lower->stamp).toSec()/gap;
                state->reference_orientation_body =
                    lower->orientation_vb.slerp(alpha, upper->orientation_vb).normalized();
                state->imu_bracket_sec = gap;
            }
            const Eigen::Quaterniond reference_camera =
                (state->reference_orientation_body*extrinsic.orientation_bc).normalized();
            if (!cameraOrientationWithReferenceTilt(
                    orientation_vc, reference_camera, &state->rectification_orientation_vc, nullptr))
                return false;
            const Eigen::Vector3d vio_up =
                state->orientation_vb.conjugate()*Eigen::Vector3d::UnitZ();
            const Eigen::Vector3d reference_up =
                state->reference_orientation_body.conjugate()*Eigen::Vector3d::UnitZ();
            state->gravity_difference_deg = loose_vpr_common::radiansToDegrees(
                std::acos(std::max(-1.0, std::min(1.0, vio_up.dot(reference_up)))));
        }
        state->camera_yaw_deg = camera_yaw_deg;
        return true;
    }
    return false;
}

bool LooseVprQuery::findPublishableQueryLocked(
    sensor_msgs::ImageConstPtr* image,
    ExactQueryState* state) const
{
    for (auto image_it = image_history_.rbegin(); image_it != image_history_.rend(); ++image_it)
    {
        const sensor_msgs::ImageConstPtr& candidate_image = *image_it;
        // skip images that are too old or too recent
        if (!last_published_image_stamp_.isZero() &&
            candidate_image->header.stamp <= last_published_image_stamp_)
            continue;
        if (!last_published_image_stamp_.isZero() &&
            (candidate_image->header.stamp - last_published_image_stamp_).toSec() <
                config_.query_min_interval_sec)
        {
            continue;
        }

        ExactQueryState candidate_state;
        if (!findExactQueryStateLocked(candidate_image->header.stamp, &candidate_state))
            continue;

        *image = candidate_image;
        *state = candidate_state;
        return true;
    }
    return false;
}

void LooseVprQuery::initializeYawFromPriorLocked(double camera_yaw_deg)
{
    if (yaw_state_.initialized || !config_.yaw_prior_valid) return;

    yaw_state_.initialized = true;
    yaw_state_.reference_rotation_deg =
        loose_vpr_common::normalizeAngleDegrees(config_.yaw_prior_deg);
    yaw_state_.reference_camera_yaw_deg = camera_yaw_deg;
    yaw_state_.rotation_source = vpr_loose_msgs::LooseVprQuery::ROTATION_SOURCE_PRIOR;
    ROS_WARN("[LooseVprQuery] initialized north rotation from configured prior: rotation=%.2fdeg camera_yaw=%.2fdeg",
             yaw_state_.reference_rotation_deg, yaw_state_.reference_camera_yaw_deg);
}

double LooseVprQuery::northRotationDegLocked(double camera_yaw_deg) const
{
    if (!yaw_state_.initialized) return 0.0;

    const double relative_yaw_deg = loose_vpr_common::normalizeAngleDegrees(
        camera_yaw_deg - yaw_state_.reference_camera_yaw_deg);
    return loose_vpr_common::normalizeAngleDegrees(
        yaw_state_.reference_rotation_deg + config_.yaw_delta_sign * relative_yaw_deg);
}

bool LooseVprQuery::populateProcessedImage(
    const sensor_msgs::ImageConstPtr& image,
    const ExactQueryState& state,
    bool north_rotation_valid,
    double north_rotation_deg,
    vpr_loose_msgs::LooseVprQuery* query,
    QueryPreprocessingDiagnostics* diagnostics,
    std::string* error) const
{
    if (!query || !diagnostics)
    {
        if (error) *error = "query image output or diagnostics is null";
        return false;
    }
    const ros::SteadyTime total_started = ros::SteadyTime::now();
    const ros::SteadyTime conversion_started = ros::SteadyTime::now();
    cv::Mat bgr;
    try
    {
        bgr = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8)->image;
    }
    catch (const cv_bridge::Exception& exception)
    {
        if (error) *error = exception.what();
        return false;
    }
    diagnostics->image_conversion_ms =
        std::max(0.0, (ros::SteadyTime::now() - conversion_started).toSec() * 1000.0);
    ProcessedQueryImage processed;
    if (!image_preprocessor_->process(
            bgr, state.rectification_orientation_vc, north_rotation_valid,
            north_rotation_deg, &processed, error))
        return false;

    const std_msgs::Header optical_header = [&image]() {
        std_msgs::Header header = image->header;
        header.frame_id = "camera_optical";
        return header;
    }();
    cv_bridge::CvImage(optical_header, sensor_msgs::image_encodings::BGR8,
                       processed.image).toImageMsg(query->image);
    cv_bridge::CvImage(optical_header, sensor_msgs::image_encodings::MONO8,
                       processed.valid_mask).toImageMsg(query->valid_mask);

    query->camera_info = camera_info_template_;
    query->camera_info.header = optical_header;
    query->camera_info.width = processed.image.cols;
    query->camera_info.height = processed.image.rows;
    query->camera_info.distortion_model = "plumb_bob";
    query->camera_info.D.assign(5, 0.0);
    query->camera_info.R = {{1.0, 0.0, 0.0,
                             0.0, 1.0, 0.0,
                             0.0, 0.0, 1.0}};
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            query->camera_info.K[row * 3 + column] =
                processed.camera_matrix.at<double>(row, column);
    query->camera_info.P = {{query->camera_info.K[0], query->camera_info.K[1], query->camera_info.K[2], 0.0,
                             query->camera_info.K[3], query->camera_info.K[4], query->camera_info.K[5], 0.0,
                             query->camera_info.K[6], query->camera_info.K[7], query->camera_info.K[8], 0.0}};
    query->image_is_rectified = true;
    query->image_is_virtual_nadir = processed.virtual_nadir;
    query->north_rotation_applied = processed.north_rotation_applied;
    diagnostics->input_width = bgr.cols;
    diagnostics->input_height = bgr.rows;
    diagnostics->output_width = processed.image.cols;
    diagnostics->output_height = processed.image.rows;
    diagnostics->valid_mask_ratio = processed.valid_mask_ratio;
    diagnostics->state = state;
    diagnostics->composite_map_ms = processed.composite_map_ms;
    diagnostics->input_resize_ms = processed.input_resize_ms;
    diagnostics->composite_remap_ms = processed.composite_remap_ms;
    diagnostics->total_ms =
        std::max(0.0, (ros::SteadyTime::now() - total_started).toSec() * 1000.0);
    return true;
}

void LooseVprQuery::finalizeQueryLocked(
    const sensor_msgs::ImageConstPtr& image,
    const ExactQueryState& state,
    bool north_rotation_valid,
    double north_rotation_deg,
    uint8_t north_rotation_source,
    vpr_loose_msgs::LooseVprQuery* query)
{
    query->header.stamp = image->header.stamp;
    query->header.frame_id = vins_frame_;
    query->contract_version = vpr_loose_msgs::LooseVprQuery::CONTRACT_VERSION;
    query->vio_epoch = vio_epoch_;
    query->query_id = ++query_id_;
    query->image.header.stamp = query->header.stamp;
    query->valid_mask.header.stamp = query->header.stamp;
    query->camera_info.header.stamp = query->header.stamp;
    query->body_attitude_valid = true;
    query->body_attitude_time_error = ros::Duration(0.0);
    query->q_vins_body.x = state.orientation_vb.x();
    query->q_vins_body.y = state.orientation_vb.y();
    query->q_vins_body.z = state.orientation_vb.z();
    query->q_vins_body.w = state.orientation_vb.w();
    query->north_rotation_valid = north_rotation_valid;
    query->north_rotation_deg = north_rotation_deg;
    query->north_rotation_source = north_rotation_source;
}

void LooseVprQuery::recordPublishedQueryLocked(
    const vpr_loose_msgs::LooseVprQuery& query,
    double camera_yaw_deg)
{
    published_query_states_.push_back({query.vio_epoch, query.query_id, camera_yaw_deg});
    while (published_query_states_.size() > 128) published_query_states_.pop_front();
    last_published_image_stamp_ = query.header.stamp;
    pruneHistoryLocked(last_published_image_stamp_);
}

void LooseVprQuery::recordPreprocessingDiagnostics(
    const vpr_loose_msgs::LooseVprQuery& query,
    const QueryPreprocessingDiagnostics& diagnostics)
{
    if (preprocessing_diagnostics_stream_.is_open())
    {
        preprocessing_diagnostics_stream_ << std::fixed << std::setprecision(9)
            << query.header.stamp.toSec() << '\t' << query.vio_epoch << '\t'
            << query.query_id << '\t' << diagnostics.input_width << '\t'
            << diagnostics.input_height << '\t' << diagnostics.output_width << '\t'
            << diagnostics.output_height << '\t' << diagnostics.valid_mask_ratio << '\t'
            << diagnostics.image_conversion_ms << '\t' << diagnostics.composite_map_ms << '\t'
            << diagnostics.composite_remap_ms << '\t' << diagnostics.total_ms << '\t'
            << (query.image_is_virtual_nadir ? 1 : 0) << '\t'
            << (query.north_rotation_valid ? 1 : 0) << '\t'
            << (query.north_rotation_applied ? 1 : 0) << '\t'
            << query.north_rotation_deg << '\t' << config_.nadir_tilt_source << '\t'
            << diagnostics.state.imu_bracket_sec << '\t' << diagnostics.state.gravity_difference_deg;
        for (const Eigen::Quaterniond* q : {&diagnostics.state.orientation_vb,
             &diagnostics.state.orientation_vc, &diagnostics.state.rectification_orientation_vc,
             &diagnostics.state.reference_orientation_body})
            preprocessing_diagnostics_stream_ << '\t' << q->x() << '\t' << q->y() << '\t' << q->z() << '\t' << q->w();
        preprocessing_diagnostics_stream_ << '\t' << config_.gsd_downsample_factor
            << '\t' << diagnostics.input_resize_ms << '\n';
        if (++preprocessing_diagnostics_pending_rows_ >= 64)
        {
            preprocessing_diagnostics_stream_.flush();
            preprocessing_diagnostics_pending_rows_ = 0;
        }
    }
    ROS_INFO_THROTTLE(
        10.0,
        "[LooseVprQuery] preprocessing %.2fms (convert %.2f, resize %.2f, map %.2f, remap %.2f), output=%dx%d valid_mask=%.1f%%",
        diagnostics.total_ms, diagnostics.image_conversion_ms,
        diagnostics.input_resize_ms,
        diagnostics.composite_map_ms, diagnostics.composite_remap_ms,
        diagnostics.output_width, diagnostics.output_height,
        100.0 * diagnostics.valid_mask_ratio);
}

void LooseVprQuery::publishReadyQuery()
{
    sensor_msgs::ImageConstPtr image;
    ExactQueryState state;
    bool north_rotation_valid = false;
    double north_rotation_deg = 0.0;
    uint8_t north_rotation_source = vpr_loose_msgs::LooseVprQuery::ROTATION_SOURCE_NONE;
    vpr_loose_msgs::LooseVprQuery query;
    QueryPreprocessingDiagnostics preprocessing_diagnostics;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!findPublishableQueryLocked(&image, &state)) return;

        // if we have a configured yaw prior, initialize the north rotation from it if not already initialized
        initializeYawFromPriorLocked(state.camera_yaw_deg);
        north_rotation_valid = yaw_state_.initialized;
        north_rotation_deg = northRotationDegLocked(state.camera_yaw_deg);
        north_rotation_source = north_rotation_valid ? yaw_state_.rotation_source :
            vpr_loose_msgs::LooseVprQuery::ROTATION_SOURCE_NONE;
    }

    std::string preprocessing_error;
    if (!populateProcessedImage(
            image, state, north_rotation_valid, north_rotation_deg,
            &query, &preprocessing_diagnostics, &preprocessing_error))
    {
        ROS_WARN_THROTTLE(2.0, "[LooseVprQuery] drop query during image preprocessing: %s",
                          preprocessing_error.c_str());
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!last_published_image_stamp_.isZero() &&
            image->header.stamp <= last_published_image_stamp_)
            return;
        finalizeQueryLocked(image, state, north_rotation_valid,
                            north_rotation_deg, north_rotation_source, &query);
        recordPublishedQueryLocked(query, state.camera_yaw_deg);
    }

    recordPreprocessingDiagnostics(query, preprocessing_diagnostics);
    query_publisher_.publish(query);
    ROS_DEBUG("[LooseVprQuery] publish exact image/pose/extrinsic epoch=%u query=%lu stamp=%.9f virtual_nadir=%s north_rotation=%s/%s %.2fdeg",
              query.vio_epoch, static_cast<unsigned long>(query.query_id), query.header.stamp.toSec(),
              query.image_is_virtual_nadir ? "yes" : "no",
              query.north_rotation_valid ? "valid" : "unknown",
              query.north_rotation_applied ? "applied" : "downstream",
              query.north_rotation_deg);
}

}  // namespace loose_vpr_query
