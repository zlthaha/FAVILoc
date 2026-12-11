#include "loose_vpr_matcher/loose_vpr_matcher.h"

#include "loose_vpr_matcher/loose_vpr_matcher_core.h"
#include "loose_vpr_matcher/query_image_rotation.h"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace loose_vpr_matcher
{
namespace
{

template <typename T>
void readParameter(const rclcpp::Node::SharedPtr& node, const std::string& name,
                   T& value, const T& default_value)
{
    value = node->declare_parameter<T>(name, default_value);
}

void requireStringParam(const rclcpp::Node::SharedPtr& node, const std::string& name,
                        std::string* value)
{
    *value = node->declare_parameter<std::string>(name, "");
    if (value->empty())
        throw std::runtime_error("required parameter is missing or empty: ~" + name);
}

void optionalSizeParam(const rclcpp::Node::SharedPtr& node, const std::string& name,
                       size_t* value)
{
    int parsed = static_cast<int>(*value);
    parsed = node->declare_parameter<int>(name, parsed);
    if (parsed < 1) throw std::runtime_error("parameter must be positive: ~" + name);
    *value = static_cast<size_t>(parsed);
}

void requireValidParam(bool valid, const std::string& name, const std::string& requirement)
{
    if (!valid)
        throw std::runtime_error("invalid parameter ~" + name + ": " + requirement);
}

std::string queryKey(uint32_t epoch, uint64_t query_id,
                     const builtin_interfaces::msg::Time& stamp)
{
    std::ostringstream stream;
    stream << epoch << ':' << query_id << ':' << stamp.sec << ':' << stamp.nanosec;
    return stream.str();
}

std::string parentDirectory(const std::string& path)
{
    const size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? "." : path.substr(0, slash);
}

std::string resolvePath(const std::string& base, const std::string& path)
{
    return path.empty() || path.front() == '/' ? path : base + "/" + path;
}

cv::Mat resizeToHeight(const cv::Mat& input, int height)
{
    if (input.empty()) return cv::Mat();
    const int width = std::max(1, static_cast<int>(std::lround(
        static_cast<double>(input.cols) * height / input.rows)));
    cv::Mat output;
    cv::resize(input, output, cv::Size(width, height), 0.0, 0.0, cv::INTER_AREA);
    return output;
}

}  // namespace

LooseVprMatcher::LooseVprMatcher(const rclcpp::Node::SharedPtr& node) : node_(node)
{
    // read parameters and start matcher core
    loadConfiguration();
    // validate configuration
    validateConfiguration();
    // start matcher core
    core_.reset(new LooseVprMatcherCore(config_.matcher));
    std::string error;
    if (!core_->start(&error)) throw std::runtime_error(error);
    // read topics and advertise publishers
    initializeRosInterfaces();
    RCLCPP_INFO(node_->get_logger(),
                "Loose VPR matcher ready: query=%s retrieval=%s extrinsic=%s measurement=%s query_clahe=%s",
                config_.query_topic.c_str(), config_.retrieval_topic.c_str(), config_.extrinsic_topic.c_str(),
                config_.measurement_topic.c_str(), config_.matcher.query_clahe_enabled ? "enabled" : "disabled");
}

LooseVprMatcher::~LooseVprMatcher()
{
    if (core_) core_->stop();
}

void LooseVprMatcher::loadConfiguration()
{
    MatcherConfig& matcher = config_.matcher;
    requireStringParam(node_, "database_id", &matcher.database_id);
    requireStringParam(node_, "satellite_cache_index", &matcher.satellite_cache_index);
    requireStringParam(node_, "satellite_metadata", &matcher.satellite_metadata);
    readParameter(node_, "candidate_diagnostics_file", matcher.candidate_diagnostics_file, std::string());
    readParameter(node_, "raw_match_diagnostics_file", matcher.raw_match_diagnostics_file, std::string());
    requireStringParam(node_, "superpoint_onnx", &matcher.dpl.superpoint_onnx);
    requireStringParam(node_, "superpoint_engine", &matcher.dpl.superpoint_engine);
    requireStringParam(node_, "lightglue_onnx", &matcher.dpl.lightglue_onnx);
    requireStringParam(node_, "lightglue_engine", &matcher.dpl.lightglue_engine);
    optionalSizeParam(node_, "association_cache_size", &matcher.association_cache_size);
    optionalSizeParam(node_, "task_queue_size", &matcher.task_queue_size);
    optionalSizeParam(node_, "completed_queue_size", &matcher.completed_queue_size);
    optionalSizeParam(node_, "satellite_lru_size", &matcher.satellite_lru_size);
    readParameter(node_, "association_ttl_sec", matcher.association_ttl_sec, matcher.association_ttl_sec);
    readParameter(node_, "extrinsic_history_sec", matcher.extrinsic_history_sec, matcher.extrinsic_history_sec);
    readParameter(node_, "yaw_init_sweep_enabled", matcher.yaw_init_sweep_enabled, matcher.yaw_init_sweep_enabled);
    readParameter(node_, "yaw_init_fast_accept_inliers", matcher.yaw_init_fast_accept_inliers,
              matcher.yaw_init_fast_accept_inliers);
    readParameter(node_, "yaw_init_fast_accept_ratio", matcher.yaw_init_fast_accept_ratio,
              matcher.yaw_init_fast_accept_ratio);
    readParameter(node_, "yaw_init_min_inliers", matcher.yaw_init_min_inliers, matcher.yaw_init_min_inliers);
    readParameter(node_, "yaw_init_min_inlier_ratio", matcher.yaw_init_min_inlier_ratio,
              matcher.yaw_init_min_inlier_ratio);
    readParameter(node_, "yaw_init_max_affine_rmse_px", matcher.yaw_init_max_affine_rmse_px,
              matcher.yaw_init_max_affine_rmse_px);
    readParameter(node_, "yaw_init_required_consistent", matcher.yaw_init_required_consistent,
              matcher.yaw_init_required_consistent);
    readParameter(node_, "yaw_init_max_angle_difference_deg", matcher.yaw_init_max_angle_difference_deg,
              matcher.yaw_init_max_angle_difference_deg);
    readParameter(node_, "match_candidate_limit", matcher.match_candidate_limit, matcher.match_candidate_limit);
    readParameter(node_, "global_match_candidate_limit", matcher.global_match_candidate_limit,
              matcher.global_match_candidate_limit);
    readParameter(node_, "min_raw_matches", matcher.min_raw_matches, matcher.min_raw_matches);
    readParameter(node_, "min_inliers", matcher.min_inliers, matcher.min_inliers);
    readParameter(node_, "min_inlier_ratio", matcher.min_inlier_ratio, matcher.min_inlier_ratio);
    readParameter(node_, "max_reprojection_rmse_px", matcher.max_reprojection_rmse_px,
              matcher.max_reprojection_rmse_px);
    readParameter(node_, "ransac_reprojection_px", matcher.ransac_reprojection_px,
              matcher.ransac_reprojection_px);
    readParameter(node_, "min_inlier_coverage", matcher.min_inlier_coverage, matcher.min_inlier_coverage);
    readParameter(node_, "map_registration_sigma_m", matcher.map_registration_sigma_m,
              matcher.map_registration_sigma_m);
    readParameter(node_, "minimum_sigma_m", matcher.minimum_sigma_m, matcher.minimum_sigma_m);
    readParameter(node_, "principal_resampling_enabled", matcher.principal_resampling_enabled,
              matcher.principal_resampling_enabled);
    readParameter(node_, "principal_resampling_samples", matcher.principal_resampling_samples,
              matcher.principal_resampling_samples);
    readParameter(node_, "principal_model_disagreement_enabled", matcher.principal_model_disagreement_enabled,
              matcher.principal_model_disagreement_enabled);
    readParameter(node_, "principal_extrapolation_gate_enabled", matcher.principal_extrapolation_gate_enabled,
              matcher.principal_extrapolation_gate_enabled);
    readParameter(node_, "principal_extrapolation_gate_min_distance_ratio", matcher.principal_extrapolation_gate_min_distance_ratio,
              matcher.principal_extrapolation_gate_min_distance_ratio);
    readParameter(node_, "principal_extrapolation_gate_max_model_disagreement_m", matcher.principal_extrapolation_gate_max_model_disagreement_m,
              matcher.principal_extrapolation_gate_max_model_disagreement_m);
    readParameter(node_, "max_keypoints", matcher.dpl.max_keypoints, matcher.dpl.max_keypoints);
    readParameter(node_, "keypoint_threshold", matcher.dpl.keypoint_threshold, matcher.dpl.keypoint_threshold);
    readParameter(node_, "remove_borders", matcher.dpl.remove_borders, matcher.dpl.remove_borders);
    readParameter(node_, "resize_long_edge", matcher.dpl.resize_long_edge, matcher.dpl.resize_long_edge);
    readParameter(node_, "lightglue_match_threshold", matcher.dpl.match_threshold, matcher.dpl.match_threshold);
    readParameter(node_, "query_clahe_enabled", matcher.query_clahe_enabled, matcher.query_clahe_enabled);
    readParameter(node_, "allow_raw_query_diagnostics", matcher.allow_raw_query_diagnostics, false);

    readParameter(node_, "query_topic", config_.query_topic, config_.query_topic);
    readParameter(node_, "retrieval_topic", config_.retrieval_topic, config_.retrieval_topic);
    readParameter(node_, "extrinsic_topic", config_.extrinsic_topic, config_.extrinsic_topic);
    readParameter(node_, "measurement_topic", config_.measurement_topic, config_.measurement_topic);
    readParameter(node_, "publish_visualization", config_.publish_visualization, config_.publish_visualization);
    readParameter(node_, "vpr_combined_image_topic", config_.visualization_topic,
                           config_.visualization_topic);
    readParameter(node_, "visualization_height", config_.visualization_height, config_.visualization_height);
    optionalSizeParam(node_, "visualization_cache_size", &config_.visualization_cache_size);
}

void LooseVprMatcher::validateConfiguration() const
{
    const MatcherConfig& matcher = config_.matcher;

    requireValidParam(matcher.association_cache_size > 0, "association_cache_size", "must be positive");
    requireValidParam(matcher.task_queue_size > 0, "task_queue_size", "must be positive");
    requireValidParam(matcher.completed_queue_size > 0, "completed_queue_size", "must be positive");
    requireValidParam(matcher.satellite_lru_size > 0, "satellite_lru_size", "must be positive");
    requireValidParam(matcher.match_candidate_limit > 0, "match_candidate_limit", "must be positive");
    requireValidParam(matcher.global_match_candidate_limit > 0,
                      "global_match_candidate_limit", "must be positive");

    requireValidParam(std::isfinite(matcher.association_ttl_sec) && matcher.association_ttl_sec > 0.0,
                      "association_ttl_sec", "must be finite and positive");
    requireValidParam(std::isfinite(matcher.extrinsic_history_sec) && matcher.extrinsic_history_sec > 0.0,
                      "extrinsic_history_sec", "must be finite and positive");

    requireValidParam(matcher.dpl.max_keypoints > 0, "max_keypoints", "must be positive");
    requireValidParam(std::isfinite(matcher.dpl.keypoint_threshold) &&
                          matcher.dpl.keypoint_threshold >= 0.0F &&
                          matcher.dpl.keypoint_threshold <= 1.0F,
                      "keypoint_threshold", "must be in [0, 1]");
    requireValidParam(matcher.dpl.remove_borders >= 0, "remove_borders", "must be non-negative");
    requireValidParam(matcher.dpl.resize_long_edge > 0, "resize_long_edge", "must be positive");
    requireValidParam(std::isfinite(matcher.dpl.match_threshold) &&
                          matcher.dpl.match_threshold >= 0.0F && matcher.dpl.match_threshold <= 1.0F,
                      "lightglue_match_threshold", "must be in [0, 1]");

    requireValidParam(matcher.min_raw_matches >= 4, "min_raw_matches", "must be at least 4");
    requireValidParam(matcher.min_inliers >= 4, "min_inliers", "must be at least 4");
    requireValidParam(matcher.principal_resampling_samples >= 16 &&
                          matcher.principal_resampling_samples <= 256,
                      "principal_resampling_samples", "must be in [16, 256]");
    requireValidParam(std::isfinite(matcher.principal_extrapolation_gate_min_distance_ratio) &&
                          matcher.principal_extrapolation_gate_min_distance_ratio >= 0.0,
                      "principal_extrapolation_gate_min_distance_ratio", "must be finite and non-negative");
    requireValidParam(std::isfinite(matcher.principal_extrapolation_gate_max_model_disagreement_m) &&
                          matcher.principal_extrapolation_gate_max_model_disagreement_m > 0.0,
                      "principal_extrapolation_gate_max_model_disagreement_m", "must be finite and positive");
    requireValidParam(std::isfinite(matcher.min_inlier_ratio) &&
                          matcher.min_inlier_ratio > 0.0 && matcher.min_inlier_ratio <= 1.0,
                      "min_inlier_ratio", "must be in (0, 1]");
    requireValidParam(std::isfinite(matcher.ransac_reprojection_px) &&
                          matcher.ransac_reprojection_px > 0.0,
                      "ransac_reprojection_px", "must be finite and positive");
    requireValidParam(std::isfinite(matcher.max_reprojection_rmse_px) &&
                          matcher.max_reprojection_rmse_px > 0.0,
                      "max_reprojection_rmse_px", "must be finite and positive");
    requireValidParam(std::isfinite(matcher.min_inlier_coverage) &&
                          matcher.min_inlier_coverage >= 0.0 && matcher.min_inlier_coverage <= 1.0,
                      "min_inlier_coverage", "must be in [0, 1]");
    requireValidParam(matcher.yaw_init_min_inliers >= matcher.min_inliers,
                      "yaw_init_min_inliers", "must be >= ~min_inliers");
    requireValidParam(matcher.yaw_init_fast_accept_inliers >= matcher.yaw_init_min_inliers,
                      "yaw_init_fast_accept_inliers", "must be >= ~yaw_init_min_inliers");
    requireValidParam(std::isfinite(matcher.yaw_init_fast_accept_ratio) &&
                          matcher.yaw_init_fast_accept_ratio > 0.0 &&
                          matcher.yaw_init_fast_accept_ratio <= 1.0,
                      "yaw_init_fast_accept_ratio", "must be in (0, 1]");
    requireValidParam(std::isfinite(matcher.yaw_init_min_inlier_ratio) &&
                          matcher.yaw_init_min_inlier_ratio > 0.0 &&
                          matcher.yaw_init_min_inlier_ratio <= 1.0,
                      "yaw_init_min_inlier_ratio", "must be in (0, 1]");
    requireValidParam(std::isfinite(matcher.yaw_init_max_affine_rmse_px) &&
                          matcher.yaw_init_max_affine_rmse_px > 0.0,
                      "yaw_init_max_affine_rmse_px", "must be finite and positive");
    requireValidParam(matcher.yaw_init_required_consistent > 0,
                      "yaw_init_required_consistent", "must be positive");
    requireValidParam(std::isfinite(matcher.yaw_init_max_angle_difference_deg) &&
                          matcher.yaw_init_max_angle_difference_deg > 0.0 &&
                          matcher.yaw_init_max_angle_difference_deg <= 180.0,
                      "yaw_init_max_angle_difference_deg", "must be in (0, 180]");

    requireValidParam(std::isfinite(matcher.map_registration_sigma_m) &&
                          matcher.map_registration_sigma_m >= 0.0,
                      "map_registration_sigma_m", "must be finite and non-negative");
    requireValidParam(std::isfinite(matcher.minimum_sigma_m) && matcher.minimum_sigma_m > 0.0,
                      "minimum_sigma_m", "must be finite and positive");

    requireValidParam(!config_.query_topic.empty(), "query_topic", "must not be empty");
    requireValidParam(!config_.retrieval_topic.empty(), "retrieval_topic", "must not be empty");
    requireValidParam(!config_.extrinsic_topic.empty(), "extrinsic_topic", "must not be empty");
    requireValidParam(!config_.measurement_topic.empty(), "measurement_topic", "must not be empty");
    requireValidParam(config_.visualization_height >= 64,
                      "visualization_height", "must be at least 64");
    requireValidParam(config_.visualization_cache_size > 0,
                      "visualization_cache_size", "must be positive");
    if (config_.publish_visualization)
        requireValidParam(!config_.visualization_topic.empty(),
                          "vpr_combined_image_topic", "must not be empty when visualization is enabled");
}

void LooseVprMatcher::initializeRosInterfaces()
{
    const auto result_qos = rclcpp::QoS(rclcpp::KeepLast(32)).reliable();
    const auto input_qos = rclcpp::QoS(rclcpp::KeepLast(32)).reliable();
    publisher_ = node_->create_publisher<vpr_loose_msgs::msg::LooseVprMeasurement>(
        config_.measurement_topic, result_qos);
    if (config_.publish_visualization)
    {
        combined_image_publisher_ = node_->create_publisher<sensor_msgs::msg::Image>(
            config_.visualization_topic, rclcpp::QoS(rclcpp::KeepLast(2)).reliable());
        loadVisualizationIndex(config_.matcher.satellite_cache_index);
    }
    extrinsic_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        config_.extrinsic_topic, rclcpp::QoS(rclcpp::KeepLast(200)).reliable(),
        std::bind(&LooseVprMatcher::extrinsicCallback, this, std::placeholders::_1));
    query_sub_ = node_->create_subscription<vpr_loose_msgs::msg::LooseVprQuery>(
        config_.query_topic, input_qos,
        std::bind(&LooseVprMatcher::queryCallback, this, std::placeholders::_1));
    retrieval_sub_ = node_->create_subscription<vpr_loose_msgs::msg::LooseVprRetrieval>(
        config_.retrieval_topic, input_qos,
        std::bind(&LooseVprMatcher::retrievalCallback, this, std::placeholders::_1));
    drain_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(2), std::bind(&LooseVprMatcher::drainCompleted, this));
}

void LooseVprMatcher::loadVisualizationIndex(const std::string& index_path)
{
    cv::FileStorage storage(index_path, cv::FileStorage::READ);
    if (!storage.isOpened()) throw std::runtime_error("failed to open visualization cache index: " + index_path);
    const cv::FileNode tiles = storage["tiles"];
    const std::string base = parentDirectory(index_path);
    for (auto it = tiles.begin(); it != tiles.end(); ++it)
    {
        std::string tile_id, image_file;
        (*it)["tile_id"] >> tile_id;
        (*it)["image_file"] >> image_file;
        if (!tile_id.empty() && !image_file.empty())
            satellite_images_[tile_id] = resolvePath(base, image_file);
    }
    if (satellite_images_.empty())
        RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] visualization disabled: cache index has no image_file entries");
}

void LooseVprMatcher::queryCallback(const vpr_loose_msgs::msg::LooseVprQuery::ConstSharedPtr& query)
{
    // store query for visualization if enabled
    if (config_.publish_visualization && query)
    {
        const std::string key = queryKey(query->vio_epoch, query->query_id, query->header.stamp);
        visualization_queries_[key] = query;
        visualization_order_.push_back(key);
        while (visualization_order_.size() > config_.visualization_cache_size)
        {
            visualization_queries_.erase(visualization_order_.front());
            visualization_order_.pop_front();
        }
    }
    core_->ingestQuery(query);
}

void LooseVprMatcher::retrievalCallback(const vpr_loose_msgs::msg::LooseVprRetrieval::ConstSharedPtr& retrieval)
{
    core_->ingestRetrieval(retrieval);
}

void LooseVprMatcher::extrinsicCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& extrinsic)
{
    core_->ingestExtrinsic(extrinsic);
}

void LooseVprMatcher::drainCompleted()
{
    vpr_loose_msgs::msg::LooseVprMeasurement measurement;
    while (core_->tryPopCompleted(&measurement))
    {
        publisher_->publish(measurement);
        if (config_.publish_visualization) publishVisualization(measurement);
    }
}

void LooseVprMatcher::publishVisualization(const vpr_loose_msgs::msg::LooseVprMeasurement& measurement)
{
    if (measurement.tile_id.empty()) return;
    const std::string key = queryKey(measurement.vio_epoch, measurement.query_id, measurement.header.stamp);
    const auto query_it = visualization_queries_.find(key);
    const auto image_it = satellite_images_.find(measurement.tile_id);
    if (query_it == visualization_queries_.end() || image_it == satellite_images_.end()) return;

    cv::Mat raw;
    try
    {
        raw = cv_bridge::toCvCopy(query_it->second->image, sensor_msgs::image_encodings::BGR8)->image;
    }
    catch (const cv_bridge::Exception& error)
    {
        RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] failed to create raw visualization: %s", error.what());
        return;
    }
    if (current_visualization_tile_id_ != measurement.tile_id)
    {
        cv::Mat updated = cv::imread(image_it->second, cv::IMREAD_COLOR);
        if (updated.empty())
        {
            RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] failed to load visualization tile: %s", image_it->second.c_str());
            return;
        }
        current_visualization_tile_id_ = measurement.tile_id;
        current_visualization_image_ = updated;
        RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] updated current satellite visualization tile: %s",
                 current_visualization_tile_id_.c_str());
    }
    cv::Mat matched = current_visualization_image_;

    const bool show_confirmed_rotation = measurement.yaw_initialization_valid &&
        std::isfinite(measurement.initialized_north_rotation_deg);
    const bool query_is_north_up = query_it->second->north_rotation_applied;
    const double display_rotation_deg = query_is_north_up
        ? query_it->second->north_rotation_deg
        : (show_confirmed_rotation ? measurement.initialized_north_rotation_deg
                                   : measurement.applied_rotation_deg);
    ExpandedRotationResult display_rotation;
    std::string rotation_error;
    cv::Mat display_mask(raw.size(), CV_8UC1, cv::Scalar(255));
    try
    {
        display_mask = cv_bridge::toCvCopy(
            query_it->second->valid_mask, sensor_msgs::image_encodings::MONO8)->image;
    }
    catch (const cv_bridge::Exception&)
    {
        // Measurement validation already rejects malformed masks. Keep this
        // debug view best-effort across a restart boundary.
    }
    if (query_is_north_up)
    {
        display_rotation.image = raw.clone();
        display_rotation.valid_mask = display_mask;
        display_rotation.affine = cv::Mat::eye(2, 3, CV_64F);
    }
    else if (!rotateImageExpanded(raw, display_mask, display_rotation_deg, 0,
                                  &display_rotation, &rotation_error))
    {
        RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] failed to rotate visualization query: %s",
                 rotation_error.c_str());
        return;
    }
    cv::Mat north = display_rotation.image;

    raw = resizeToHeight(raw, config_.visualization_height);
    north = resizeToHeight(north, config_.visualization_height);
    matched = resizeToHeight(matched, config_.visualization_height);
    const char* raw_label = query_is_north_up ? "North-up virtual-nadir Query" :
                                               "virtual-nadir Query (pre-yaw)";
    cv::putText(raw, raw_label,
                cv::Point(12, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    std::ostringstream north_label;
    if (query_is_north_up)
        north_label << "Matcher input: Query remap applied " << std::fixed
                    << std::setprecision(1) << display_rotation_deg << "deg";
    else
        north_label << "north rotation=" << std::fixed << std::setprecision(1)
                    << display_rotation_deg << "deg";
    cv::putText(north, north_label.str(), cv::Point(12, 30), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    std::ostringstream rotation_detail;
    rotation_detail << "matcher extra rotation=" << std::fixed << std::setprecision(1)
                    << measurement.applied_rotation_deg << "deg";
    if (show_confirmed_rotation)
    {
        const double residual = std::remainder(
            measurement.initialized_north_rotation_deg - measurement.applied_rotation_deg, 360.0);
        rotation_detail << " residual=" << residual << "deg";
    }
    cv::putText(north, rotation_detail.str(), cv::Point(12, 58), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    std::ostringstream label;
    label << "candidates=" << measurement.candidate_count << " inliers=" << measurement.inlier_count
          << '/' << measurement.raw_match_count << " status=" << static_cast<int>(measurement.status);
    cv::putText(matched, label.str(), cv::Point(12, 30), cv::FONT_HERSHEY_SIMPLEX, 0.65,
                measurement.status == vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID
                    ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255),
                2, cv::LINE_AA);

    cv::Mat combined;
    std::vector<cv::Mat> panels{raw, north, matched};
    cv::hconcat(panels, combined);
    std_msgs::msg::Header header = measurement.header;
    combined_image_publisher_->publish(*
        cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, combined).toImageMsg());
    visualization_queries_.erase(query_it);
}

}  // namespace loose_vpr_matcher
