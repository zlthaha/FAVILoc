#include "loose_vpr_matcher/loose_vpr_matcher_core.h"
#include "loose_vpr_matcher/candidate_cluster_covariance.h"
#include "loose_vpr_matcher/match_geometry.h"
#include "loose_vpr_matcher/query_image_rotation.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numeric>

namespace loose_vpr_matcher
{
namespace
{
float effectiveLightGlueThreshold(const MatcherConfig& config, uint8_t candidate_source)
{
    if (candidate_source !=
        vpr_loose_msgs::msg::LooseVprRetrieval::SOURCE_GLOBAL_RETRIEVAL)
    {
        return config.dpl.match_threshold;
    }
    return std::max(0.05F, 0.75F * config.dpl.match_threshold);
}

double stampSeconds(const builtin_interfaces::msg::Time& stamp)
{
    return static_cast<double>(stamp.sec) + 1.0e-9 * stamp.nanosec;
}

bool sameStamp(const builtin_interfaces::msg::Time& lhs,
               const builtin_interfaces::msg::Time& rhs)
{
    return lhs.sec == rhs.sec && lhs.nanosec == rhs.nanosec;
}

builtin_interfaces::msg::Duration durationMessage(double seconds)
{
    builtin_interfaces::msg::Duration duration;
    if (!std::isfinite(seconds)) return duration;
    const double whole_seconds = std::floor(seconds);
    duration.sec = static_cast<int32_t>(whole_seconds);
    int64_t nanoseconds = static_cast<int64_t>(std::llround(
        (seconds - whole_seconds) * 1.0e9));
    if (nanoseconds >= 1000000000LL)
    {
        ++duration.sec;
        nanoseconds -= 1000000000LL;
    }
    duration.nanosec = static_cast<uint32_t>(nanoseconds);
    return duration;
}

double elapsedSeconds(const std::chrono::steady_clock::time_point& started)
{
    return std::max(0.0, std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started).count());
}

double elapsedMilliseconds(const std::chrono::steady_clock::time_point& started)
{
    return elapsedSeconds(started) * 1000.0;
}

void setNan(vpr_loose_msgs::msg::LooseVprMeasurement* result)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const float fnan = std::numeric_limits<float>::quiet_NaN();
    result->longitude_deg = nan;
    result->latitude_deg = nan;
    result->horizontal_covariance_enu = {nan, nan, nan, nan};
    result->retrieval_score = fnan;
    result->retrieval_margin = fnan;
    result->raw_match_count = 0;
    result->inlier_count = 0;
    result->inlier_ratio = fnan;
    result->reprojection_rmse_px = fnan;
    result->inlier_coverage = fnan;
    result->camera_tilt_deg = fnan;
    result->applied_rotation_deg = nan;
    result->yaw_initialization_valid = false;
    result->initialized_north_rotation_deg = nan;
}

geometry_msgs::msg::Quaternion toMessage(const Eigen::Quaterniond& q)
{
    geometry_msgs::msg::Quaternion message;
    message.x = q.x();
    message.y = q.y();
    message.z = q.z();
    message.w = q.w();
    return message;
}

double tiltDeg(const geometry_msgs::msg::Quaternion& q)
{
    const double n = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    const double x = q.x / n, y = q.y / n;
    const double camera_z_world_z = 1.0 - 2.0 * (x*x + y*y);
    const double cos_tilt = std::max(-1.0, std::min(1.0, -camera_z_world_z));
    return loose_vpr_common::radiansToDegrees(std::acos(cos_tilt));
}

bool betterValidCandidate(const CandidateEvaluation& candidate,
                          const CandidateEvaluation& reference)
{
    if (candidate.principal_support_strong != reference.principal_support_strong)
        return candidate.principal_support_strong;
    if (candidate.principal_local_inlier_count !=
        reference.principal_local_inlier_count)
    {
        return candidate.principal_local_inlier_count >
            reference.principal_local_inlier_count;
    }
    if (candidate.inliers != reference.inliers)
        return candidate.inliers > reference.inliers;
    if (!std::isfinite(reference.rmse_px)) return std::isfinite(candidate.rmse_px);
    return std::isfinite(candidate.rmse_px) &&
        candidate.rmse_px < reference.rmse_px;
}

}  // namespace

LooseVprMatcherCore::LooseVprMatcherCore(const MatcherConfig& config)
    : config_(config),
      satellite_cache_(config.satellite_lru_size),
      backend_(new DplBackend(config.dpl)),
      yaw_initializer_(config.yaw_init_required_consistent,
                       config.yaw_init_max_angle_difference_deg)
{
}

LooseVprMatcherCore::~LooseVprMatcherCore() { stop(); }

bool LooseVprMatcherCore::start(std::string* error)
{
    if (config_.database_id.empty() || config_.satellite_cache_index.empty() ||
        config_.satellite_metadata.empty())
    {
        if (error) *error = "database_id, satellite_cache_index and satellite_metadata are required";
        return false;
    }
    if (config_.association_ttl_sec <= 0.0 || config_.extrinsic_history_sec <= 0.0)
    {
        if (error) *error = "association/extrinsic timing parameters are invalid";
        return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] Loading satellite cache index: %s", config_.satellite_cache_index.c_str());
    if (!satellite_cache_.loadIndex(config_.satellite_cache_index, error)) return false;
    RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] Loading satellite georeference metadata: %s",
             config_.satellite_metadata.c_str());
    if (!satellite_georeference_.load(config_.satellite_metadata, error)) return false;
    // Validate each satellite tile
    for (const std::string& tile_id : satellite_cache_.tileIds())
    {
        int width = 0;
        int height = 0;
        if (!satellite_cache_.getTileDimensions(tile_id, &width, &height) ||
            !satellite_georeference_.validateTile(tile_id, width, height, error))
            return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] Loaded %zu satellite tile records; initializing SuperPoint/LightGlue", satellite_cache_.tileCount());
    if (!backend_->initialize(error)) return false;
    RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] LightGlue output thresholds: prediction=%.3f global=%.3f (same inference, recovery-only score filtering)",
             config_.dpl.match_threshold,
             effectiveLightGlueThreshold(
                 config_, vpr_loose_msgs::msg::LooseVprRetrieval::SOURCE_GLOBAL_RETRIEVAL));
    // candidate diagnostics file is optional, but if specified, open and write header
    if (!config_.candidate_diagnostics_file.empty())
    {
        candidate_diagnostics_stream_.open(
            config_.candidate_diagnostics_file, std::ios::out | std::ios::trunc);
        if (!candidate_diagnostics_stream_.is_open())
        {
            if (error) *error = "failed to open candidate diagnostics file: " +
                config_.candidate_diagnostics_file;
            return false;
        }
        candidate_diagnostics_stream_
            << "# timestamp\tvio_epoch\tquery_id\tsource\tretrieval_rank\ttile_id"
            << "\tretrieval_score\tretrieval_margin\tquery_north_rotation_applied"
            << "\tapplied_rotation_deg\tselected\tstatus"
            << "\traw_matches\tinliers\tinlier_ratio\treprojection_rmse_px"
            << "\tinlier_coverage\tquery_width\tquery_height\tvalid_mask_ratio"
            << "\tprincipal_inside_inlier_hull\tprincipal_hull_signed_distance_px"
            << "\tprincipal_nearest_inlier_distance_px\tprincipal_local_inlier_count"
            << "\tprincipal_local_radius_px\tprincipal_support_strong"
            << "\tprincipal_support_sigma_m\tlegacy_sigma_m"
            << "\tprincipal_resampling_evaluated\tprincipal_resampling_valid"
            << "\tprincipal_resampling_successful_samples\tprincipal_resampling_p95_px"
            << "\tprincipal_model_disagreement_px"
            << "\tprincipal_model_disagreement_m\tprincipal_extrapolation_gate_rejected"
            << "\treprojection_mean_px\treprojection_median_px"
            << "\treprojection_p95_px\treprojection_max_px"
            << "\thomography_jacobian_00_px_per_px"
            << "\thomography_jacobian_01_px_per_px"
            << "\thomography_jacobian_10_px_per_px"
            << "\thomography_jacobian_11_px_per_px"
            << "\tpixel_to_enu_jacobian_ee_m_per_px"
            << "\tpixel_to_enu_jacobian_en_m_per_px"
            << "\tpixel_to_enu_jacobian_ne_m_per_px"
            << "\tpixel_to_enu_jacobian_nn_m_per_px"
            << "\tquery_to_enu_jacobian_ee_m_per_px"
            << "\tquery_to_enu_jacobian_en_m_per_px"
            << "\tquery_to_enu_jacobian_ne_m_per_px"
            << "\tquery_to_enu_jacobian_nn_m_per_px"
            << "\tprojection_covariance_px_ee_m2"
            << "\tprojection_covariance_px_en_m2"
            << "\tprojection_covariance_px_nn_m2"
            << "\tlongitude_deg\tlatitude_deg\tsigma_m"
            << "\tprojection_covariance_valid\tcovariance_fallback_used"
            << "\tsigma_minor_m\tcovariance_ee_m2\tcovariance_en_m2\tcovariance_nn_m2"
            << "\tcluster_valid_candidate_count\tcandidate_cluster_count"
            << "\tselected_cluster_size\tselected_cluster_spread_m"
            << "\tnearest_competing_cluster_distance_m"
            << "\tcluster_added_covariance_ee_m2"
            << "\tcluster_added_covariance_en_m2"
            << "\tcluster_added_covariance_nn_m2"
            << "\tselected_clustered_sigma_m"
            << "\tyaw_estimate_valid\tyaw_correction_deg\tyaw_affine_rmse_px"
            << "\tqueue_wait_ms\tpreprocess_ms\tsuperpoint_ms\ttile_load_ms"
            << "\tfeature_normalization_ms\tlightglue_ms\tgeometry_ms\ttask_total_ms"
            << "\ttask_queue_depth\tcandidate_count\trotation_count\tcache_hit"
            << "\teffective_lightglue_threshold\n";
        candidate_diagnostics_stream_.flush();
        RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] Candidate diagnostics: %s",
                 config_.candidate_diagnostics_file.c_str());
    }
    // Raw point diagnostics are optional and independent from candidate TSV.
    if (!config_.raw_match_diagnostics_file.empty())
    {
        raw_match_diagnostics_stream_.open(
            config_.raw_match_diagnostics_file, std::ios::out | std::ios::trunc);
        if (!raw_match_diagnostics_stream_.is_open())
        {
            if (error) *error = "failed to open raw match diagnostics file: " +
                config_.raw_match_diagnostics_file;
            return false;
        }
        raw_match_diagnostics_stream_
            << "timestamp\tvio_epoch\tquery_id\tsource\tretrieval_rank"
            << "\ttile_id\tcandidate_evaluation_index\tapplied_rotation_deg"
            << "\tselected\tstatus\tmatch_index\tquery_feature_index"
            << "\tsatellite_feature_index\tlightglue_score\tquery_x_px"
            << "\tquery_y_px\tsatellite_x_px\tsatellite_y_px\ttransformed_x_px"
            << "\ttransformed_y_px\tresidual_x_px\tresidual_y_px\tresidual_norm_px"
            << "\ttransformed_inlier\tquery_principal_x_px\tquery_principal_y_px"
            << "\tmapped_principal_x_px\tmapped_principal_y_px\tsatellite_width"
            << "\tsatellite_height\tquery_width\tquery_height\th00\th01\th02"
            << "\th10\th11\th12\th20\th21\th22"
            << "\tpixel_to_enu_00_m_per_px\tpixel_to_enu_01_m_per_px"
            << "\tpixel_to_enu_10_m_per_px\tpixel_to_enu_11_m_per_px"
            << "\tlongitude_deg\tlatitude_deg\thomography_valid\ttransformed_valid\n";
        raw_match_diagnostics_stream_.flush();
        RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] Raw match diagnostics: %s",
                 config_.raw_match_diagnostics_file.c_str());
    }
    // Start worker thread
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = true;
    worker_ = std::thread(&LooseVprMatcherCore::workerLoop, this);
    return true;
}

void LooseVprMatcherCore::stop()
{
    { std::lock_guard<std::mutex> lock(mutex_); if (!running_) return; running_ = false; }
    task_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    if (candidate_diagnostics_stream_.is_open())
    {
        candidate_diagnostics_stream_.flush();
        candidate_diagnostics_stream_.close();
    }
    if (raw_match_diagnostics_stream_.is_open())
    {
        raw_match_diagnostics_stream_.flush();
        raw_match_diagnostics_stream_.close();
    }
}

bool LooseVprMatcherCore::Key::operator==(const Key& other) const
{
    return version == other.version && epoch == other.epoch && query_id == other.query_id &&
           stamp_sec == other.stamp_sec && stamp_nsec == other.stamp_nsec;
}

size_t LooseVprMatcherCore::KeyHash::operator()(const Key& key) const
{
    size_t h = key.version;
    h = h * 1315423911u + key.epoch;
    h = h * 1315423911u + static_cast<size_t>(key.query_id);
    h = h * 1315423911u + key.stamp_sec;
    return h * 1315423911u + key.stamp_nsec;
}

LooseVprMatcherCore::Key LooseVprMatcherCore::keyFromQuery(const vpr_loose_msgs::msg::LooseVprQuery& query)
{
    return {query.contract_version, query.vio_epoch, query.query_id,
            static_cast<uint32_t>(query.header.stamp.sec), query.header.stamp.nanosec};
}

LooseVprMatcherCore::Key LooseVprMatcherCore::keyFromRetrieval(const vpr_loose_msgs::msg::LooseVprRetrieval& retrieval)
{
    return {retrieval.contract_version, retrieval.vio_epoch, retrieval.query_id,
            static_cast<uint32_t>(retrieval.header.stamp.sec), retrieval.header.stamp.nanosec};
}

void LooseVprMatcherCore::synchronizeEpoch(uint32_t epoch)
{
    bool reset_satellite_tile = false;
    if (!has_epoch_)
    {
        current_epoch_ = epoch;
        has_epoch_ = true;
        query_cache_.clear(); retrieval_cache_.clear(); tasks_.clear(); completed_.clear();
        yaw_initializer_.reset();
        reset_satellite_tile = true;
    }
    else if (epoch > current_epoch_)
    {
        current_epoch_ = epoch;
        query_cache_.clear(); retrieval_cache_.clear(); extrinsic_history_.clear();
        tasks_.clear(); completed_.clear();
        yaw_initializer_.reset();
        reset_satellite_tile = true;
    }
    if (reset_satellite_tile)
    {
        std::lock_guard<std::mutex> tile_lock(satellite_tile_mutex_);
        current_satellite_tile_id_.clear();
        current_satellite_tile_.reset();
    }
}

bool LooseVprMatcherCore::confirmYawInitialization(uint32_t epoch, uint64_t query_id,
                                                   double estimate_deg, double camera_yaw_deg,
                                                   double* confirmed_deg,
                                                   int* confirmation_count)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_epoch_ || epoch != current_epoch_)
        return false;
    return yaw_initializer_.confirm(query_id, estimate_deg, camera_yaw_deg,
                                    confirmed_deg, confirmation_count);
}

void LooseVprMatcherCore::expireAssociations()
{
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    const auto stale = [this, &now](const auto& entry) {
        return std::chrono::duration<double>(now - entry.second.received).count() >
            config_.association_ttl_sec;
    };
    for (auto it = query_cache_.begin(); it != query_cache_.end(); )
    {
        if (!stale(*it))
        {
            ++it;
            continue;
        }
        const auto retrieval_it = retrieval_cache_.find(it->first);
        if (retrieval_it != retrieval_cache_.end())
        {
            const std::chrono::steady_clock::time_point started = retrieval_it->second.received > it->second.received
                ? retrieval_it->second.received : it->second.received;
            // if the completed queue is full, pop the oldest measurement to make room for the new one
            if (completed_.size() >= config_.completed_queue_size) completed_.pop_front();
            // create a failure measurement for the expired association
            completed_.push_back(makeFailure(*it->second.message, retrieval_it->second.message.get(),
                vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_NO_EXTRINSIC, started));
            retrieval_cache_.erase(retrieval_it);
            RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] query/retrieval expired while waiting for online B<-C extrinsic");
        }
        it = query_cache_.erase(it);
    }

    // remove stale retrievals that have no associated query
    for (auto it = retrieval_cache_.begin(); it != retrieval_cache_.end(); ) it = stale(*it) ? retrieval_cache_.erase(it) : std::next(it);
}

vpr_loose_msgs::msg::LooseVprMeasurement LooseVprMatcherCore::makeFailure(const vpr_loose_msgs::msg::LooseVprQuery& query,
                                                                      const vpr_loose_msgs::msg::LooseVprRetrieval* retrieval,
                                                                      uint8_t status, const std::chrono::steady_clock::time_point& started) const
{
    vpr_loose_msgs::msg::LooseVprMeasurement result;
    result.header.stamp = query.header.stamp;
    result.header.frame_id = query.image.header.frame_id;
    result.contract_version = query.contract_version;
    result.vio_epoch = query.vio_epoch;
    result.query_id = query.query_id;
    result.status = status;
    result.candidate_source = retrieval ? retrieval->candidate_source
                                        : vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_UNKNOWN;
    result.fused_prediction_valid = retrieval && retrieval->fused_prediction_valid;
    result.fused_prediction_east_m = retrieval ? retrieval->fused_prediction_east_m
                                               : std::numeric_limits<double>::quiet_NaN();
    result.fused_prediction_north_m = retrieval ? retrieval->fused_prediction_north_m
                                                : std::numeric_limits<double>::quiet_NaN();
    result.predicted_tile_id = retrieval ? retrieval->predicted_tile_id : "";
    result.predicted_tile_distance_m = retrieval ? retrieval->predicted_tile_distance_m
                                                 : std::numeric_limits<double>::quiet_NaN();
    result.processing_time = durationMessage(elapsedSeconds(started));
    result.database_id = retrieval ? retrieval->database_id : config_.database_id;
    result.vpr_config_id = retrieval ? retrieval->vpr_config_id : "";
    result.tile_id.clear();
    result.covariance_type = vpr_loose_msgs::msg::LooseVprMeasurement::COVARIANCE_UNKNOWN;
    setNan(&result);
    return result;
}

void LooseVprMatcherCore::ingestQuery(const vpr_loose_msgs::msg::LooseVprQuery::ConstSharedPtr& query)
{
    // A null shared pointer has neither an association identity nor an image
    // that the matcher can preserve.
    if (!query) return;

    // Epoch state, association caches, extrinsic history, and task/result
    // queues form one state machine. The helpers below assume this mutex is
    // already held.
    std::lock_guard<std::mutex> lock(mutex_);

    // An older-epoch Query may arrive asynchronously after a VIO reset. It
    // must not reset or associate with the current VIO-world state.
    if (has_epoch_ && query->vio_epoch < current_epoch_) return;

    // Establish the first epoch, or clear all previous-epoch association/task
    // state when this Query belongs to a strictly newer VIO epoch.
    synchronizeEpoch(query->vio_epoch);

    // Remove entries whose monotonic receive age exceeds association_ttl_sec.
    // A complete Query/Retrieval pair produces STATUS_NO_EXTRINSIC when it
    // expires; an unmatched Query or Retrieval is discarded silently.
    expireAssociations();

    // Exact association requires contract version, VIO epoch, Query ID, and
    // the complete image timestamp to match the Retrieval.
    const Key key = keyFromQuery(*query);

    // Cache the shared message with its monotonic arrival time. Re-receiving
    // the exact same key replaces the Query and restarts its TTL.
    query_cache_[key] = {query, std::chrono::steady_clock::now()};

    // Enforce a hard memory bound after TTL cleanup. query_cache_ is an
    // unordered_map, so begin() is not guaranteed to be the oldest entry;
    // overflow eviction is an arbitrary fallback, not an age-ordered policy.
    while (query_cache_.size() > config_.association_cache_size) query_cache_.erase(query_cache_.begin());

    // Consume the pair immediately if its Retrieval is already cached. A
    // successful Retrieval also needs an exact-stamp online B<-C extrinsic;
    // otherwise the pair remains cached for a later extrinsic/input retry.
    tryAssociate(key);
}

void LooseVprMatcherCore::ingestRetrieval(const vpr_loose_msgs::msg::LooseVprRetrieval::ConstSharedPtr& retrieval)
{
    if (!retrieval) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_epoch_ && retrieval->vio_epoch < current_epoch_) return;
    synchronizeEpoch(retrieval->vio_epoch);
    expireAssociations();
    const Key key = keyFromRetrieval(*retrieval);
    retrieval_cache_[key] = {retrieval, std::chrono::steady_clock::now()};
    while (retrieval_cache_.size() > config_.association_cache_size) retrieval_cache_.erase(retrieval_cache_.begin());
    tryAssociate(key);
}

void LooseVprMatcherCore::ingestExtrinsic(const nav_msgs::msg::Odometry::ConstSharedPtr& extrinsic)
{
    if (!extrinsic || (extrinsic->header.stamp.sec == 0 &&
                       extrinsic->header.stamp.nanosec == 0)) return;
    const Eigen::Vector3d translation(extrinsic->pose.pose.position.x,
                                      extrinsic->pose.pose.position.y,
                                      extrinsic->pose.pose.position.z);
    Eigen::Quaterniond orientation(extrinsic->pose.pose.orientation.w,
                                   extrinsic->pose.pose.orientation.x,
                                   extrinsic->pose.pose.orientation.y,
                                   extrinsic->pose.pose.orientation.z);
    if (!translation.allFinite() ||
        !loose_vpr_common::isNormalizedQuaternion(orientation))
    {
        RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] ignore invalid online B<-C extrinsic");
        return;
    }
    orientation.normalize();

    std::lock_guard<std::mutex> lock(mutex_);
    if (!extrinsic_history_.empty() &&
        stampSeconds(extrinsic->header.stamp) < stampSeconds(extrinsic_history_.back().stamp))
    {
        RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] extrinsic timestamp moved backwards; clearing extrinsic history");
        extrinsic_history_.clear();
    }
    if (!extrinsic_history_.empty() &&
        sameStamp(extrinsic->header.stamp, extrinsic_history_.back().stamp))
    {
        extrinsic_history_.back() = {extrinsic->header.stamp, translation, orientation, 0.0};
    }
    else
    {
        extrinsic_history_.push_back({extrinsic->header.stamp, translation, orientation, 0.0});
    }
    while (!extrinsic_history_.empty() &&
           stampSeconds(extrinsic->header.stamp) -
                   stampSeconds(extrinsic_history_.front().stamp) > config_.extrinsic_history_sec)
    {
        extrinsic_history_.pop_front();
    }

    expireAssociations();
    std::vector<Key> pending_keys;
    pending_keys.reserve(query_cache_.size());
    for (const auto& entry : query_cache_) pending_keys.push_back(entry.first);
    for (const Key& key : pending_keys) tryAssociate(key);
}

bool LooseVprMatcherCore::resolveExtrinsic(const builtin_interfaces::msg::Time& stamp, ExtrinsicSample* resolved) const
{
    if (!resolved || extrinsic_history_.empty()) return false;
    for (const ExtrinsicSample& sample : extrinsic_history_)
    {
        if (sameStamp(sample.stamp, stamp))
        {
            *resolved = sample;
            resolved->time_error_sec = 0.0;
            return true;
        }
    }
    return false;
}

void LooseVprMatcherCore::tryAssociate(const Key& key)
{
    const auto query_it = query_cache_.find(key);
    const auto retrieval_it = retrieval_cache_.find(key);
    // if either the query or retrieval is missing, we cannot associate them yet
    if (query_it == query_cache_.end() || retrieval_it == retrieval_cache_.end()) return;
    const auto query = query_it->second.message;
    const auto retrieval = retrieval_it->second.message;
    const std::chrono::steady_clock::time_point queued = std::chrono::steady_clock::now();
    // if the retrieval indicates a failure, we can immediately produce a failed measurement
    if (retrieval->status != vpr_loose_msgs::msg::LooseVprRetrieval::STATUS_SUCCESS)
    {
        query_cache_.erase(query_it);
        retrieval_cache_.erase(retrieval_it);
        const uint8_t status = retrieval->status == vpr_loose_msgs::msg::LooseVprRetrieval::STATUS_NO_CANDIDATE
            ? vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_NO_RETRIEVAL_CANDIDATE
            : vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_INVALID_QUERY;
        if (completed_.size() >= config_.completed_queue_size) completed_.pop_front();
        completed_.push_back(makeFailure(*query, retrieval.get(), status, queued));
        return;
    }
    ExtrinsicSample extrinsic;
    // if extrinsic is missing, we cannot process the pair yet
    if (!resolveExtrinsic(query->header.stamp, &extrinsic)) return;
    query_cache_.erase(query_it);
    retrieval_cache_.erase(retrieval_it);
    // if the task queue is full, pop the oldest task to make room for the new one
    if (tasks_.size() >= config_.task_queue_size)
    {
        const Task dropped = tasks_.front();
        tasks_.pop_front();
        if (completed_.size() >= config_.completed_queue_size) completed_.pop_front();
        completed_.push_back(makeFailure(*dropped.query, dropped.retrieval.get(),
                                         vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_INTERNAL_ERROR, dropped.queued));
    }
    const size_t queue_depth = tasks_.size() + 1;
    // enqueue the new task and notify the worker thread
    tasks_.push_back({query, retrieval, extrinsic, queued, queue_depth});
    task_cv_.notify_one();
}

void LooseVprMatcherCore::enqueueCompleted(vpr_loose_msgs::msg::LooseVprMeasurement&& measurement)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (completed_.size() >= config_.completed_queue_size) completed_.pop_front();
    completed_.push_back(std::move(measurement));
}

bool LooseVprMatcherCore::tryPopCompleted(vpr_loose_msgs::msg::LooseVprMeasurement* measurement)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!measurement || completed_.empty()) return false;
    *measurement = completed_.front();
    completed_.pop_front();
    return true;
}

void LooseVprMatcherCore::workerLoop()
{
    while (true)
    {
        Task task;
        { std::unique_lock<std::mutex> lock(mutex_);
          task_cv_.wait(lock, [this] { return !running_ || !tasks_.empty(); });
          if (!running_ && tasks_.empty())
          {
              lock.unlock();
              logPerformanceSummary(true);
              return;
          }
          task = tasks_.front(); tasks_.pop_front(); }
        TaskPerformance performance;
        performance.processing_started = std::chrono::steady_clock::now();
        performance.queue_wait_ms = elapsedMilliseconds(task.queued);
        performance.task_queue_depth = task.queue_depth;
        auto measurement = processTask(task, &performance);
        performance.task_total_ms = elapsedMilliseconds(performance.processing_started);
        recordPerformance(performance);
        enqueueCompleted(std::move(measurement));
    }
}

std::shared_ptr<const SatelliteTile> LooseVprMatcherCore::currentSatelliteTile(
    const std::string& tile_id, std::string* error, bool* cache_hit)
{
    if (cache_hit) *cache_hit = false;
    std::lock_guard<std::mutex> lock(satellite_tile_mutex_);
    if (current_satellite_tile_ && current_satellite_tile_id_ == tile_id)
    {
        if (cache_hit) *cache_hit = true;
        return current_satellite_tile_;
    }

    const auto tile = satellite_cache_.loadTile(tile_id, error, cache_hit);
    if (!tile) return nullptr;
    current_satellite_tile_id_ = tile_id;
    current_satellite_tile_ = tile;
    RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] updated current satellite feature tile: %s",
             current_satellite_tile_id_.c_str());
    return current_satellite_tile_;
}

void LooseVprMatcherCore::recordPerformance(const TaskPerformance& performance)
{
    PerformanceSummary& summary = performance_summary_;
    ++summary.task_count;
    summary.queue_wait_ms += performance.queue_wait_ms;
    summary.preprocess_ms += performance.preprocess_ms;
    summary.superpoint_ms += performance.superpoint_ms;
    summary.tile_load_ms += performance.tile_load_ms;
    summary.feature_normalization_ms += performance.feature_normalization_ms;
    summary.lightglue_ms += performance.lightglue_ms;
    summary.geometry_ms += performance.geometry_ms;
    summary.task_total_ms += performance.task_total_ms;
    summary.max_queue_wait_ms = std::max(summary.max_queue_wait_ms, performance.queue_wait_ms);
    summary.max_task_total_ms = std::max(summary.max_task_total_ms, performance.task_total_ms);
    summary.max_task_queue_depth = std::max(summary.max_task_queue_depth,
                                             performance.task_queue_depth);
    summary.candidate_count += static_cast<size_t>(std::max(0, performance.candidate_count));
    summary.rotation_count += static_cast<size_t>(std::max(0, performance.rotation_count));
    summary.tile_load_count += performance.tile_load_count;
    summary.cache_hit_count += performance.cache_hit_count;
    logPerformanceSummary(false);
}

void LooseVprMatcherCore::logPerformanceSummary(bool force)
{
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    if (performance_summary_.task_count == 0) return;
    if (last_performance_log_ == std::chrono::steady_clock::time_point{})
    {
        last_performance_log_ = now;
        if (!force) return;
    }
    if (!force && std::chrono::duration<double>(now - last_performance_log_).count() < 10.0) return;

    const PerformanceSummary& summary = performance_summary_;
    const double count = static_cast<double>(summary.task_count);
    const double cache_hit_percent = summary.tile_load_count > 0
        ? 100.0 * static_cast<double>(summary.cache_hit_count) /
          static_cast<double>(summary.tile_load_count)
        : 0.0;
    RCLCPP_INFO(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher][Perf] n=%zu avg_ms(queue=%.2f preprocess=%.2f "
             "superpoint=%.2f tile_load=%.2f normalization=%.2f lightglue=%.2f "
             "geometry=%.2f task=%.2f) max_ms(queue=%.2f task=%.2f) "
             "max_queue_depth=%zu avg_candidates=%.2f avg_rotations=%.2f "
             "cache_hits=%zu/%zu(%.1f%%)",
             summary.task_count,
             summary.queue_wait_ms / count, summary.preprocess_ms / count,
             summary.superpoint_ms / count, summary.tile_load_ms / count,
             summary.feature_normalization_ms / count, summary.lightglue_ms / count,
             summary.geometry_ms / count, summary.task_total_ms / count,
             summary.max_queue_wait_ms, summary.max_task_total_ms,
             summary.max_task_queue_depth,
             static_cast<double>(summary.candidate_count) / count,
             static_cast<double>(summary.rotation_count) / count,
             summary.cache_hit_count, summary.tile_load_count, cache_hit_percent);
    performance_summary_ = PerformanceSummary{};
    last_performance_log_ = now;
}

vpr_loose_msgs::msg::LooseVprMeasurement LooseVprMatcherCore::processTask(
    const Task& task, TaskPerformance* performance)
{
    // 1. Initialize task timing.
    TaskPerformance fallback_performance;
    if (!performance)
    {
        fallback_performance.processing_started = std::chrono::steady_clock::now();
        performance = &fallback_performance;
    }
    else if (performance->processing_started == std::chrono::steady_clock::time_point{})
    {
        performance->processing_started = std::chrono::steady_clock::now();
    }
    const auto& query = *task.query;
    const auto& retrieval = *task.retrieval;
    // 2. Build failure results with the associated extrinsic.
    const auto taskFailure = [this, &task, &query, &retrieval](uint8_t status) {
        auto result = makeFailure(query, &retrieval, status, task.queued);
        result.extrinsic_valid = true;
        result.extrinsic_stamp = task.extrinsic.stamp;
        result.extrinsic_time_error = durationMessage(task.extrinsic.time_error_sec);
        result.body_to_camera.translation.x = task.extrinsic.translation_bc.x();
        result.body_to_camera.translation.y = task.extrinsic.translation_bc.y();
        result.body_to_camera.translation.z = task.extrinsic.translation_bc.z();
        result.body_to_camera.rotation = toMessage(task.extrinsic.orientation_bc);
        return result;
    };

    // 3. Validate the Query/Retrieval contract and prediction context.
    if (query.contract_version != vpr_loose_msgs::msg::LooseVprQuery::CONTRACT_VERSION ||
        retrieval.contract_version != query.contract_version ||
        !sameStamp(retrieval.header.stamp, query.header.stamp) ||
        !sameStamp(query.image.header.stamp, query.header.stamp) ||
        !sameStamp(query.camera_info.header.stamp, query.header.stamp) ||
        query.image.header.frame_id.empty() ||
        query.camera_info.header.frame_id != query.image.header.frame_id ||
        retrieval.database_id != config_.database_id || retrieval.tile_ids.size() != retrieval.scores.size() ||
        retrieval.north_rotation_valid != query.north_rotation_valid ||
        retrieval.north_rotation_applied != query.north_rotation_applied ||
        retrieval.north_rotation_source != query.north_rotation_source ||
        std::abs(retrieval.north_rotation_deg - query.north_rotation_deg) > 1e-9 ||
        (retrieval.status == vpr_loose_msgs::msg::LooseVprRetrieval::STATUS_SUCCESS &&
         retrieval.candidate_source != vpr_loose_msgs::msg::LooseVprRetrieval::SOURCE_GLOBAL_RETRIEVAL &&
         retrieval.candidate_source != vpr_loose_msgs::msg::LooseVprRetrieval::SOURCE_FUSED_POSITION_PREDICTION) ||
        (retrieval.fused_prediction_valid &&
         (!std::isfinite(retrieval.fused_prediction_east_m) ||
          !std::isfinite(retrieval.fused_prediction_north_m) ||
          !std::isfinite(retrieval.predicted_tile_distance_m) ||
          retrieval.predicted_tile_distance_m < 0.0 || retrieval.predicted_tile_id.empty())) ||
        (retrieval.candidate_source == vpr_loose_msgs::msg::LooseVprRetrieval::SOURCE_FUSED_POSITION_PREDICTION &&
         (!retrieval.fused_prediction_valid || retrieval.tile_ids.empty() ||
          retrieval.tile_ids.front() != retrieval.predicted_tile_id)) ||
        !std::isfinite(query.north_rotation_deg) || query.north_rotation_deg < -180.0 ||
        query.north_rotation_deg > 180.0 ||
        !query.image_is_rectified ||
        (!query.image_is_virtual_nadir && !config_.allow_raw_query_diagnostics) ||
        (query.north_rotation_applied &&
         !query.north_rotation_valid) ||
        !sameStamp(query.valid_mask.header.stamp, query.header.stamp) ||
        query.valid_mask.header.frame_id != query.image.header.frame_id ||
        (query.north_rotation_valid &&
         query.north_rotation_source != vpr_loose_msgs::msg::LooseVprQuery::ROTATION_SOURCE_PRIOR &&
         query.north_rotation_source != vpr_loose_msgs::msg::LooseVprQuery::ROTATION_SOURCE_MATCHER) ||
        (!query.north_rotation_valid &&
         (query.north_rotation_source != vpr_loose_msgs::msg::LooseVprQuery::ROTATION_SOURCE_NONE ||
          std::abs(query.north_rotation_deg) > 1e-9)))
        return taskFailure(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_INVALID_QUERY);

    // 4. Resolve camera attitude for diagnostics and yaw initialization. The
    // Query has already removed roll/pitch through its virtual-nadir remap, so
    // source-camera tilt is not an acceptance gate.
    const bool query_attitude_valid = query.body_attitude_valid &&
        loose_vpr_common::isNormalizedQuaternion(query.q_vins_body);
    if ((!query_attitude_valid && !config_.allow_raw_query_diagnostics) ||
        !loose_vpr_common::isNormalizedQuaternion(task.extrinsic.orientation_bc))
        return taskFailure(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_LOW_GEOMETRIC_QUALITY);
    Eigen::Quaterniond orientation_vb = query_attitude_valid
        ? Eigen::Quaterniond(query.q_vins_body.w, query.q_vins_body.x,
                             query.q_vins_body.y, query.q_vins_body.z)
        : Eigen::Quaterniond::Identity();
    orientation_vb.normalize();
    const Eigen::Quaterniond orientation_vc = (orientation_vb * task.extrinsic.orientation_bc).normalized();
    const double camera_yaw_deg = loose_vpr_common::normalizeAngleDegrees(
        loose_vpr_common::quaternionYawDegrees(orientation_vc));
    const geometry_msgs::msg::Quaternion q_vins_camera = toMessage(orientation_vc);
    const double tilt = tiltDeg(q_vins_camera);

    // 5. Decode Query's rectified virtual view and optionally enhance it.
    cv::Mat rectified_image, rectified_valid_mask, rectified_camera_matrix;
    std::string backend_error;
    std::chrono::steady_clock::time_point stage_started = std::chrono::steady_clock::now();
    const bool rectified = loadQueryGeometry(
        query, &rectified_image, &rectified_valid_mask,
        &rectified_camera_matrix, &backend_error,
        config_.allow_raw_query_diagnostics);
    performance->preprocess_ms += elapsedMilliseconds(stage_started);
    if (!rectified)
        return taskFailure(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_INVALID_QUERY);
    if (config_.query_clahe_enabled)
    {
        stage_started = std::chrono::steady_clock::now();
        // Apply the legacy query-only illumination normalization before any
        // north rotation. This runs once per query and prevents rotation
        // padding from affecting CLAHE's local histograms.
        cv::Mat gray;
        if (rectified_image.channels() == 1)
            gray = rectified_image;
        else if (rectified_image.channels() == 3)
            cv::cvtColor(rectified_image, gray, cv::COLOR_BGR2GRAY);
        else if (rectified_image.channels() == 4)
            cv::cvtColor(rectified_image, gray, cv::COLOR_BGRA2GRAY);
        else
            return taskFailure(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_INVALID_QUERY);
        if (gray.depth() != CV_8U) gray.convertTo(gray, CV_8U);
        // Neutralize remap/IPM padding before CLAHE builds local histograms;
        // the mask is still applied again after SuperPoint extraction.
        const double valid_mean = cv::mean(gray, rectified_valid_mask)[0];
        gray.setTo(cv::Scalar(valid_mean), rectified_valid_mask == 0);
        cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
        cv::Mat enhanced;
        clahe->apply(gray, enhanced);
        rectified_image = enhanced;
        performance->preprocess_ms += elapsedMilliseconds(stage_started);
    }

    // 6. Configure candidate and North-rotation search.
    CandidateEvaluation best;
    bool have_best = false;
    double best_applied_rotation_deg = 0.0;
    struct CandidateDiagnostic
    {
        CandidateEvaluation evaluation;
        double applied_rotation_deg = 0.0;
        float retrieval_score = std::numeric_limits<float>::quiet_NaN();
        double tile_load_ms = 0.0;
        double feature_normalization_ms = 0.0;
        double lightglue_ms = 0.0;
        double geometry_ms = 0.0;
        bool cache_hit = false;
        int query_width = 0;
        int query_height = 0;
        double valid_mask_ratio = 0.0;
        CandidatePointDiagnostics point_diagnostics;
    };
    std::vector<CandidateDiagnostic> candidate_diagnostics;
    size_t best_diagnostic_index = std::numeric_limits<size_t>::max();
    const int configured_candidate_limit =
        retrieval.candidate_source == vpr_loose_msgs::msg::LooseVprRetrieval::SOURCE_GLOBAL_RETRIEVAL
        ? config_.global_match_candidate_limit : config_.match_candidate_limit;
    const int candidate_limit = std::min<int>(configured_candidate_limit, retrieval.tile_ids.size());
    const float lightglue_threshold =
        effectiveLightGlueThreshold(config_, retrieval.candidate_source);
    int attempted_candidate_count = 0;
    std::vector<bool> candidate_attempted(candidate_limit, false);
    const std::vector<double> rotations = matcherRotationCandidates(
        query.north_rotation_valid, query.north_rotation_applied,
        loose_vpr_common::normalizeAngleDegrees(query.north_rotation_deg),
        config_.yaw_init_sweep_enabled);

    // 7. Rotate the Query and extract valid-region SuperPoint features.
    for (size_t rotation_index = 0; rotation_index < rotations.size(); ++rotation_index)
    {
        ++performance->rotation_count;
        const double applied_rotation_deg = rotations[rotation_index];
        ExpandedRotationResult rotation;
        stage_started = std::chrono::steady_clock::now();
        bool rotated = true;
        if (query.north_rotation_applied)
        {
            // Preserve the Query pixels: only shrink the validity mask by the
            // configured SuperPoint border, without another image resampling.
            rotation.image = rectified_image;
            rotation.valid_mask = rectified_valid_mask.clone();
            rotation.affine = cv::Mat::eye(2, 3, CV_64F);
            if (config_.dpl.remove_borders > 0)
            {
                const int kernel_size = 2 * config_.dpl.remove_borders + 1;
                const cv::Mat kernel = cv::getStructuringElement(
                    cv::MORPH_RECT, cv::Size(kernel_size, kernel_size));
                cv::erode(rotation.valid_mask, rotation.valid_mask, kernel,
                          cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
            }
        }
        else
        {
            rotated = rotateImageExpanded(
                rectified_image, rectified_valid_mask, applied_rotation_deg,
                config_.dpl.remove_borders, &rotation, &backend_error);
        }
        performance->preprocess_ms += elapsedMilliseconds(stage_started);
        if (!rotated)
        {
            RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] query rotation %.1fdeg failed: %s",
                     applied_rotation_deg, backend_error.c_str());
            continue;
        }
        cv::Mat camera_matrix;
        stage_started = std::chrono::steady_clock::now();
        const bool principal_point_transformed = transformCameraPrincipalPoint(
            rectified_camera_matrix, rotation.affine, &camera_matrix, &backend_error);
        performance->preprocess_ms += elapsedMilliseconds(stage_started);
        if (!principal_point_transformed)
        {
            RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] camera principal-point rotation %.1fdeg failed: %s",
                     applied_rotation_deg, backend_error.c_str());
            continue;
        }
        const cv::Mat& image = rotation.image;
        const double valid_mask_ratio =
            static_cast<double>(cv::countNonZero(rotation.valid_mask)) /
            std::max<size_t>(1, rotation.valid_mask.total());
        FeatureMatrix query_features;
        stage_started = std::chrono::steady_clock::now();
        const bool extracted = backend_->extract(
            image, rotation.valid_mask, &query_features, &backend_error);
        performance->superpoint_ms += elapsedMilliseconds(stage_started);
        if (!extracted)
        {
            RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] SuperPoint failed at rotation %.1fdeg: %s",
                     applied_rotation_deg, backend_error.c_str());
            continue;
        }

        // 8. Match each tile, verify its geometry, and retain the best result.
        for (int ci = 0; ci < candidate_limit; ++ci)
        {
            std::string cache_error;
            bool cache_hit = false;
            stage_started = std::chrono::steady_clock::now();
            const auto tile = currentSatelliteTile(
                retrieval.tile_ids[ci], &cache_error, &cache_hit);
            const double tile_load_ms = elapsedMilliseconds(stage_started);
            performance->tile_load_ms += tile_load_ms;
            ++performance->tile_load_count;
            if (cache_hit) ++performance->cache_hit_count;
            if (!tile)
            {
                RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] Failed to load candidate tile %s: %s",
                         retrieval.tile_ids[ci].c_str(), cache_error.c_str());
                continue;
            }
            if (!candidate_attempted[ci])
            {
                candidate_attempted[ci] = true;
                ++attempted_candidate_count;
            }
            std::vector<std::pair<int, int>> matches;
            std::vector<float> scores;
            DplMatchTiming match_timing;
            if (!backend_->match(query_features, image.cols, image.rows,
                                 tile->features, tile->width, tile->height,
                                 lightglue_threshold,
                                 &matches, &scores, &backend_error, &match_timing))
            {
                performance->feature_normalization_ms += match_timing.feature_normalization_ms;
                performance->lightglue_ms += match_timing.lightglue_ms;
                RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] Local matching failed for tile %s at %.1fdeg: %s",
                         tile->tile_id.c_str(), applied_rotation_deg, backend_error.c_str());
                continue;
            }
            performance->feature_normalization_ms += match_timing.feature_normalization_ms;
            performance->lightglue_ms += match_timing.lightglue_ms;
            CandidateDiagnostic diagnostic;
            stage_started = std::chrono::steady_clock::now();
            CandidateEvaluation candidate = evaluateCandidate(
                query, image, camera_matrix, query_features, *tile, matches,
                satellite_georeference_, config_, &scores,
                raw_match_diagnostics_stream_.is_open()
                    ? &diagnostic.point_diagnostics : nullptr);
            const double geometry_ms = elapsedMilliseconds(stage_started);
            performance->geometry_ms += geometry_ms;
            candidate.retrieval_index = ci;
            diagnostic.evaluation = candidate;
            diagnostic.applied_rotation_deg = applied_rotation_deg;
            diagnostic.tile_load_ms = tile_load_ms;
            diagnostic.feature_normalization_ms = match_timing.feature_normalization_ms;
            diagnostic.lightglue_ms = match_timing.lightglue_ms;
            diagnostic.geometry_ms = geometry_ms;
            diagnostic.cache_hit = cache_hit;
            diagnostic.query_width = image.cols;
            diagnostic.query_height = image.rows;
            diagnostic.valid_mask_ratio = valid_mask_ratio;
            if (ci >= 0 && static_cast<size_t>(ci) < retrieval.scores.size())
                diagnostic.retrieval_score = retrieval.scores[ci];
            candidate_diagnostics.push_back(diagnostic);
            const size_t diagnostic_index = candidate_diagnostics.size() - 1;
            const bool better = !have_best ||
                (candidate.status == vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID &&
                 (best.status != vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID ||
                  (candidate.principal_support_strong && !best.principal_support_strong) ||
                  (candidate.principal_support_strong == best.principal_support_strong &&
                   (candidate.principal_local_inlier_count > best.principal_local_inlier_count ||
                    (candidate.principal_local_inlier_count == best.principal_local_inlier_count &&
                     (candidate.inliers > best.inliers ||
                      (candidate.inliers == best.inliers && candidate.rmse_px < best.rmse_px))))))) ||
                (best.status != vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID &&
                 candidate.inliers > best.inliers);
            if (better)
            {
                best = candidate;
                best_applied_rotation_deg = applied_rotation_deg;
                best_diagnostic_index = diagnostic_index;
                have_best = true;
            }
            // Prediction candidates are ordered spatially. The nearest tile
            // remains the zero-overhead fast path; neighbours are evaluated
            // only when earlier candidates do not support the principal point.
            if (retrieval.candidate_source ==
                    vpr_loose_msgs::msg::LooseVprRetrieval::SOURCE_FUSED_POSITION_PREDICTION &&
                candidate.status == vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID &&
                candidate.principal_support_strong)
            {
                break;
            }
        }

        // 9. Skip the yaw sweep when the unrotated match is already strong.
        if (!query.north_rotation_valid && rotation_index == 0 && have_best &&
            best.status == vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID && best.yaw_estimate_valid &&
            (best.inliers >= config_.yaw_init_fast_accept_inliers ||
             best.ratio >= config_.yaw_init_fast_accept_ratio))
        {
            break;
        }
    }
    // 10. Preserve the selected position while representing agreement and
    // spatial ambiguity among distinct valid candidates in its covariance.
    CandidateClusterSummary candidate_cluster_summary;
    if (have_best &&
        best.status == vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID)
    {
        std::vector<size_t> representative_diagnostic_indices;
        for (size_t index = 0; index < candidate_diagnostics.size(); ++index)
        {
            const CandidateEvaluation& candidate =
                candidate_diagnostics[index].evaluation;
            if (candidate.status !=
                vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID)
            {
                continue;
            }
            auto representative = std::find_if(
                representative_diagnostic_indices.begin(),
                representative_diagnostic_indices.end(),
                [&candidate, &candidate_diagnostics](size_t existing_index) {
                    const CandidateEvaluation& existing =
                        candidate_diagnostics[existing_index].evaluation;
                    return existing.retrieval_index == candidate.retrieval_index ||
                        (!candidate.tile_id.empty() &&
                         existing.tile_id == candidate.tile_id);
                });
            if (representative == representative_diagnostic_indices.end())
            {
                representative_diagnostic_indices.push_back(index);
            }
            else if (betterValidCandidate(
                         candidate,
                         candidate_diagnostics[*representative].evaluation))
            {
                *representative = index;
            }
        }

        size_t selected_representative_index =
            std::numeric_limits<size_t>::max();
        for (size_t index = 0;
             index < representative_diagnostic_indices.size(); ++index)
        {
            const CandidateEvaluation& representative =
                candidate_diagnostics[
                    representative_diagnostic_indices[index]].evaluation;
            if (representative.retrieval_index == best.retrieval_index ||
                (!best.tile_id.empty() && representative.tile_id == best.tile_id))
            {
                representative_diagnostic_indices[index] = best_diagnostic_index;
                selected_representative_index = index;
                break;
            }
        }

        if (selected_representative_index !=
            std::numeric_limits<size_t>::max())
        {
            std::vector<CandidateEvaluation> representatives;
            representatives.reserve(representative_diagnostic_indices.size());
            for (const size_t index : representative_diagnostic_indices)
                representatives.push_back(candidate_diagnostics[index].evaluation);
            if (!applyCandidateClusterCovariance(
                    representatives, selected_representative_index, &best,
                    &candidate_cluster_summary))
            {
                RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"),
                    "[LooseVprMatcher] candidate-cluster covariance failed; "
                    "using selected-candidate covariance");
            }
        }
    }

    // 11. Finalize timing and persist per-candidate diagnostics.
    performance->candidate_count = attempted_candidate_count;
    performance->task_total_ms = elapsedMilliseconds(performance->processing_started);
    if (candidate_diagnostics_stream_.is_open())
    {
        const float retrieval_margin = retrieval.scores.size() > 1
            ? std::max(0.0F, retrieval.scores[0] - retrieval.scores[1])
            : std::numeric_limits<float>::quiet_NaN();
        for (size_t index = 0; index < candidate_diagnostics.size(); ++index)
        {
            const CandidateDiagnostic& diagnostic = candidate_diagnostics[index];
            const CandidateEvaluation& candidate = diagnostic.evaluation;
            const double sigma_m = candidate.covariance_sigma_major_m;
            candidate_diagnostics_stream_ << std::fixed << std::setprecision(9)
                << stampSeconds(query.header.stamp) << '\t'
                << query.vio_epoch << '\t' << query.query_id << '\t'
                << static_cast<int>(retrieval.candidate_source) << '\t'
                << (candidate.retrieval_index + 1) << '\t' << candidate.tile_id << '\t'
                << diagnostic.retrieval_score << '\t' << retrieval_margin << '\t'
                << (query.north_rotation_applied ? 1 : 0) << '\t'
                << diagnostic.applied_rotation_deg << '\t'
                << (index == best_diagnostic_index ? 1 : 0) << '\t'
                << static_cast<int>(candidate.status) << '\t'
                << candidate.raw_matches << '\t' << candidate.inliers << '\t'
                << candidate.ratio << '\t' << candidate.rmse_px << '\t'
                << candidate.coverage << '\t' << diagnostic.query_width << '\t'
                << diagnostic.query_height << '\t' << diagnostic.valid_mask_ratio << '\t'
                << candidate.principal_inside_inlier_hull << '\t'
                << candidate.principal_hull_signed_distance_px << '\t'
                << candidate.principal_nearest_inlier_distance_px << '\t'
                << candidate.principal_local_inlier_count << '\t'
                << candidate.principal_local_radius_px << '\t'
                << (candidate.principal_support_strong ? 1 : 0) << '\t'
                << candidate.principal_support_sigma_m << '\t'
                << candidate.legacy_covariance_sigma_m << '\t'
                << (candidate.principal_resampling.evaluated ? 1 : 0) << '\t'
                << (candidate.principal_resampling.valid ? 1 : 0) << '\t'
                << candidate.principal_resampling.successful_samples << '\t'
                << candidate.principal_resampling.displacement_p95_px << '\t'
                << candidate.principal_model_disagreement_px << '\t'
                << candidate.principal_model_disagreement_m << '\t'
                << (candidate.principal_extrapolation_gate_rejected ? 1 : 0) << '\t'
                << candidate.reprojection_mean_px << '\t'
                << candidate.reprojection_median_px << '\t'
                << candidate.reprojection_p95_px << '\t'
                << candidate.reprojection_max_px << '\t'
                << candidate.homography_jacobian_px(0, 0) << '\t'
                << candidate.homography_jacobian_px(0, 1) << '\t'
                << candidate.homography_jacobian_px(1, 0) << '\t'
                << candidate.homography_jacobian_px(1, 1) << '\t'
                << candidate.pixel_to_enu_jacobian_m_per_px(0, 0) << '\t'
                << candidate.pixel_to_enu_jacobian_m_per_px(0, 1) << '\t'
                << candidate.pixel_to_enu_jacobian_m_per_px(1, 0) << '\t'
                << candidate.pixel_to_enu_jacobian_m_per_px(1, 1) << '\t'
                << candidate.query_to_enu_jacobian_m_per_px(0, 0) << '\t'
                << candidate.query_to_enu_jacobian_m_per_px(0, 1) << '\t'
                << candidate.query_to_enu_jacobian_m_per_px(1, 0) << '\t'
                << candidate.query_to_enu_jacobian_m_per_px(1, 1) << '\t'
                << candidate.projection_covariance_px(0, 0) << '\t'
                << candidate.projection_covariance_px(0, 1) << '\t'
                << candidate.projection_covariance_px(1, 1) << '\t'
                << candidate.lon << '\t'
                << candidate.lat << '\t' << sigma_m << '\t'
                << (candidate.projection_covariance_valid ? 1 : 0) << '\t'
                << (candidate.covariance_fallback_used ? 1 : 0) << '\t'
                << candidate.covariance_sigma_minor_m << '\t'
                << candidate.covariance_enu(0, 0) << '\t'
                << candidate.covariance_enu(0, 1) << '\t'
                << candidate.covariance_enu(1, 1) << '\t'
                << candidate_cluster_summary.valid_candidate_count << '\t'
                << candidate_cluster_summary.cluster_count << '\t'
                << candidate_cluster_summary.selected_cluster_size << '\t'
                << candidate_cluster_summary.selected_cluster_spread_m << '\t'
                << candidate_cluster_summary.nearest_competing_cluster_distance_m << '\t'
                << candidate_cluster_summary.added_covariance_enu(0, 0) << '\t'
                << candidate_cluster_summary.added_covariance_enu(0, 1) << '\t'
                << candidate_cluster_summary.added_covariance_enu(1, 1) << '\t'
                << candidate_cluster_summary.final_sigma_major_m << '\t'
                << (candidate.yaw_estimate_valid ? 1 : 0) << '\t'
                << candidate.yaw_correction_deg << '\t'
                << candidate.yaw_affine_rmse_px << '\t'
                << performance->queue_wait_ms << '\t'
                << performance->preprocess_ms << '\t'
                << performance->superpoint_ms << '\t'
                << diagnostic.tile_load_ms << '\t'
                << diagnostic.feature_normalization_ms << '\t'
                << diagnostic.lightglue_ms << '\t'
                << diagnostic.geometry_ms << '\t'
                << performance->task_total_ms << '\t'
                << performance->task_queue_depth << '\t'
                << performance->candidate_count << '\t'
                << performance->rotation_count << '\t'
                << (diagnostic.cache_hit ? 1 : 0) << '\t'
                << lightglue_threshold << '\n';
            ++candidate_diagnostics_pending_rows_;
        }
        // Keep file I/O away from the critical path: a normal shutdown still
        // flushes the tail, while long runs persist diagnostics in small
        // bounded batches.
        if (candidate_diagnostics_pending_rows_ >= 64)
        {
            candidate_diagnostics_stream_.flush();
            candidate_diagnostics_pending_rows_ = 0;
        }
    }
    if (raw_match_diagnostics_stream_.is_open())
    {
        for (size_t index = 0; index < candidate_diagnostics.size(); ++index)
        {
            const CandidateDiagnostic& diagnostic = candidate_diagnostics[index];
            const CandidateEvaluation& candidate = diagnostic.evaluation;
            const CandidatePointDiagnostics& points = diagnostic.point_diagnostics;
            for (const MatchPointDiagnostic& point : points.matches)
            {
                const bool projected_valid =
                    std::isfinite(point.projected_satellite_point_px.x) &&
                    std::isfinite(point.projected_satellite_point_px.y);
                raw_match_diagnostics_stream_ << std::fixed << std::setprecision(9)
                    << stampSeconds(query.header.stamp) << '\t'
                    << query.vio_epoch << '\t' << query.query_id << '\t'
                    << static_cast<int>(retrieval.candidate_source) << '\t'
                    << (candidate.retrieval_index + 1) << '\t'
                    << candidate.tile_id << '\t' << index << '\t'
                    << diagnostic.applied_rotation_deg << '\t'
                    << (index == best_diagnostic_index ? 1 : 0) << '\t'
                    << static_cast<int>(candidate.status) << '\t'
                    << point.match_index << '\t' << point.query_feature_index << '\t'
                    << point.satellite_feature_index << '\t' << point.lightglue_score << '\t'
                    << point.query_point_px.x << '\t' << point.query_point_px.y << '\t'
                    << point.satellite_point_px.x << '\t' << point.satellite_point_px.y << '\t'
                    << point.projected_satellite_point_px.x << '\t'
                    << point.projected_satellite_point_px.y << '\t'
                    << point.residual_px.x << '\t' << point.residual_px.y << '\t'
                    << point.residual_norm_px << '\t' << (point.ransac_inlier ? 1 : 0) << '\t'
                    << points.query_principal_point_px.x << '\t'
                    << points.query_principal_point_px.y << '\t'
                    << points.mapped_principal_point_px.x << '\t'
                    << points.mapped_principal_point_px.y << '\t'
                    << points.satellite_width << '\t' << points.satellite_height << '\t'
                    << diagnostic.query_width << '\t' << diagnostic.query_height << '\t'
                    << points.homography(0, 0) << '\t' << points.homography(0, 1) << '\t'
                    << points.homography(0, 2) << '\t' << points.homography(1, 0) << '\t'
                    << points.homography(1, 1) << '\t' << points.homography(1, 2) << '\t'
                    << points.homography(2, 0) << '\t' << points.homography(2, 1) << '\t'
                    << points.homography(2, 2) << '\t'
                    << candidate.pixel_to_enu_jacobian_m_per_px(0, 0) << '\t'
                    << candidate.pixel_to_enu_jacobian_m_per_px(0, 1) << '\t'
                    << candidate.pixel_to_enu_jacobian_m_per_px(1, 0) << '\t'
                    << candidate.pixel_to_enu_jacobian_m_per_px(1, 1) << '\t'
                    << candidate.lon << '\t' << candidate.lat << '\t'
                    << (points.homography_valid ? 1 : 0) << '\t'
                    << (projected_valid ? 1 : 0) << '\n';
                ++raw_match_diagnostics_pending_rows_;
            }
        }
        if (raw_match_diagnostics_pending_rows_ >= 512)
        {
            raw_match_diagnostics_stream_.flush();
            raw_match_diagnostics_pending_rows_ = 0;
        }
    }
    // 12. Build the Measurement from the best candidate.
    if (!have_best)
        return taskFailure(vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_NO_RETRIEVAL_CANDIDATE);

    auto result = taskFailure(best.status);
    result.camera_tilt_deg = static_cast<float>(tilt);
    // Count distinct retrieval candidates, not angle-candidate evaluations
    // performed temporarily during no-prior yaw initialization.
    result.candidate_count = attempted_candidate_count;
    result.applied_rotation_deg = best_applied_rotation_deg;
    result.tile_id = best.tile_id;
    result.raw_match_count = best.raw_matches;
    result.inlier_count = best.inliers;
    result.inlier_ratio = static_cast<float>(best.ratio);
    result.reprojection_rmse_px = static_cast<float>(best.rmse_px);
    result.inlier_coverage = static_cast<float>(best.coverage);
    result.principal_support_evaluated = best.principal_inside_inlier_hull >= 0;
    result.principal_support_strong = best.principal_support_strong;
    result.retrieval_score = best.retrieval_index >= 0 ? retrieval.scores[best.retrieval_index]
                                                      : std::numeric_limits<float>::quiet_NaN();
    result.retrieval_margin = retrieval.scores.size() > 1 ? std::max(0.0F, retrieval.scores[0] - retrieval.scores[1])
                                                         : std::numeric_limits<float>::quiet_NaN();
    // 13. Fill position and confirm North rotation for a valid match.
    if (best.status == vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID)
    {
        result.longitude_deg = best.lon;
        result.latitude_deg = best.lat;
        result.horizontal_covariance_enu = {
            best.covariance_enu(0, 0), best.covariance_enu(0, 1),
            best.covariance_enu(1, 0), best.covariance_enu(1, 1)};
        result.covariance_type = vpr_loose_msgs::msg::LooseVprMeasurement::COVARIANCE_APPROXIMATED;
        if (!query.north_rotation_valid && best.yaw_estimate_valid)
        {
            const double estimate_deg = loose_vpr_common::normalizeAngleDegrees(
                best_applied_rotation_deg + best.yaw_correction_deg);
            double confirmed_deg = std::numeric_limits<double>::quiet_NaN();
            int confirmation_count = 0;
            if (confirmYawInitialization(query.vio_epoch, query.query_id, estimate_deg,
                                         camera_yaw_deg,
                                         &confirmed_deg, &confirmation_count))
            {
                result.yaw_initialization_valid = true;
                result.initialized_north_rotation_deg = confirmed_deg;
                RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] confirmed north rotation %.2fdeg (%d consistent estimates); current applied %.1fdeg + affine %.2fdeg, inliers=%d ratio=%.2f affine_rmse=%.2fpx",
                         result.initialized_north_rotation_deg, confirmation_count,
                         best_applied_rotation_deg, best.yaw_correction_deg,
                         best.inliers, best.ratio, best.yaw_affine_rmse_px);
            }
        }
    }
    return result;
}

}  // namespace loose_vpr_matcher
