#pragma once

#include "loose_vpr_matcher/dpl_backend.h"
#include "loose_vpr_matcher/candidate_cluster_covariance.h"
#include "loose_vpr_matcher/match_geometry.h"
#include "loose_vpr_matcher/matcher_config.h"
#include "loose_vpr_matcher/satellite_feature_cache.h"
#include "loose_vpr_matcher/satellite_georeference.h"
#include "loose_vpr_matcher/yaw_initializer.h"

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <vpr_loose_msgs/LooseVprMeasurement.h>
#include <vpr_loose_msgs/LooseVprQuery.h>
#include <vpr_loose_msgs/LooseVprRetrieval.h>

#include <condition_variable>
#include <deque>
#include <Eigen/Dense>
#include <fstream>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <limits>
#include <vector>

namespace loose_vpr_matcher
{

class LooseVprMatcherCore
{
public:
    explicit LooseVprMatcherCore(const MatcherConfig& config);
    ~LooseVprMatcherCore();
    bool start(std::string* error = nullptr);
    void stop();
    void ingestQuery(const vpr_loose_msgs::LooseVprQueryConstPtr& query);
    void ingestRetrieval(const vpr_loose_msgs::LooseVprRetrievalConstPtr& retrieval);
    void ingestExtrinsic(const nav_msgs::OdometryConstPtr& extrinsic);
    bool tryPopCompleted(vpr_loose_msgs::LooseVprMeasurement* measurement);

private:
    struct Key
    {
        uint16_t version = 0;
        uint32_t epoch = 0;
        uint64_t query_id = 0;
        uint32_t stamp_sec = 0;
        uint32_t stamp_nsec = 0;
        bool operator==(const Key& other) const;
    };
    struct KeyHash { size_t operator()(const Key& key) const; };
    struct CachedQuery { vpr_loose_msgs::LooseVprQueryConstPtr message; ros::SteadyTime received; };
    struct CachedRetrieval { vpr_loose_msgs::LooseVprRetrievalConstPtr message; ros::SteadyTime received; };
    struct ExtrinsicSample
    {
        ros::Time stamp;
        Eigen::Vector3d translation_bc = Eigen::Vector3d::Zero();
        Eigen::Quaterniond orientation_bc = Eigen::Quaterniond::Identity();
        double time_error_sec = 0.0;
    };
    struct Task
    {
        vpr_loose_msgs::LooseVprQueryConstPtr query;
        vpr_loose_msgs::LooseVprRetrievalConstPtr retrieval;
        ExtrinsicSample extrinsic;
        ros::SteadyTime queued;
        size_t queue_depth = 0;
    };
    struct TaskPerformance
    {
        ros::SteadyTime processing_started;
        double queue_wait_ms = 0.0;
        double preprocess_ms = 0.0;
        double superpoint_ms = 0.0;
        double tile_load_ms = 0.0;
        double feature_normalization_ms = 0.0;
        double lightglue_ms = 0.0;
        double geometry_ms = 0.0;
        double task_total_ms = 0.0;
        size_t task_queue_depth = 0;
        int candidate_count = 0;
        int rotation_count = 0;
        size_t tile_load_count = 0;
        size_t cache_hit_count = 0;
    };
    struct PerformanceSummary
    {
        size_t task_count = 0;
        double queue_wait_ms = 0.0;
        double preprocess_ms = 0.0;
        double superpoint_ms = 0.0;
        double tile_load_ms = 0.0;
        double feature_normalization_ms = 0.0;
        double lightglue_ms = 0.0;
        double geometry_ms = 0.0;
        double task_total_ms = 0.0;
        double max_queue_wait_ms = 0.0;
        double max_task_total_ms = 0.0;
        size_t max_task_queue_depth = 0;
        size_t candidate_count = 0;
        size_t rotation_count = 0;
        size_t tile_load_count = 0;
        size_t cache_hit_count = 0;
    };

    static Key keyFromQuery(const vpr_loose_msgs::LooseVprQuery& query);
    static Key keyFromRetrieval(const vpr_loose_msgs::LooseVprRetrieval& retrieval);
    void synchronizeEpoch(uint32_t epoch);
    void expireAssociations();
    bool resolveExtrinsic(const ros::Time& stamp, ExtrinsicSample* resolved) const;
    void tryAssociate(const Key& key);
    void enqueueCompleted(vpr_loose_msgs::LooseVprMeasurement&& measurement);
    vpr_loose_msgs::LooseVprMeasurement makeFailure(const vpr_loose_msgs::LooseVprQuery& query,
                                                     const vpr_loose_msgs::LooseVprRetrieval* retrieval,
                                                     uint8_t status, const ros::SteadyTime& started) const;
    void workerLoop();
    vpr_loose_msgs::LooseVprMeasurement processTask(const Task& task,
                                                     TaskPerformance* performance);
    std::shared_ptr<const SatelliteTile> currentSatelliteTile(const std::string& tile_id,
                                                              std::string* error,
                                                              bool* cache_hit);
    // Evaluations also participate in candidate selection; only the writer is optional.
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
    bool openDiagnostics(std::string* error);
    void closeDiagnostics();
    void writeDiagnostics(
        const vpr_loose_msgs::LooseVprQuery& query,
        const vpr_loose_msgs::LooseVprRetrieval& retrieval,
        const std::vector<CandidateDiagnostic>& candidate_diagnostics,
        size_t best_diagnostic_index,
        const CandidateClusterSummary& candidate_cluster_summary,
        const TaskPerformance& performance, float lightglue_threshold);
    void recordPerformance(const TaskPerformance& performance);
    void logPerformanceSummary(bool force);
    bool confirmYawInitialization(uint32_t epoch, uint64_t query_id, double estimate_deg,
                                  double camera_yaw_deg,
                                  double* confirmed_deg, int* confirmation_count);

    MatcherConfig config_;
    SatelliteFeatureCache satellite_cache_;
    SatelliteGeoreference satellite_georeference_;
    std::unique_ptr<DplBackend> backend_;
    std::mutex mutex_;
    std::mutex satellite_tile_mutex_;
    std::condition_variable task_cv_;
    std::unordered_map<Key, CachedQuery, KeyHash> query_cache_;
    std::unordered_map<Key, CachedRetrieval, KeyHash> retrieval_cache_;
    std::deque<ExtrinsicSample> extrinsic_history_;
    std::deque<Task> tasks_;
    std::deque<vpr_loose_msgs::LooseVprMeasurement> completed_;
    uint32_t current_epoch_ = 0;
    bool has_epoch_ = false;
    YawInitializer yaw_initializer_;
    std::string current_satellite_tile_id_;
    std::shared_ptr<const SatelliteTile> current_satellite_tile_;
    std::ofstream candidate_diagnostics_stream_;
    size_t candidate_diagnostics_pending_rows_ = 0;
    std::ofstream raw_match_diagnostics_stream_;
    size_t raw_match_diagnostics_pending_rows_ = 0;
    PerformanceSummary performance_summary_;
    ros::SteadyTime last_performance_log_;
    bool running_ = false;
    std::thread worker_;
};

}  // namespace loose_vpr_matcher
