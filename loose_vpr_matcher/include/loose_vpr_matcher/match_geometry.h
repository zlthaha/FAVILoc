#pragma once

#include "loose_vpr_matcher/matcher_config.h"
#include "loose_vpr_matcher/satellite_feature_cache.h"
#include "loose_vpr_matcher/satellite_georeference.h"

#include <opencv2/core.hpp>
#include <vpr_loose_msgs/msg/loose_vpr_measurement.hpp>
#include <vpr_loose_msgs/msg/loose_vpr_query.hpp>

#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace loose_vpr_matcher
{

struct PrincipalResampling
{
    bool evaluated = false;
    bool valid = false;
    int successful_samples = 0;
    double displacement_p95_px = std::numeric_limits<double>::quiet_NaN();
    cv::Matx22d covariance_px = cv::Matx22d::zeros();
};

PrincipalResampling estimatePrincipalResampling(
    const std::vector<cv::Point2f>& query_points,
    const std::vector<cv::Point2f>& satellite_points,
    const cv::Point2d& principal, const cv::Point2d& mapped_principal,
    int samples);

bool estimatePrincipalAffineDisagreement(
    const std::vector<cv::Point2f>& query_points,
    const std::vector<cv::Point2f>& satellite_points,
    const cv::Point2d& principal, const cv::Point2d& mapped_principal,
    cv::Point2d* disagreement);

struct CandidateEvaluation
{
    uint8_t status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_NO_GEOMETRIC_MATCH;
    std::string tile_id;
    double lon = std::numeric_limits<double>::quiet_NaN();
    double lat = std::numeric_limits<double>::quiet_NaN();
    cv::Matx22d covariance_enu = cv::Matx22d::all(
        std::numeric_limits<double>::quiet_NaN());
    bool projection_covariance_valid = false;
    bool covariance_fallback_used = false;
    double covariance_sigma_minor_m = std::numeric_limits<double>::quiet_NaN();
    double covariance_sigma_major_m = std::numeric_limits<double>::quiet_NaN();
    int raw_matches = 0;
    int inliers = 0;
    double ratio = 0.0;
    double rmse_px = std::numeric_limits<double>::quiet_NaN();
    double coverage = 0.0;
    // -1 means unavailable, 0 outside and 1 inside/on the inlier hull.
    int principal_inside_inlier_hull = -1;
    double principal_hull_signed_distance_px =
        std::numeric_limits<double>::quiet_NaN();
    double principal_nearest_inlier_distance_px =
        std::numeric_limits<double>::quiet_NaN();
    int principal_local_inlier_count = 0;
    double principal_local_radius_px =
        std::numeric_limits<double>::quiet_NaN();
    bool principal_support_strong = false;
    PrincipalResampling principal_resampling;
    double principal_model_disagreement_px = std::numeric_limits<double>::quiet_NaN();
    double principal_model_disagreement_m = std::numeric_limits<double>::quiet_NaN();
    bool principal_extrapolation_gate_rejected = false;
    // Legacy distance-times-GSD heuristic retained only for diagnostics and
    // as a conservative fallback when covariance propagation is singular.
    double principal_support_sigma_m = 0.0;
    double legacy_covariance_sigma_m =
        std::numeric_limits<double>::quiet_NaN();
    int retrieval_index = -1;
    bool yaw_estimate_valid = false;
    double yaw_correction_deg = 0.0;
    double yaw_affine_rmse_px = std::numeric_limits<double>::quiet_NaN();

    // Pixel residual distribution for Homography inliers (diagnostic only).
    double reprojection_mean_px = std::numeric_limits<double>::quiet_NaN();
    double reprojection_median_px = std::numeric_limits<double>::quiet_NaN();
    double reprojection_p95_px = std::numeric_limits<double>::quiet_NaN();
    double reprojection_max_px = std::numeric_limits<double>::quiet_NaN();

    // Jacobians at the query principal point. The product query_to_enu is
    // directly usable for first-order pixel-to-map covariance propagation.
    cv::Matx22d homography_jacobian_px = cv::Matx22d::all(
        std::numeric_limits<double>::quiet_NaN());
    cv::Matx22d pixel_to_enu_jacobian_m_per_px = cv::Matx22d::all(
        std::numeric_limits<double>::quiet_NaN());
    cv::Matx22d query_to_enu_jacobian_m_per_px = cv::Matx22d::all(
        std::numeric_limits<double>::quiet_NaN());
    // Homography-parameter contribution at the principal point, in satellite
    // pixel^2. Pixel residual, map-registration and minimum-floor terms are
    // added separately when constructing covariance_enu.
    cv::Matx22d projection_covariance_px = cv::Matx22d::all(
        std::numeric_limits<double>::quiet_NaN());
};

struct MatchPointDiagnostic
{
    int match_index = -1;
    int query_feature_index = -1;
    int satellite_feature_index = -1;
    double lightglue_score = std::numeric_limits<double>::quiet_NaN();
    cv::Point2d query_point_px;
    cv::Point2d satellite_point_px;
    bool ransac_inlier = false;
    cv::Point2d projected_satellite_point_px{
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::quiet_NaN()};
    cv::Point2d residual_px{
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::quiet_NaN()};
    double residual_norm_px = std::numeric_limits<double>::quiet_NaN();
};

// Optional raw geometry snapshot. It is populated only when requested by the
// caller and never participates in candidate acceptance or ranking.
struct CandidatePointDiagnostics
{
    bool homography_valid = false;
    cv::Matx33d homography = cv::Matx33d::all(
        std::numeric_limits<double>::quiet_NaN());
    cv::Point2d query_principal_point_px{
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::quiet_NaN()};
    cv::Point2d mapped_principal_point_px{
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::quiet_NaN()};
    int satellite_width = 0;
    int satellite_height = 0;
    std::vector<MatchPointDiagnostic> matches;
};

// Decode the already rectified virtual-nadir Query image, its valid-pixel
// mask, and matching virtual camera matrix. Contract v8 deliberately keeps
// full-image rectification out of Matcher.
bool loadQueryGeometry(const vpr_loose_msgs::msg::LooseVprQuery& query, cv::Mat* image,
                       cv::Mat* valid_mask, cv::Mat* camera_matrix,
                       std::string* error = nullptr,
                       bool allow_non_nadir_diagnostic = false);

CandidateEvaluation evaluateCandidate(
    const vpr_loose_msgs::msg::LooseVprQuery& query,
    const cv::Mat& image,
    const cv::Mat& camera_matrix,
    const FeatureMatrix& query_features,
    const SatelliteTile& tile,
    const std::vector<std::pair<int, int>>& matches,
    const SatelliteGeoreference& satellite_georeference,
    const MatcherConfig& config,
    const std::vector<float>* match_scores = nullptr,
    CandidatePointDiagnostics* point_diagnostics = nullptr);

}  // namespace loose_vpr_matcher
