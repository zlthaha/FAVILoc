#include "loose_vpr_fusion/fusion_quality_evidence.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace loose_vpr_fusion
{
namespace
{
// These values are the validated offline policy.  Keep them centralized so
// the online gate cannot silently drift from the reported evidence policy.
constexpr uint32_t kSupportInliers = 32;
constexpr uint32_t kSupportRawMatches = 50;
constexpr double kSupportCoverage = 0.15;
constexpr uint32_t kGeometryMinRawMatches = 12;
constexpr uint32_t kGeometryMinInliers = 12;
constexpr double kGeometryMinInlierRatio = 0.25;
constexpr double kGeometryMaxRmsePx = 8.0;
constexpr double kGeometryMinCoverage = 0.02;
constexpr double kMinRetrievalMargin = 0.005;
constexpr double kMaxPredictedTileDistanceM = 40.0;
constexpr int kMinPrimaryVotes = 2;
constexpr int kMinEvidenceScore = 4;
// Evidence is not a calibrated variance. Keep its optional factor effect
// deliberately small so it cannot overpower the metric Matcher covariance.
constexpr double kMaximumSoftInflation = 1.25;
}

QualityEvidenceResult evaluateQualityEvidence(
    const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
    const TemporalConsistencyDiagnostic& temporal)
{
    QualityEvidenceResult result;
    result.evaluated = true;

    const bool finite_ratio = std::isfinite(measurement.inlier_ratio);
    const bool finite_rmse = std::isfinite(measurement.reprojection_rmse_px);
    const bool finite_coverage = std::isfinite(measurement.inlier_coverage);
    result.geometry_pass =
        measurement.raw_match_count >= kGeometryMinRawMatches &&
        measurement.inlier_count >= kGeometryMinInliers && finite_ratio &&
        measurement.inlier_ratio >= kGeometryMinInlierRatio && finite_rmse &&
        measurement.reprojection_rmse_px <= kGeometryMaxRmsePx &&
        finite_coverage && measurement.inlier_coverage >= kGeometryMinCoverage;

    result.primary_votes =
        (measurement.inlier_count >= kSupportInliers ? 1 : 0) +
        (measurement.raw_match_count >= kSupportRawMatches ? 1 : 0) +
        (finite_coverage && measurement.inlier_coverage >= kSupportCoverage ?
             1 : 0);
    result.score = result.primary_votes;

    if (std::isfinite(measurement.retrieval_margin))
    {
        result.retrieval_margin_known = true;
        result.retrieval_margin_support =
            measurement.retrieval_margin >= kMinRetrievalMargin;
        if (result.retrieval_margin_support) ++result.score;
    }

    if (temporal.evaluated && temporal.reference_valid)
    {
        result.temporal_known = true;
        result.temporal_consistent = temporal.consistent;
        if (result.temporal_consistent) ++result.score;
    }

    if (measurement.fused_prediction_valid &&
        std::isfinite(measurement.predicted_tile_distance_m))
    {
        result.prediction_known = true;
        result.prediction_close =
            measurement.predicted_tile_distance_m <= kMaxPredictedTileDistanceM;
        if (result.prediction_close) ++result.score;
    }

    result.pass = result.geometry_pass &&
        result.primary_votes >= kMinPrimaryVotes &&
        result.score >= kMinEvidenceScore;

    std::ostringstream detail;
    detail << "quality evidence " << (result.pass ? "pass" : "fail")
           << " score=" << result.score << "/6"
           << " primary=" << result.primary_votes << "/3";
    if (result.retrieval_margin_known)
        detail << " margin=" << std::fixed << std::setprecision(3)
               << measurement.retrieval_margin;
    else
        detail << " margin=unknown";
    if (result.temporal_known)
        detail << " temporal=" << (result.temporal_consistent ? "pass" : "fail");
    else
        detail << " temporal=unknown";
    if (result.prediction_known)
        detail << " prediction=" << (result.prediction_close ? "close" : "far");
    else
        detail << " prediction=unknown";
    if (!result.geometry_pass) detail << " geometry=fail";
    result.detail = detail.str();
    return result;
}

double qualityEvidenceCovarianceInflation(const QualityEvidenceResult& result)
{
    if (!result.evaluated || result.pass || !result.geometry_pass)
        return 1.0;

    // The score is ordinal, so use a bounded monotonic penalty rather than
    // treating it as a calibrated probability.  A weak candidate is
    // down-weighted by at most 2x while remaining available to the graph.
    // Unknown context is neutral: do not penalize a candidate merely because
    // retrieval margin, temporal reference, or prediction metadata is absent.
    int available_evidence = 3;
    if (result.retrieval_margin_known) ++available_evidence;
    if (result.temporal_known) ++available_evidence;
    if (result.prediction_known) ++available_evidence;
    const double score_fraction = std::max(0.0, std::min(1.0,
        static_cast<double>(result.score) /
            static_cast<double>(available_evidence)));
    return 1.0 + (1.0 - score_fraction) * (kMaximumSoftInflation - 1.0);
}

double applyPrincipalSupportFactorInflation(
    const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
    double weak_support_inflation, Eigen::Matrix2d* factor_covariance)
{
    if (factor_covariance == nullptr ||
        measurement.status != vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID ||
        !measurement.principal_support_evaluated ||
        measurement.principal_support_strong ||
        !std::isfinite(weak_support_inflation) || weak_support_inflation <= 1.0)
        return 1.0;
    *factor_covariance *= weak_support_inflation;
    return weak_support_inflation;
}

}  // namespace loose_vpr_fusion
