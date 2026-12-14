#include "loose_vpr_matcher/candidate_cluster_covariance.h"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace loose_vpr_matcher
{
namespace
{

CandidateEvaluation candidateAt(double east_m, double north_m, int inliers)
{
    constexpr double longitude_deg = 108.2;
    constexpr double latitude_deg = 34.07;
    constexpr double metres_per_degree = 111319.49079327358;
    CandidateEvaluation candidate;
    candidate.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID;
    candidate.lon = longitude_deg + east_m /
        (metres_per_degree * std::cos(latitude_deg * CV_PI / 180.0));
    candidate.lat = latitude_deg + north_m / metres_per_degree;
    candidate.covariance_enu = cv::Matx22d::eye() * 4.0;
    candidate.covariance_sigma_minor_m = 2.0;
    candidate.covariance_sigma_major_m = 2.0;
    candidate.inliers = inliers;
    return candidate;
}

TEST(CandidateClusterCovariance, LeavesSingleCandidateUnchanged)
{
    const std::vector<CandidateEvaluation> candidates{candidateAt(0.0, 0.0, 20)};
    CandidateEvaluation selected = candidates.front();
    CandidateClusterSummary summary;
    ASSERT_TRUE(applyCandidateClusterCovariance(
        candidates, 0, &selected, &summary));
    EXPECT_EQ(1U, summary.valid_candidate_count);
    EXPECT_EQ(1U, summary.cluster_count);
    EXPECT_EQ(1U, summary.selected_cluster_size);
    EXPECT_NEAR(0.0, summary.selected_cluster_spread_m, 1e-6);
    EXPECT_NEAR(4.0, selected.covariance_enu(0, 0), 1e-6);
    EXPECT_NEAR(4.0, selected.covariance_enu(1, 1), 1e-6);
    EXPECT_NEAR(2.0, summary.final_sigma_major_m, 1e-6);
}

TEST(CandidateClusterCovariance, AddsWithinClusterProjectionSpread)
{
    const std::vector<CandidateEvaluation> candidates{
        candidateAt(0.0, 0.0, 20), candidateAt(4.0, 0.0, 20)};
    CandidateEvaluation selected = candidates.front();
    CandidateClusterSummary summary;
    ASSERT_TRUE(applyCandidateClusterCovariance(
        candidates, 0, &selected, &summary));
    EXPECT_EQ(1U, summary.cluster_count);
    EXPECT_EQ(2U, summary.selected_cluster_size);
    EXPECT_NEAR(2.0, summary.selected_cluster_spread_m, 0.02);
    EXPECT_NEAR(8.0, summary.added_covariance_enu(0, 0), 0.1);
    EXPECT_NEAR(0.0, summary.added_covariance_enu(1, 1), 0.1);
    EXPECT_GT(summary.final_sigma_major_m, 3.4);
}

TEST(CandidateClusterCovariance, RepresentsCompetingClusterAsUncertainty)
{
    const std::vector<CandidateEvaluation> candidates{
        candidateAt(0.0, 0.0, 20), candidateAt(20.0, 0.0, 10)};
    CandidateEvaluation selected = candidates.front();
    const double selected_lon = selected.lon;
    const double selected_lat = selected.lat;
    CandidateClusterSummary summary;
    ASSERT_TRUE(applyCandidateClusterCovariance(
        candidates, 0, &selected, &summary));
    EXPECT_EQ(2U, summary.cluster_count);
    EXPECT_EQ(1U, summary.selected_cluster_size);
    EXPECT_NEAR(20.0, summary.nearest_competing_cluster_distance_m, 0.1);
    EXPECT_NEAR(400.0 / 3.0,
                summary.added_covariance_enu(0, 0), 1.0);
    EXPECT_NEAR(0.0, summary.added_covariance_enu(1, 1), 0.1);
    EXPECT_GT(summary.final_sigma_major_m, 11.0);
    EXPECT_DOUBLE_EQ(selected_lon, selected.lon);
    EXPECT_DOUBLE_EQ(selected_lat, selected.lat);
}

TEST(CandidateClusterCovariance, UsesOneEvidenceWeightPerCluster)
{
    const std::vector<CandidateEvaluation> candidates{
        candidateAt(0.0, 0.0, 20), candidateAt(2.0, 0.0, 18),
        candidateAt(20.0, 0.0, 10)};
    CandidateEvaluation selected = candidates.front();
    CandidateClusterSummary summary;
    ASSERT_TRUE(applyCandidateClusterCovariance(
        candidates, 0, &selected, &summary));
    EXPECT_EQ(2U, summary.cluster_count);
    EXPECT_EQ(2U, summary.selected_cluster_size);
    EXPECT_GT(summary.added_covariance_enu(0, 0), 100.0);
    EXPECT_LT(summary.added_covariance_enu(0, 0), 140.0);
}

}  // namespace
}  // namespace loose_vpr_matcher
