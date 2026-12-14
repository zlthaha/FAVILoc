#include "loose_vpr_matcher/candidate_cluster_covariance.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace loose_vpr_matcher
{
namespace
{

constexpr double kWgs84SemiMajorAxisM = 6378137.0;
constexpr double kWgs84EccentricitySquared = 6.6943799901413165e-3;
constexpr double kClusterCompatibilityChi2 = 9.210340371976184;

struct GeodeticFrame
{
    cv::Vec3d origin_ecef;
    cv::Matx33d ecef_to_enu;
};

struct LocalCandidate
{
    cv::Vec2d position_en;
    cv::Matx22d covariance_en;
    double evidence = 1.0;
};

struct Cluster
{
    std::vector<std::size_t> members;
    cv::Vec2d centroid_en = cv::Vec2d(0.0, 0.0);
    cv::Matx22d scatter_en = cv::Matx22d::zeros();
    double evidence = 1.0;
    double spread_m = 0.0;
};

bool finiteCovariance(const cv::Matx22d& covariance)
{
    for (const double value : covariance.val)
        if (!std::isfinite(value)) return false;
    const double a = covariance(0, 0);
    const double b = 0.5 * (covariance(0, 1) + covariance(1, 0));
    const double c = covariance(1, 1);
    return a > 0.0 && c > 0.0 && a * c - b * b > 0.0;
}

cv::Vec3d geodeticToEcef(double longitude_deg, double latitude_deg)
{
    const double longitude = longitude_deg * CV_PI / 180.0;
    const double latitude = latitude_deg * CV_PI / 180.0;
    const double sin_latitude = std::sin(latitude);
    const double cos_latitude = std::cos(latitude);
    const double prime_vertical = kWgs84SemiMajorAxisM /
        std::sqrt(1.0 - kWgs84EccentricitySquared *
                            sin_latitude * sin_latitude);
    return cv::Vec3d(
        prime_vertical * cos_latitude * std::cos(longitude),
        prime_vertical * cos_latitude * std::sin(longitude),
        prime_vertical * (1.0 - kWgs84EccentricitySquared) *
            sin_latitude);
}

bool makeGeodeticFrame(double longitude_deg, double latitude_deg,
                       GeodeticFrame* frame)
{
    if (frame == nullptr || !std::isfinite(longitude_deg) ||
        !std::isfinite(latitude_deg) || longitude_deg < -180.0 ||
        longitude_deg > 180.0 || std::abs(latitude_deg) >= 89.999)
    {
        return false;
    }
    const double longitude = longitude_deg * CV_PI / 180.0;
    const double latitude = latitude_deg * CV_PI / 180.0;
    const double sin_longitude = std::sin(longitude);
    const double cos_longitude = std::cos(longitude);
    const double sin_latitude = std::sin(latitude);
    const double cos_latitude = std::cos(latitude);
    frame->origin_ecef = geodeticToEcef(longitude_deg, latitude_deg);
    frame->ecef_to_enu = cv::Matx33d(
        -sin_longitude, cos_longitude, 0.0,
        -sin_latitude * cos_longitude,
        -sin_latitude * sin_longitude, cos_latitude,
        cos_latitude * cos_longitude,
        cos_latitude * sin_longitude, sin_latitude);
    return true;
}

bool transformCandidate(const CandidateEvaluation& candidate,
                        const GeodeticFrame& selected_frame,
                        LocalCandidate* local)
{
    if (local == nullptr || !finiteCovariance(candidate.covariance_enu))
        return false;
    GeodeticFrame candidate_frame;
    if (!makeGeodeticFrame(candidate.lon, candidate.lat, &candidate_frame))
        return false;

    const cv::Vec3d offset_enu = selected_frame.ecef_to_enu *
        (candidate_frame.origin_ecef - selected_frame.origin_ecef);
    local->position_en = cv::Vec2d(offset_enu[0], offset_enu[1]);

    // ecef_to_enu stores the East/North basis vectors as rows. Transpose
    // those rows to map a candidate-local horizontal vector into ECEF.
    const cv::Matx<double, 3, 2> candidate_horizontal_to_ecef(
        candidate_frame.ecef_to_enu(0, 0),
        candidate_frame.ecef_to_enu(1, 0),
        candidate_frame.ecef_to_enu(0, 1),
        candidate_frame.ecef_to_enu(1, 1),
        candidate_frame.ecef_to_enu(0, 2),
        candidate_frame.ecef_to_enu(1, 2));
    const cv::Matx<double, 2, 3> selected_ecef_to_horizontal(
        selected_frame.ecef_to_enu(0, 0),
        selected_frame.ecef_to_enu(0, 1),
        selected_frame.ecef_to_enu(0, 2),
        selected_frame.ecef_to_enu(1, 0),
        selected_frame.ecef_to_enu(1, 1),
        selected_frame.ecef_to_enu(1, 2));
    const cv::Matx22d tangent_rotation =
        selected_ecef_to_horizontal * candidate_horizontal_to_ecef;
    local->covariance_en = tangent_rotation * candidate.covariance_enu *
        tangent_rotation.t();
    local->covariance_en(0, 1) = 0.5 *
        (local->covariance_en(0, 1) + local->covariance_en(1, 0));
    local->covariance_en(1, 0) = local->covariance_en(0, 1);
    local->evidence = static_cast<double>(std::max(1, candidate.inliers));
    return std::isfinite(local->position_en[0]) &&
        std::isfinite(local->position_en[1]) &&
        finiteCovariance(local->covariance_en);
}

bool compatible(const LocalCandidate& first, const LocalCandidate& second)
{
    cv::Matx22d covariance = first.covariance_en + second.covariance_en;
    covariance(0, 1) = 0.5 *
        (covariance(0, 1) + covariance(1, 0));
    covariance(1, 0) = covariance(0, 1);
    const double determinant = cv::determinant(covariance);
    if (!std::isfinite(determinant) || determinant <= 0.0) return false;
    const cv::Matx22d inverse(
        covariance(1, 1) / determinant,
        -covariance(0, 1) / determinant,
        -covariance(1, 0) / determinant,
        covariance(0, 0) / determinant);
    const cv::Vec2d delta = first.position_en - second.position_en;
    const double mahalanobis_squared = delta.dot(inverse * delta);
    return std::isfinite(mahalanobis_squared) &&
        mahalanobis_squared <= kClusterCompatibilityChi2;
}

std::vector<Cluster> formClusters(
    const std::vector<LocalCandidate>& candidates)
{
    std::vector<Cluster> clusters;
    std::vector<bool> visited(candidates.size(), false);
    for (std::size_t start = 0; start < candidates.size(); ++start)
    {
        if (visited[start]) continue;
        Cluster cluster;
        std::queue<std::size_t> pending;
        pending.push(start);
        visited[start] = true;
        while (!pending.empty())
        {
            const std::size_t current = pending.front();
            pending.pop();
            cluster.members.push_back(current);
            for (std::size_t other = 0; other < candidates.size(); ++other)
            {
                if (visited[other] ||
                    !compatible(candidates[current], candidates[other]))
                {
                    continue;
                }
                visited[other] = true;
                pending.push(other);
            }
        }
        clusters.push_back(cluster);
    }
    return clusters;
}

void summarizeCluster(const std::vector<LocalCandidate>& candidates,
                      Cluster* cluster)
{
    if (cluster == nullptr || cluster->members.empty()) return;
    double weight_sum = 0.0;
    cluster->evidence = 1.0;
    for (const std::size_t index : cluster->members)
    {
        const double weight = candidates[index].evidence;
        weight_sum += weight;
        cluster->centroid_en += weight * candidates[index].position_en;
        cluster->evidence = std::max(cluster->evidence, weight);
    }
    cluster->centroid_en *= 1.0 / weight_sum;
    for (const std::size_t index : cluster->members)
    {
        const double weight = candidates[index].evidence;
        const cv::Vec2d delta =
            candidates[index].position_en - cluster->centroid_en;
        cluster->scatter_en += weight * cv::Matx22d(
            delta[0] * delta[0], delta[0] * delta[1],
            delta[1] * delta[0], delta[1] * delta[1]);
        cluster->spread_m = std::max(cluster->spread_m, cv::norm(delta));
    }
    cluster->scatter_en *= 1.0 / weight_sum;
}

bool covarianceSigmas(const cv::Matx22d& covariance,
                      double* sigma_minor_m, double* sigma_major_m)
{
    if (sigma_minor_m == nullptr || sigma_major_m == nullptr ||
        !finiteCovariance(covariance))
    {
        return false;
    }
    const double trace = covariance(0, 0) + covariance(1, 1);
    const double discriminant = std::hypot(
        covariance(0, 0) - covariance(1, 1),
        2.0 * covariance(0, 1));
    const double minimum_eigenvalue = 0.5 * (trace - discriminant);
    const double maximum_eigenvalue = 0.5 * (trace + discriminant);
    if (!std::isfinite(minimum_eigenvalue) ||
        !std::isfinite(maximum_eigenvalue) || minimum_eigenvalue <= 0.0)
    {
        return false;
    }
    *sigma_minor_m = std::sqrt(minimum_eigenvalue);
    *sigma_major_m = std::sqrt(maximum_eigenvalue);
    return std::isfinite(*sigma_minor_m) && std::isfinite(*sigma_major_m);
}

}  // namespace

bool applyCandidateClusterCovariance(
    const std::vector<CandidateEvaluation>& candidates,
    std::size_t selected_index,
    CandidateEvaluation* selected,
    CandidateClusterSummary* summary)
{
    if (selected == nullptr || summary == nullptr || candidates.empty() ||
        selected_index >= candidates.size() ||
        candidates[selected_index].status !=
            vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID ||
        selected->status !=
            vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID)
    {
        return false;
    }

    GeodeticFrame selected_frame;
    if (!makeGeodeticFrame(selected->lon, selected->lat, &selected_frame))
        return false;
    std::vector<LocalCandidate> local_candidates;
    local_candidates.reserve(candidates.size());
    for (const CandidateEvaluation& candidate : candidates)
    {
        if (candidate.status !=
            vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID)
        {
            return false;
        }
        LocalCandidate local;
        if (!transformCandidate(candidate, selected_frame, &local))
            return false;
        local_candidates.push_back(local);
    }
    local_candidates[selected_index].position_en = cv::Vec2d(0.0, 0.0);

    std::vector<Cluster> clusters = formClusters(local_candidates);
    if (clusters.empty()) return false;
    std::size_t selected_cluster_index = clusters.size();
    double cluster_evidence_sum = 0.0;
    for (std::size_t index = 0; index < clusters.size(); ++index)
    {
        summarizeCluster(local_candidates, &clusters[index]);
        cluster_evidence_sum += clusters[index].evidence;
        if (std::find(clusters[index].members.begin(),
                      clusters[index].members.end(), selected_index) !=
            clusters[index].members.end())
        {
            selected_cluster_index = index;
        }
    }
    if (selected_cluster_index >= clusters.size() ||
        cluster_evidence_sum <= 0.0)
    {
        return false;
    }

    cv::Matx22d added_covariance = cv::Matx22d::zeros();
    double nearest_competing_distance =
        std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < clusters.size(); ++index)
    {
        const Cluster& cluster = clusters[index];
        const double probability = cluster.evidence / cluster_evidence_sum;
        const cv::Vec2d offset = cluster.centroid_en;
        added_covariance += probability *
            (cluster.scatter_en + cv::Matx22d(
                offset[0] * offset[0], offset[0] * offset[1],
                offset[1] * offset[0], offset[1] * offset[1]));
        if (index != selected_cluster_index)
        {
            nearest_competing_distance = std::min(
                nearest_competing_distance,
                cv::norm(cluster.centroid_en -
                         clusters[selected_cluster_index].centroid_en));
        }
    }
    added_covariance(0, 1) = 0.5 *
        (added_covariance(0, 1) + added_covariance(1, 0));
    added_covariance(1, 0) = added_covariance(0, 1);
    const cv::Matx22d final_covariance =
        selected->covariance_enu + added_covariance;
    double final_sigma_minor_m = 0.0;
    double final_sigma_major_m = 0.0;
    if (!covarianceSigmas(final_covariance, &final_sigma_minor_m,
                          &final_sigma_major_m))
    {
        return false;
    }

    selected->covariance_enu = final_covariance;
    selected->covariance_sigma_minor_m = final_sigma_minor_m;
    selected->covariance_sigma_major_m = final_sigma_major_m;
    summary->valid_candidate_count = candidates.size();
    summary->cluster_count = clusters.size();
    summary->selected_cluster_size =
        clusters[selected_cluster_index].members.size();
    summary->selected_cluster_spread_m =
        clusters[selected_cluster_index].spread_m;
    if (std::isfinite(nearest_competing_distance))
    {
        summary->nearest_competing_cluster_distance_m =
            nearest_competing_distance;
    }
    summary->added_covariance_enu = added_covariance;
    summary->final_sigma_minor_m = final_sigma_minor_m;
    summary->final_sigma_major_m = final_sigma_major_m;
    return true;
}

}  // namespace loose_vpr_matcher
