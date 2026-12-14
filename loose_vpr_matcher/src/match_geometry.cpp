#include "loose_vpr_matcher/match_geometry.h"

#include "loose_vpr_common/planar_math.h"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>

namespace loose_vpr_matcher
{
namespace
{

constexpr double kMaximumNormalEquationCondition = 1.0e12;

bool mapHomographyPoint(const cv::Matx33d& homography,
                        const cv::Point2d& point,
                        cv::Point2d* mapped)
{
    if (mapped == nullptr) return false;
    const double denominator = homography(2, 0) * point.x +
                               homography(2, 1) * point.y +
                               homography(2, 2);
    if (!std::isfinite(denominator) || std::abs(denominator) < 1e-12)
        return false;
    mapped->x = (homography(0, 0) * point.x +
                 homography(0, 1) * point.y +
                 homography(0, 2)) / denominator;
    mapped->y = (homography(1, 0) * point.x +
                 homography(1, 1) * point.y +
                 homography(1, 2)) / denominator;
    return std::isfinite(mapped->x) && std::isfinite(mapped->y);
}

bool homographyJacobian(const cv::Matx33d& homography,
                        const cv::Point2d& point,
                        cv::Matx22d* jacobian)
{
    if (jacobian == nullptr) return false;
    const double denominator = homography(2, 0) * point.x +
                               homography(2, 1) * point.y + homography(2, 2);
    if (!std::isfinite(denominator) || std::abs(denominator) < 1e-12)
        return false;
    cv::Point2d mapped;
    if (!mapHomographyPoint(homography, point, &mapped)) return false;
    const double inverse_denominator = 1.0 / denominator;
    *jacobian = cv::Matx22d(
        (homography(0, 0) - mapped.x * homography(2, 0)) * inverse_denominator,
        (homography(0, 1) - mapped.x * homography(2, 1)) * inverse_denominator,
        (homography(1, 0) - mapped.y * homography(2, 0)) * inverse_denominator,
        (homography(1, 1) - mapped.y * homography(2, 1)) * inverse_denominator);
    for (const double value : jacobian->val)
        if (!std::isfinite(value)) return false;
    if (std::abs(cv::determinant(*jacobian)) <= 1e-12)
    {
        *jacobian = cv::Matx22d::all(
            std::numeric_limits<double>::quiet_NaN());
        return false;
    }
    return true;
}

// Linearize the eight-parameter Homography about the RANSAC solution and
// propagate its normal-equation covariance to the query principal point.
// Query/satellite coordinates are normalized first so that the condition
// test measures geometry rather than raw pixel magnitudes.
bool estimatePrincipalProjectionCovariancePx(
    const cv::Matx33d& homography,
    const std::vector<cv::Point2f>& inlier_query,
    const std::vector<cv::Point2f>& inlier_sat,
    const cv::Point2d& principal_point,
    const cv::Point2d& mapped_principal_point,
    double query_scale,
    cv::Matx22d* covariance_px)
{
    if (covariance_px == nullptr || inlier_query.size() != inlier_sat.size() ||
        inlier_query.size() <= 4 || !std::isfinite(query_scale) ||
        query_scale <= 0.0)
        return false;

    double satellite_squared_spread = 0.0;
    for (const cv::Point2f& point : inlier_sat)
    {
        const double dx = point.x - mapped_principal_point.x;
        const double dy = point.y - mapped_principal_point.y;
        satellite_squared_spread += dx * dx + dy * dy;
    }
    const double satellite_scale = std::sqrt(
        satellite_squared_spread / static_cast<double>(inlier_sat.size()));
    if (!std::isfinite(satellite_scale) || satellite_scale < 1.0)
        return false;

    const cv::Matx33d query_from_normalized(
        query_scale, 0.0, principal_point.x,
        0.0, query_scale, principal_point.y,
        0.0, 0.0, 1.0);
    const cv::Matx33d satellite_to_normalized(
        1.0 / satellite_scale, 0.0,
        -mapped_principal_point.x / satellite_scale,
        0.0, 1.0 / satellite_scale,
        -mapped_principal_point.y / satellite_scale,
        0.0, 0.0, 1.0);
    cv::Matx33d normalized_homography =
        satellite_to_normalized * homography * query_from_normalized;
    if (!std::isfinite(normalized_homography(2, 2)) ||
        std::abs(normalized_homography(2, 2)) < 1e-12)
        return false;
    normalized_homography *= 1.0 / normalized_homography(2, 2);

    cv::Matx<double, 8, 8> normal = cv::Matx<double, 8, 8>::zeros();
    double residual_sum_sq = 0.0;
    for (size_t index = 0; index < inlier_query.size(); ++index)
    {
        const double x = (inlier_query[index].x - principal_point.x) / query_scale;
        const double y = (inlier_query[index].y - principal_point.y) / query_scale;
        const double denominator = normalized_homography(2, 0) * x +
                                   normalized_homography(2, 1) * y + 1.0;
        if (!std::isfinite(denominator) || std::abs(denominator) < 1e-12)
            return false;
        const double inverse_denominator = 1.0 / denominator;
        const double predicted_x =
            (normalized_homography(0, 0) * x +
             normalized_homography(0, 1) * y +
             normalized_homography(0, 2)) * inverse_denominator;
        const double predicted_y =
            (normalized_homography(1, 0) * x +
             normalized_homography(1, 1) * y +
             normalized_homography(1, 2)) * inverse_denominator;
        const double observed_x =
            (inlier_sat[index].x - mapped_principal_point.x) / satellite_scale;
        const double observed_y =
            (inlier_sat[index].y - mapped_principal_point.y) / satellite_scale;
        const double residual_x = observed_x - predicted_x;
        const double residual_y = observed_y - predicted_y;
        residual_sum_sq += residual_x * residual_x + residual_y * residual_y;

        const double jacobian_x[8] = {
            x * inverse_denominator, y * inverse_denominator,
            inverse_denominator, 0.0, 0.0, 0.0,
            -predicted_x * x * inverse_denominator,
            -predicted_x * y * inverse_denominator};
        const double jacobian_y[8] = {
            0.0, 0.0, 0.0, x * inverse_denominator,
            y * inverse_denominator, inverse_denominator,
            -predicted_y * x * inverse_denominator,
            -predicted_y * y * inverse_denominator};
        for (int row = 0; row < 8; ++row)
        {
            for (int column = 0; column < 8; ++column)
            {
                normal(row, column) += jacobian_x[row] * jacobian_x[column] +
                                       jacobian_y[row] * jacobian_y[column];
            }
        }
    }

    const cv::Mat normal_matrix(8, 8, CV_64F,
                                const_cast<double*>(normal.val));
    const cv::SVD decomposition(normal_matrix, cv::SVD::NO_UV);
    if (decomposition.w.total() != 8) return false;
    const double largest_singular_value = decomposition.w.at<double>(0);
    const double smallest_singular_value = decomposition.w.at<double>(7);
    if (!std::isfinite(largest_singular_value) ||
        !std::isfinite(smallest_singular_value) ||
        largest_singular_value <= 0.0 || smallest_singular_value <= 0.0 ||
        largest_singular_value / smallest_singular_value >
            kMaximumNormalEquationCondition)
        return false;

    cv::Mat inverse_normal;
    if (cv::invert(normal_matrix, inverse_normal, cv::DECOMP_SVD) == 0.0)
        return false;
    const double degrees_of_freedom =
        2.0 * static_cast<double>(inlier_query.size()) - 8.0;
    const double residual_variance = residual_sum_sq / degrees_of_freedom;
    if (!std::isfinite(residual_variance) || residual_variance < 0.0)
        return false;
    inverse_normal *= residual_variance;

    // The normalized query principal point is (0, 0), so its projected
    // coordinates are the Homography translation parameters h02 and h12.
    const double scale_sq = satellite_scale * satellite_scale;
    *covariance_px = cv::Matx22d(
        inverse_normal.at<double>(2, 2) * scale_sq,
        inverse_normal.at<double>(2, 5) * scale_sq,
        inverse_normal.at<double>(5, 2) * scale_sq,
        inverse_normal.at<double>(5, 5) * scale_sq);
    (*covariance_px)(0, 1) = 0.5 *
        ((*covariance_px)(0, 1) + (*covariance_px)(1, 0));
    (*covariance_px)(1, 0) = (*covariance_px)(0, 1);
    for (const double value : covariance_px->val)
        if (!std::isfinite(value)) return false;
    const double trace = (*covariance_px)(0, 0) + (*covariance_px)(1, 1);
    const double discriminant = std::hypot(
        (*covariance_px)(0, 0) - (*covariance_px)(1, 1),
        2.0 * (*covariance_px)(0, 1));
    return trace >= 0.0 && trace + 1e-10 >= discriminant;
}

bool finalizeCovariance(double minimum_sigma_m,
                        cv::Matx22d* covariance,
                        double* sigma_minor_m,
                        double* sigma_major_m)
{
    if (covariance == nullptr || sigma_minor_m == nullptr ||
        sigma_major_m == nullptr)
        return false;
    (*covariance)(0, 1) = 0.5 *
        ((*covariance)(0, 1) + (*covariance)(1, 0));
    (*covariance)(1, 0) = (*covariance)(0, 1);
    for (const double value : covariance->val)
        if (!std::isfinite(value)) return false;
    const double trace = (*covariance)(0, 0) + (*covariance)(1, 1);
    const double discriminant = std::hypot(
        (*covariance)(0, 0) - (*covariance)(1, 1),
        2.0 * (*covariance)(0, 1));
    double minimum_eigenvalue = 0.5 * (trace - discriminant);
    double maximum_eigenvalue = 0.5 * (trace + discriminant);
    if (!std::isfinite(minimum_eigenvalue) ||
        !std::isfinite(maximum_eigenvalue) || maximum_eigenvalue < 0.0)
        return false;
    if (minimum_eigenvalue < -1e-8 * std::max(1.0, maximum_eigenvalue))
        return false;
    minimum_eigenvalue = std::max(0.0, minimum_eigenvalue);
    const double minimum_variance = minimum_sigma_m * minimum_sigma_m;
    if (minimum_eigenvalue < minimum_variance)
    {
        const double added_variance = minimum_variance - minimum_eigenvalue;
        (*covariance)(0, 0) += added_variance;
        (*covariance)(1, 1) += added_variance;
        minimum_eigenvalue += added_variance;
        maximum_eigenvalue += added_variance;
    }
    *sigma_minor_m = std::sqrt(minimum_eigenvalue);
    *sigma_major_m = std::sqrt(maximum_eigenvalue);
    return std::isfinite(*sigma_minor_m) && std::isfinite(*sigma_major_m);
}

}  // namespace

bool estimatePrincipalAffineDisagreement(
    const std::vector<cv::Point2f>& query_points,
    const std::vector<cv::Point2f>& satellite_points,
    const cv::Point2d& principal, const cv::Point2d& mapped_principal,
    cv::Point2d* disagreement)
{
    if (!disagreement || query_points.size() != satellite_points.size() ||
        query_points.size() < 4) return false;
    double squared_spread = 0;
    for (const auto& point : query_points)
    {
        const cv::Point2d delta = cv::Point2d(point) - principal;
        squared_spread += delta.dot(delta);
    }
    const double scale = std::sqrt(squared_spread / query_points.size());
    if (!std::isfinite(scale) || scale < 1) return false;
    cv::Mat design(static_cast<int>(query_points.size()), 3, CV_64F);
    cv::Mat positions(static_cast<int>(query_points.size()), 2, CV_64F);
    for (size_t i = 0; i < query_points.size(); ++i)
    {
        design.at<double>(i, 0) = (query_points[i].x - principal.x) / scale;
        design.at<double>(i, 1) = (query_points[i].y - principal.y) / scale;
        design.at<double>(i, 2) = 1;
        positions.at<double>(i, 0) = satellite_points[i].x - mapped_principal.x;
        positions.at<double>(i, 1) = satellite_points[i].y - mapped_principal.y;
    }
    const cv::SVD decomposition(design, cv::SVD::NO_UV);
    if (decomposition.w.at<double>(2) < 1e-8 * decomposition.w.at<double>(0))
        return false;
    cv::Mat coefficients;
    if (!cv::solve(design, positions, coefficients, cv::DECOMP_SVD)) return false;
    *disagreement = cv::Point2d(coefficients.at<double>(2, 0), coefficients.at<double>(2, 1));
    return std::isfinite(disagreement->x) && std::isfinite(disagreement->y);
}

PrincipalResampling estimatePrincipalResampling(
    const std::vector<cv::Point2f>& query_points,
    const std::vector<cv::Point2f>& satellite_points,
    const cv::Point2d& principal, const cv::Point2d& mapped_principal,
    int samples)
{
    PrincipalResampling result;
    result.evaluated = true;
    if (query_points.size() != satellite_points.size() ||
        query_points.size() < 8 || samples < 16 || samples > 256)
        return result;
    // Local RNG: the same correspondences produce the same envelope, and
    // evaluating this evidence cannot perturb OpenCV's RANSAC random state.
    cv::RNG random(0x5052494e43495041ULL);
    std::vector<cv::Point2d> displacements;
    for (int sample = 0; sample < samples; ++sample)
    {
        std::vector<cv::Point2f> query, satellite;
        std::vector<int> unique;
        for (size_t i = 0; i < query_points.size(); ++i)
        {
            const int index = random.uniform(0, static_cast<int>(query_points.size()));
            query.push_back(query_points[index]);
            satellite.push_back(satellite_points[index]);
            unique.push_back(index);
        }
        std::sort(unique.begin(), unique.end());
        unique.erase(std::unique(unique.begin(), unique.end()), unique.end());
        if (unique.size() < 4) continue;
        const cv::Mat fitted = cv::findHomography(query, satellite, 0);
        if (fitted.empty()) continue;
        cv::Point2d projected;
        if (!mapHomographyPoint(cv::Matx33d(fitted), principal, &projected))
            continue;
        const cv::Point2d displacement = projected - mapped_principal;
        if (std::isfinite(displacement.dot(displacement)))
            displacements.push_back(displacement);
    }
    result.successful_samples = static_cast<int>(displacements.size());
    if (result.successful_samples < 3 * samples / 4) return result;
    std::sort(displacements.begin(), displacements.end(),
              [](const cv::Point2d& a, const cv::Point2d& b) {
                  return a.dot(a) < b.dot(b);
              });
    const size_t p95_index = static_cast<size_t>(
        std::ceil(.95 * displacements.size())) - 1;
    result.displacement_p95_px = cv::norm(displacements[p95_index]);
    // Trim the top 5% near-pole fits, while retaining the measured 95% radial
    // envelope as an isotropic floor. This is a sensitivity bound, not a
    // claim of calibrated Gaussian measurement noise.
    for (size_t i = 0; i <= p95_index; ++i)
    {
        const cv::Point2d& d = displacements[i];
        result.covariance_px += cv::Matx22d(d.x * d.x, d.x * d.y,
                                           d.x * d.y, d.y * d.y);
    }
    result.covariance_px *= 1.0 / static_cast<double>(p95_index + 1);
    const double floor_variance =
        result.displacement_p95_px * result.displacement_p95_px / 5.991;
    const double trace = result.covariance_px(0, 0) + result.covariance_px(1, 1);
    const double smallest = .5 * (trace - std::hypot(
        result.covariance_px(0, 0) - result.covariance_px(1, 1),
        2.0 * result.covariance_px(0, 1)));
    result.covariance_px += cv::Matx22d::eye() * std::max(0.0, floor_variance - smallest);
    result.valid = true;
    return result;
}

bool loadQueryGeometry(const vpr_loose_msgs::msg::LooseVprQuery& query, cv::Mat* image,
                       cv::Mat* valid_mask, cv::Mat* camera_matrix,
                       std::string* error, bool allow_non_nadir_diagnostic)
{
    if (!image || !valid_mask || !camera_matrix)
    {
        if (error) *error = "query geometry output is null";
        return false;
    }
    try
    {
        *image = cv_bridge::toCvCopy(query.image, sensor_msgs::image_encodings::BGR8)->image;
        *valid_mask = cv_bridge::toCvCopy(
            query.valid_mask, sensor_msgs::image_encodings::MONO8)->image;
    }
    catch (const cv_bridge::Exception& exception)
    {
        if (error) *error = exception.what();
        return false;
    }
    if (!query.image_is_rectified ||
        (!query.image_is_virtual_nadir && !allow_non_nadir_diagnostic) ||
        image->empty() || valid_mask->empty() ||
        image->size() != valid_mask->size() || valid_mask->type() != CV_8UC1 ||
        query.camera_info.width != static_cast<uint32_t>(image->cols) ||
        query.camera_info.height != static_cast<uint32_t>(image->rows))
    {
        if (error) *error =
            "query virtual-nadir image/mask/camera geometry is inconsistent";
        return false;
    }
    *camera_matrix = cv::Mat(3, 3, CV_64F);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            camera_matrix->at<double>(r, c) = query.camera_info.k[r * 3 + c];
    if (camera_matrix->at<double>(0, 0) <= 0.0 || camera_matrix->at<double>(1, 1) <= 0.0)
    {
        if (error) *error = "CameraInfo has invalid focal length";
        return false;
    }
    return true;
}

CandidateEvaluation evaluateCandidate(
    const vpr_loose_msgs::msg::LooseVprQuery& query,
    const cv::Mat& image,
    const cv::Mat& camera_matrix,
    const FeatureMatrix& query_features,
    const SatelliteTile& tile,
    const std::vector<std::pair<int, int>>& matches,
    const SatelliteGeoreference& satellite_georeference,
    const MatcherConfig& config,
    const std::vector<float>* match_scores,
    CandidatePointDiagnostics* point_diagnostics)
{
    (void)query;
    CandidateEvaluation result;
    result.tile_id = tile.tile_id;
    result.raw_matches = static_cast<int>(matches.size());
    if (point_diagnostics != nullptr)
    {
        *point_diagnostics = CandidatePointDiagnostics();
        point_diagnostics->satellite_width = tile.width;
        point_diagnostics->satellite_height = tile.height;
        point_diagnostics->query_principal_point_px = cv::Point2d(
            camera_matrix.at<double>(0, 2), camera_matrix.at<double>(1, 2));
        point_diagnostics->matches.reserve(matches.size());
    }
    std::vector<cv::Point2f> query_points, sat_points;
    query_points.reserve(matches.size());
    sat_points.reserve(matches.size());
    for (size_t index = 0; index < matches.size(); ++index)
    {
        const auto& match = matches[index];
        query_points.emplace_back(query_features(1, match.first), query_features(2, match.first));
        sat_points.emplace_back(tile.features(1, match.second), tile.features(2, match.second));
        if (point_diagnostics != nullptr)
        {
            MatchPointDiagnostic diagnostic;
            diagnostic.match_index = static_cast<int>(index);
            diagnostic.query_feature_index = match.first;
            diagnostic.satellite_feature_index = match.second;
            if (match_scores != nullptr && index < match_scores->size())
                diagnostic.lightglue_score = (*match_scores)[index];
            diagnostic.query_point_px = cv::Point2d(
                query_points.back().x, query_points.back().y);
            diagnostic.satellite_point_px = cv::Point2d(
                sat_points.back().x, sat_points.back().y);
            point_diagnostics->matches.push_back(diagnostic);
        }
    }
    if (result.raw_matches < config.min_raw_matches) return result;
    std::vector<uint8_t> inlier_mask;
    const cv::Mat h = cv::findHomography(query_points, sat_points, cv::RANSAC,
                                         config.ransac_reprojection_px, inlier_mask, 2000, 0.995);
    if (h.empty() || inlier_mask.size() != matches.size()) return result;
    const cv::Matx33d hm(h);
    if (point_diagnostics != nullptr)
    {
        point_diagnostics->homography_valid = true;
        point_diagnostics->homography = hm;
        mapHomographyPoint(
            hm, point_diagnostics->query_principal_point_px,
            &point_diagnostics->mapped_principal_point_px);
        for (size_t index = 0; index < matches.size(); ++index)
        {
            MatchPointDiagnostic& diagnostic =
                point_diagnostics->matches[index];
            diagnostic.ransac_inlier = inlier_mask[index] != 0;
            cv::Point2d projected;
            if (!mapHomographyPoint(hm, diagnostic.query_point_px, &projected))
                continue;
            diagnostic.projected_satellite_point_px = projected;
            diagnostic.residual_px = projected - diagnostic.satellite_point_px;
            diagnostic.residual_norm_px = cv::norm(diagnostic.residual_px);
        }
    }

    std::vector<cv::Point2f> inlier_query, inlier_sat;
    double sum_sq = 0.0;
    std::vector<double> residual_norms;
    residual_norms.reserve(matches.size());
    for (size_t i = 0; i < matches.size(); ++i)
    {
        if (!inlier_mask[i]) continue;
        cv::Point2d predicted_double;
        if (!mapHomographyPoint(
                hm,
                cv::Point2d(query_points[i].x, query_points[i].y),
                &predicted_double))
            return result;
        const cv::Point2f predicted(
            static_cast<float>(predicted_double.x),
            static_cast<float>(predicted_double.y));
        const cv::Point2f delta = predicted - sat_points[i];
        const double residual_norm = cv::norm(delta);
        sum_sq += residual_norm * residual_norm;
        residual_norms.push_back(residual_norm);
        inlier_query.push_back(query_points[i]);
        inlier_sat.push_back(sat_points[i]);
    }
    result.inliers = static_cast<int>(inlier_query.size());
    result.ratio = result.raw_matches > 0 ? static_cast<double>(result.inliers) / result.raw_matches : 0.0;
    result.rmse_px = result.inliers > 0 ? std::sqrt(sum_sq / result.inliers)
                                       : std::numeric_limits<double>::quiet_NaN();
    if (!residual_norms.empty())
    {
        std::sort(residual_norms.begin(), residual_norms.end());
        result.reprojection_mean_px =
            std::accumulate(residual_norms.begin(), residual_norms.end(), 0.0) /
            residual_norms.size();
        const size_t middle = residual_norms.size() / 2;
        result.reprojection_median_px = residual_norms.size() % 2 == 0
            ? 0.5 * (residual_norms[middle - 1] + residual_norms[middle])
            : residual_norms[middle];
        const size_t p95_index = std::min(
            residual_norms.size() - 1,
            static_cast<size_t>(std::ceil(0.95 * residual_norms.size())) - 1);
        result.reprojection_p95_px = residual_norms[p95_index];
        result.reprojection_max_px = residual_norms.back();
    }
    if (result.inliers < config.min_inliers || result.ratio < config.min_inlier_ratio ||
        !std::isfinite(result.rmse_px) || result.rmse_px > config.max_reprojection_rmse_px)
        return result;

    const double cx = camera_matrix.at<double>(0, 2);
    const double cy = camera_matrix.at<double>(1, 2);
    const cv::Point2f principal_point(
        static_cast<float>(cx), static_cast<float>(cy));
    std::vector<cv::Point2f> hull;
    cv::convexHull(inlier_query, hull);
    result.coverage = std::abs(cv::contourArea(hull)) /
        std::max(1.0, static_cast<double>(image.cols * image.rows));
    if (hull.size() >= 3)
    {
        result.principal_hull_signed_distance_px =
            cv::pointPolygonTest(hull, principal_point, true);
        result.principal_inside_inlier_hull =
            result.principal_hull_signed_distance_px >= 0.0 ? 1 : 0;
    }
    result.principal_local_radius_px =
        0.1 * std::hypot(static_cast<double>(image.cols),
                         static_cast<double>(image.rows));
    double nearest_distance = std::numeric_limits<double>::infinity();
    for (const cv::Point2f& point : inlier_query)
    {
        const double distance = cv::norm(point - principal_point);
        nearest_distance = std::min(nearest_distance, distance);
        if (distance <= result.principal_local_radius_px)
            ++result.principal_local_inlier_count;
    }
    if (std::isfinite(nearest_distance))
        result.principal_nearest_inlier_distance_px = nearest_distance;
    if (result.coverage < config.min_inlier_coverage)
    {
        result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_LOW_GEOMETRIC_QUALITY;
        return result;
    }

    // The reported camera position is H * principal_point, so a globally
    // plausible homography is not enough: the inliers must also support that
    // particular query location. Derive the required support from the
    // existing inlier threshold instead of adding another tuning parameter.
    const int required_local_support = std::max(2, config.min_inliers / 4);
    result.principal_support_strong =
        result.principal_inside_inlier_hull == 1 &&
        result.principal_local_inlier_count >= required_local_support;
    const bool unsupported_extrapolation =
        result.principal_inside_inlier_hull == 0 &&
        result.principal_local_inlier_count == 0;
    const bool unsupported_interior_gap =
        result.principal_local_inlier_count == 0 &&
        std::isfinite(result.principal_nearest_inlier_distance_px) &&
        result.principal_nearest_inlier_distance_px >
            2.0 * result.principal_local_radius_px;
    if (unsupported_extrapolation || unsupported_interior_gap)
    {
        result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_LOW_GEOMETRIC_QUALITY;
        return result;
    }

    std::vector<uint8_t> yaw_mask;
    const cv::Mat query_to_sat_affine = cv::estimateAffinePartial2D(
        inlier_query, inlier_sat, yaw_mask, cv::RANSAC,
        config.ransac_reprojection_px, 2000, 0.99, 10);
    if (!query_to_sat_affine.empty() && yaw_mask.size() == inlier_query.size())
    {
        const cv::Matx23d affine(query_to_sat_affine);
        double yaw_sum_sq = 0.0;
        int yaw_inliers = 0;
        for (size_t index = 0; index < inlier_query.size(); ++index)
        {
            if (!yaw_mask[index]) continue;
            const cv::Point2f& point = inlier_query[index];
            const cv::Point2f predicted(
                affine(0, 0) * point.x + affine(0, 1) * point.y + affine(0, 2),
                affine(1, 0) * point.x + affine(1, 1) * point.y + affine(1, 2));
            const cv::Point2f delta = predicted - inlier_sat[index];
            yaw_sum_sq += delta.dot(delta);
            ++yaw_inliers;
        }
        if (yaw_inliers > 0)
        {
            result.yaw_correction_deg = loose_vpr_common::radiansToDegrees(
                std::atan2(affine(0, 1), affine(0, 0)));
            result.yaw_affine_rmse_px = std::sqrt(yaw_sum_sq / yaw_inliers);
            result.yaw_estimate_valid = yaw_inliers >= config.yaw_init_min_inliers &&
                static_cast<double>(yaw_inliers) / inlier_query.size() >= config.yaw_init_min_inlier_ratio &&
                std::isfinite(result.yaw_affine_rmse_px) &&
                result.yaw_affine_rmse_px <= config.yaw_init_max_affine_rmse_px;
        }
    }
    cv::Point2d mapped_sat_double;
    if (!mapHomographyPoint(hm, cv::Point2d(cx, cy), &mapped_sat_double))
    {
        result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_GEOREFERENCE_ERROR;
        return result;
    }
    // The local derivative is diagnostic data. A numerically degenerate
    // Jacobian must not reject an otherwise valid georeferenced candidate;
    // the existing covariance path below will conservatively fall back.
    homographyJacobian(hm, cv::Point2d(cx, cy),
                       &result.homography_jacobian_px);
    const cv::Point2f mapped_sat(
        static_cast<float>(mapped_sat_double.x),
        static_cast<float>(mapped_sat_double.y));
    if (mapped_sat.x < 0.0F || mapped_sat.y < 0.0F ||
        mapped_sat.x >= static_cast<float>(tile.width) ||
        mapped_sat.y >= static_cast<float>(tile.height) ||
        !satellite_georeference.pixelToWGS84(tile.tile_id, mapped_sat.x, mapped_sat.y,
                                              &result.lon, &result.lat))
    {
        result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_GEOREFERENCE_ERROR;
        return result;
    }
    double metres_per_pixel = 0.0;
    if (!satellite_georeference.metresPerPixel(tile.tile_id, mapped_sat.x, mapped_sat.y,
                                               &metres_per_pixel))
    {
        result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_GEOREFERENCE_ERROR;
        return result;
    }
    const double hull_extrapolation_px =
        std::isfinite(result.principal_hull_signed_distance_px)
            ? std::max(0.0, -result.principal_hull_signed_distance_px)
            : result.principal_local_radius_px;
    const double sparse_support_px =
        std::isfinite(result.principal_nearest_inlier_distance_px)
            ? std::max(0.0, result.principal_nearest_inlier_distance_px -
                                0.25 * result.principal_local_radius_px)
            : result.principal_local_radius_px;
    const double support_count_deficit = std::max(
        0.0, static_cast<double>(required_local_support -
                                 result.principal_local_inlier_count) /
                 required_local_support);
    const double sparse_count_px =
        0.25 * result.principal_local_radius_px * support_count_deficit;
    const double support_penalty_px = result.principal_support_strong
        ? 0.0 : std::max({hull_extrapolation_px, sparse_support_px,
                          sparse_count_px});
    result.principal_support_sigma_m = support_penalty_px * metres_per_pixel;
    result.legacy_covariance_sigma_m = std::max(
        config.minimum_sigma_m,
        std::sqrt(
            config.map_registration_sigma_m * config.map_registration_sigma_m +
            std::pow(result.rmse_px * metres_per_pixel, 2.0) +
            std::pow(result.principal_support_sigma_m, 2.0)));

    cv::Matx22d projection_covariance_px;
    cv::Matx22d pixel_to_enu;
    result.projection_covariance_valid =
        estimatePrincipalProjectionCovariancePx(
            hm, inlier_query, inlier_sat, cv::Point2d(cx, cy),
            mapped_sat_double,
            0.5 * std::hypot(static_cast<double>(image.cols),
                             static_cast<double>(image.rows)),
            &projection_covariance_px) &&
        satellite_georeference.pixelToLocalEnuJacobian(
            tile.tile_id, mapped_sat.x, mapped_sat.y, &pixel_to_enu);
    if (result.projection_covariance_valid)
    {
        result.projection_covariance_px = projection_covariance_px;
        result.pixel_to_enu_jacobian_m_per_px = pixel_to_enu;
        result.query_to_enu_jacobian_m_per_px = pixel_to_enu *
                                                result.homography_jacobian_px;
        // Retain reprojection RMSE as an irreducible local model-error term;
        // parameter uncertainty contributes separately and may be anisotropic.
        projection_covariance_px(0, 0) += result.rmse_px * result.rmse_px;
        projection_covariance_px(1, 1) += result.rmse_px * result.rmse_px;
        result.covariance_enu = pixel_to_enu * projection_covariance_px *
                                pixel_to_enu.t();
        const double map_variance = config.map_registration_sigma_m *
                                    config.map_registration_sigma_m;
        result.covariance_enu(0, 0) += map_variance;
        result.covariance_enu(1, 1) += map_variance;
    }
    else
    {
        // A numerically singular projection cannot justify a small covariance.
        // Use at least one local-support radius, in addition to the legacy
        // support-distance estimate, for this exceptional fallback path.
        result.covariance_fallback_used = true;
        const double singular_geometry_sigma_m = std::max(
            result.principal_support_sigma_m,
            result.principal_local_radius_px * metres_per_pixel);
        const double sigma = std::sqrt(
            config.map_registration_sigma_m * config.map_registration_sigma_m +
            std::pow(result.rmse_px * metres_per_pixel, 2.0) +
            std::pow(singular_geometry_sigma_m, 2.0));
        result.covariance_enu = cv::Matx22d::eye() * sigma * sigma;
    }
    if (config.principal_model_disagreement_enabled ||
        config.principal_extrapolation_gate_enabled)
    {
        cv::Point2d disagreement;
        cv::Matx22d jacobian;
        if (estimatePrincipalAffineDisagreement(
                inlier_query, inlier_sat, cv::Point2d(cx, cy), mapped_sat_double,
                &disagreement) &&
            satellite_georeference.pixelToLocalEnuJacobian(
                tile.tile_id, mapped_sat.x, mapped_sat.y, &jacobian))
        {
            // A virtual-nadir observation should not gain high confidence
            // merely by fitting an unconstrained projective model. Preserve
            // H's position; represent its disagreement with the less flexible
            // affine model as directed model uncertainty. Neither is truth.
            result.principal_model_disagreement_px = cv::norm(disagreement);
            const cv::Vec2d delta = jacobian * cv::Vec2d(disagreement.x, disagreement.y);
            result.principal_model_disagreement_m = cv::norm(delta);
            if (config.principal_model_disagreement_enabled)
            {
                result.covariance_enu += cv::Matx22d(
                    delta[0] * delta[0], delta[0] * delta[1],
                    delta[0] * delta[1], delta[1] * delta[1]);
            }
        }
    }
    if (config.principal_resampling_enabled)
    {
        result.principal_resampling = estimatePrincipalResampling(
            inlier_query, inlier_sat, cv::Point2d(cx, cy), mapped_sat_double,
            config.principal_resampling_samples);
        if (result.principal_resampling.valid)
        {
            cv::Matx22d jacobian;
            if (!satellite_georeference.pixelToLocalEnuJacobian(
                    tile.tile_id, mapped_sat.x, mapped_sat.y, &jacobian))
            {
                result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_GEOREFERENCE_ERROR;
                return result;
            }
            result.covariance_enu += jacobian *
                result.principal_resampling.covariance_px * jacobian.t();
        }
        else
        {
            // Do not publish a small covariance when most refits fail.
            const double fallback_sigma =
                result.principal_local_radius_px * metres_per_pixel;
            result.covariance_enu += cv::Matx22d::eye() * fallback_sigma * fallback_sigma;
        }
    }
    if (!finalizeCovariance(
            config.minimum_sigma_m, &result.covariance_enu,
            &result.covariance_sigma_minor_m,
            &result.covariance_sigma_major_m))
    {
        result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_GEOREFERENCE_ERROR;
        return result;
    }
    // Keep all computed diagnostics for rejected candidates. This joint rule
    // does not replace H's position or use a Fusion prediction/GT. One or two
    // nearby matches cannot make substantial, model-dependent extrapolation
    // safe merely by crossing the earlier local-support count threshold.
    result.principal_extrapolation_gate_rejected =
        config.principal_extrapolation_gate_enabled &&
        !result.principal_support_strong &&
        result.principal_inside_inlier_hull == 0 &&
        hull_extrapolation_px >
            config.principal_extrapolation_gate_min_distance_ratio *
                result.principal_local_radius_px &&
        std::isfinite(result.principal_model_disagreement_m) &&
        result.principal_model_disagreement_m >
            config.principal_extrapolation_gate_max_model_disagreement_m;
    if (result.principal_extrapolation_gate_rejected)
    {
        result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_LOW_GEOMETRIC_QUALITY;
        return result;
    }
    result.status = vpr_loose_msgs::msg::LooseVprMeasurement::STATUS_VALID;
    return result;
}

}  // namespace loose_vpr_matcher
