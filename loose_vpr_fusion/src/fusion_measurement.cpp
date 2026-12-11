#include "loose_vpr_fusion/fusion_measurement.h"

#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <vector>

namespace loose_vpr_fusion
{

FusionMeasurementAdapter::FusionMeasurementAdapter(const FusionConfig& config)
    : geodesy_config_(config.geodesy),
      measurement_config_(config.measurement),
      bootstrap_config_(config.bootstrap)
{
}

bool FusionMeasurementAdapter::validPositionMeasurement(
    const vpr_loose_msgs::msg::LooseVprMeasurement& measurement) const
{
    if (measurement.contract_version !=
            vpr_loose_msgs::msg::LooseVprMeasurement::CONTRACT_VERSION ||
        measurement.header.frame_id.empty() || measurement.tile_id.empty() ||
        (measurement.candidate_source !=
             vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_GLOBAL_RETRIEVAL &&
         measurement.candidate_source !=
             vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION) ||
        (measurement.fused_prediction_valid &&
         (!std::isfinite(measurement.fused_prediction_east_m) ||
          !std::isfinite(measurement.fused_prediction_north_m) ||
          !std::isfinite(measurement.predicted_tile_distance_m) ||
          measurement.predicted_tile_distance_m < 0.0 ||
          measurement.predicted_tile_id.empty())) ||
        (measurement.candidate_source ==
             vpr_loose_msgs::msg::LooseVprMeasurement::SOURCE_FUSED_POSITION_PREDICTION &&
         !measurement.fused_prediction_valid) ||
        !measurement.extrinsic_valid ||
        measurement.extrinsic_stamp != measurement.header.stamp ||
        measurement.extrinsic_time_error.sec != 0 ||
        measurement.extrinsic_time_error.nanosec != 0 ||
        measurement.covariance_type ==
            vpr_loose_msgs::msg::LooseVprMeasurement::COVARIANCE_UNKNOWN ||
        !std::isfinite(measurement.longitude_deg) ||
        !std::isfinite(measurement.latitude_deg) ||
        measurement.longitude_deg < -180.0 ||
        measurement.longitude_deg > 180.0 ||
        std::abs(measurement.latitude_deg) >= 89.999)
    {
        return false;
    }

    const Eigen::Vector3d translation_bc(
        measurement.body_to_camera.translation.x,
        measurement.body_to_camera.translation.y,
        measurement.body_to_camera.translation.z);
    const Eigen::Quaterniond orientation_bc(
        measurement.body_to_camera.rotation.w,
        measurement.body_to_camera.rotation.x,
        measurement.body_to_camera.rotation.y,
        measurement.body_to_camera.rotation.z);
    if (!translation_bc.allFinite() || !orientation_bc.coeffs().allFinite() ||
        orientation_bc.squaredNorm() < 0.5 ||
        orientation_bc.squaredNorm() > 1.5)
    {
        return false;
    }

    Eigen::Matrix2d covariance;
    covariance << measurement.horizontal_covariance_enu[0],
                  measurement.horizontal_covariance_enu[1],
                  measurement.horizontal_covariance_enu[2],
                  measurement.horizontal_covariance_enu[3];
    if (!covariance.allFinite() ||
        std::abs(covariance(0, 1) - covariance(1, 0)) > 1e-6)
    {
        return false;
    }
    covariance = 0.5 * (covariance + covariance.transpose());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> covariance_solver(
        covariance);
    return covariance_solver.info() == Eigen::Success &&
        covariance_solver.eigenvalues().minCoeff() > 0.0;
}

bool FusionMeasurementAdapter::matcherCovarianceEn(
    const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
    const FusionGeodesy& geodesy,
    Eigen::Matrix2d* covariance_en) const
{
    if (!covariance_en) return false;

    Eigen::Matrix2d reported_covariance;
    reported_covariance << measurement.horizontal_covariance_enu[0],
                           measurement.horizontal_covariance_enu[1],
                           measurement.horizontal_covariance_enu[2],
                           measurement.horizontal_covariance_enu[3];
    if (!reported_covariance.allFinite()) return false;
    reported_covariance = 0.5 *
        (reported_covariance + reported_covariance.transpose());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> covariance_solver(
        reported_covariance);
    if (covariance_solver.info() != Eigen::Success ||
        covariance_solver.eigenvalues().minCoeff() <= 0.0)
    {
        return false;
    }

    double east = 0.0;
    double north = 0.0;
    double up = 0.0;
    std::vector<double> tangent_rotation(9, 0.0);
    geodesy.forward(
        measurement.latitude_deg, measurement.longitude_deg,
        geodesy_config_.origin_altitude_m,
        &east, &north, &up, &tangent_rotation);
    Eigen::Matrix2d tangent_to_origin;
    tangent_to_origin << tangent_rotation[0], tangent_rotation[1],
                         tangent_rotation[3], tangent_rotation[4];
    *covariance_en = tangent_to_origin * reported_covariance *
        tangent_to_origin.transpose();
    *covariance_en = 0.5 * (*covariance_en + covariance_en->transpose());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> rotated_solver(
        *covariance_en);
    return covariance_en->allFinite() &&
        rotated_solver.info() == Eigen::Success &&
        rotated_solver.eigenvalues().minCoeff() > 0.0;
}

bool FusionMeasurementAdapter::associateOdometry(
    const std::deque<OdomSample>& history,
    const rclcpp::Time& exposure_stamp,
    OdometryAssociation* association,
    std::string* failure_reason) const
{
    if (!association) return false;
    *association = OdometryAssociation();
    association->exposure_stamp = exposure_stamp;
    association->target_stamp = exposure_stamp;
    const auto reject = [failure_reason](const std::string& reason) {
        if (failure_reason) *failure_reason = reason;
        return false;
    };
    if (history.empty()) return reject("odometry history is empty");

    const auto exact = std::find_if(
        history.begin(), history.end(),
        [&association](const OdomSample& sample) {
            return sample.stamp == association->target_stamp;
        });
    if (exact != history.end())
    {
        association->sample = *exact;
        association->mode = OdometryAssociationMode::kExact;
        return true;
    }
    return reject("no exact optimized VIO pose at the camera timestamp");
}

Observation FusionMeasurementAdapter::makeObservation(
    const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
    const OdomSample& odometry, const FusionGeodesy& geodesy) const
{
    Observation observation;
    observation.stamp = rclcpp::Time(measurement.header.stamp);
    observation.exposure_stamp = rclcpp::Time(measurement.header.stamp);
    observation.odometry_association_mode = OdometryAssociationMode::kExact;
    observation.query_id = measurement.query_id;
    observation.tile_id = measurement.tile_id;

    // Extrinsic translation.
    const Eigen::Vector3d translation_bc(
        measurement.body_to_camera.translation.x,
        measurement.body_to_camera.translation.y,
        measurement.body_to_camera.translation.z);
    observation.body_to_camera_translation = translation_bc;
    // Extrinsic translation in the VINS world frame.
    const Eigen::Vector3d camera_offset_v =
        odometry.orientation_vb.toRotationMatrix() * translation_bc;
    // Camera position in the VINS world frame.
    const Eigen::Vector3d camera_position_v =
        odometry.position_v + camera_offset_v;
    // camera position X/Y in VINS world frame (Z is ignored)
    observation.camera_position_v = camera_position_v.head<2>();
    // Horizontal camera lever arm with VINS yaw removed; roll/pitch effects are retained.
    observation.camera_offset_body_heading =
        loose_vpr_common::rotationMatrix2d(-loose_vpr_common::quaternionYawRadians(odometry.orientation_vb)) *
        camera_offset_v.head<2>();

    double east = 0.0;
    double north = 0.0;
    double up = 0.0;
    std::vector<double> tangent_rotation(9, 0.0);
    geodesy.forward(
        measurement.latitude_deg, measurement.longitude_deg,
        geodesy_config_.origin_altitude_m,
        &east, &north, &up, &tangent_rotation);
    observation.map_position_en = Eigen::Vector2d(east, north);

    Eigen::Matrix2d tangent_to_origin;
    tangent_to_origin << tangent_rotation[0], tangent_rotation[1],
                         tangent_rotation[3], tangent_rotation[4];
    Eigen::Matrix2d reported_covariance;
    reported_covariance << measurement.horizontal_covariance_enu[0],
                           measurement.horizontal_covariance_enu[1],
                           measurement.horizontal_covariance_enu[2],
                           measurement.horizontal_covariance_enu[3];
    observation.matcher_covariance_en = tangent_to_origin * reported_covariance *
        tangent_to_origin.transpose();
    observation.matcher_covariance_en = 0.5 *
        (observation.matcher_covariance_en +
         observation.matcher_covariance_en.transpose());
    observation.covariance_en = observation.matcher_covariance_en;
    observation.covariance_en.diagonal().array() +=
        measurement_config_.minimum_sigma_m *
        measurement_config_.minimum_sigma_m;
    return observation;
}

TemporalConsistencyDiagnostic
FusionMeasurementAdapter::evaluateTemporalConsistency(
    const TemporalConsistencyReference& reference,
    const Observation& observation,
    const Eigen::Matrix2d& effective_covariance_en,
    double global_yaw_rad,
    double vio_translation_scale) const
{
    TemporalConsistencyDiagnostic diagnostic;
    diagnostic.evaluated = true;
    diagnostic.query_id = observation.query_id;
    diagnostic.stamp = observation.stamp;
    diagnostic.reference_valid = reference.valid;
    if (!reference.valid) return diagnostic;

    diagnostic.reference_query_id = reference.observation.query_id;
    diagnostic.reference_stamp = reference.observation.stamp;
    const Eigen::Vector2d delta_camera_v =
        observation.camera_position_v -
        reference.observation.camera_position_v;
    diagnostic.baseline_m = delta_camera_v.norm();
    diagnostic.baseline_sufficient =
        diagnostic.baseline_m >= bootstrap_config_.min_sample_separation_m;

    // Interpolate a slowly varying log scale between the two observations.
    const double reference_scale = std::max(
        bootstrap_config_.scale_min,
        std::min(bootstrap_config_.scale_max,
                 reference.vio_translation_scale));
    const double current_scale = std::max(
        bootstrap_config_.scale_min,
        std::min(bootstrap_config_.scale_max, vio_translation_scale));
    const double interval_scale = std::sqrt(reference_scale * current_scale);
    const Eigen::Vector2d expected_delta_en = interval_scale *
        loose_vpr_common::rotationMatrix2d(global_yaw_rad) * delta_camera_v;
    const Eigen::Vector2d measured_delta_en =
        observation.map_position_en - reference.observation.map_position_en;
    diagnostic.residual_en = measured_delta_en - expected_delta_en;
    diagnostic.residual_m = diagnostic.residual_en.norm();

    const double delta_time_sec = std::max(
        0.0, (observation.stamp - reference.observation.stamp).seconds());
    const double process_variance =
        std::pow(measurement_config_.innovation_minimum_sigma_m, 2.0) +
        std::pow(measurement_config_.innovation_drift_sigma_per_sqrt_m, 2.0) *
            expected_delta_en.norm() +
        std::pow(measurement_config_.innovation_random_walk_m_per_sqrt_s, 2.0) *
            delta_time_sec;
    Eigen::Matrix2d covariance = effective_covariance_en +
        reference.effective_covariance_en +
        process_variance * Eigen::Matrix2d::Identity();
    covariance = 0.5 * (covariance + covariance.transpose());
    const Eigen::LDLT<Eigen::Matrix2d> solver(covariance);
    if (solver.info() != Eigen::Success || !solver.isPositive())
        return diagnostic;

    diagnostic.chi2 =
        diagnostic.residual_en.dot(solver.solve(diagnostic.residual_en));
    diagnostic.consistent = diagnostic.baseline_sufficient &&
        std::isfinite(diagnostic.chi2) &&
        diagnostic.residual_m <= bootstrap_config_.ransac_threshold_m &&
        diagnostic.chi2 <= measurement_config_.innovation_chi2_gate;
    return diagnostic;
}

}  // namespace loose_vpr_fusion
