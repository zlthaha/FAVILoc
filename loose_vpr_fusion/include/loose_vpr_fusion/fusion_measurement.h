#pragma once

#include "loose_vpr_fusion/fusion_config.h"
#include "loose_vpr_fusion/fusion_geodesy.h"
#include "loose_vpr_fusion/fusion_types.h"

#include <vpr_loose_msgs/msg/loose_vpr_measurement.hpp>

#include <deque>
#include <string>

namespace loose_vpr_fusion
{

// Validates the wire contract and converts a matcher result into the internal
// ENU/VIO observation used by the fusion state machine.
class FusionMeasurementAdapter
{
public:
    explicit FusionMeasurementAdapter(const FusionConfig& config);

    bool validPositionMeasurement(
        const vpr_loose_msgs::msg::LooseVprMeasurement& measurement) const;

    // Rotates the raw Matcher covariance into the Fusion ENU origin without
    // applying any Fusion-side minimum-noise floor.
    bool matcherCovarianceEn(
        const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
        const FusionGeodesy& geodesy,
        Eigen::Matrix2d* covariance_en) const;

    // Associates an exposure with the optimized VIO pose carrying the same
    // camera timestamp. No offset, nearest-neighbour lookup, or interpolation
    // is applied because VINS already uses td internally for IMU integration.
    bool associateOdometry(
        const std::deque<OdomSample>& history,
        const rclcpp::Time& exposure_stamp,
        OdometryAssociation* association,
        std::string* failure_reason = nullptr) const;

    Observation makeObservation(
        const vpr_loose_msgs::msg::LooseVprMeasurement& measurement,
        const OdomSample& odometry,
        const FusionGeodesy& geodesy) const;

    TemporalConsistencyDiagnostic evaluateTemporalConsistency(
        const TemporalConsistencyReference& reference,
        const Observation& observation,
        const Eigen::Matrix2d& effective_covariance_en,
        double global_yaw_rad,
        double vio_translation_scale) const;

private:
    FusionGeodesyConfig geodesy_config_;
    FusionMeasurementConfig measurement_config_;
    FusionBootstrapConfig bootstrap_config_;
};

}  // namespace loose_vpr_fusion
