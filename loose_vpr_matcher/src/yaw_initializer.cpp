#include "loose_vpr_matcher/yaw_initializer.h"

#include "loose_vpr_common/planar_math.h"

#include <rclcpp/rclcpp.hpp>

#include <cmath>

namespace loose_vpr_matcher
{

YawInitializer::YawInitializer(int required_consistent, double max_angle_difference_deg)
    : required_consistent_(required_consistent),
      max_angle_difference_deg_(max_angle_difference_deg)
{
}

void YawInitializer::reset()
{
    confirmation_count_ = 0;
    sin_sum_ = 0.0;
    cos_sum_ = 0.0;
    mean_offset_deg_ = 0.0;
    complete_ = false;
}

bool YawInitializer::confirm(uint64_t query_id, double estimate_deg, double camera_yaw_deg,
                             double* confirmed_deg, int* confirmation_count)
{
    if (complete_ || !std::isfinite(estimate_deg) || !std::isfinite(camera_yaw_deg))
        return false;

    estimate_deg = loose_vpr_common::normalizeAngleDegrees(estimate_deg);
    camera_yaw_deg = loose_vpr_common::normalizeAngleDegrees(camera_yaw_deg);
    // Under the VINS-Fusion-compatible +yaw propagation convention,
    // north_rotation-camera_yaw is invariant across query timestamps. Compare
    // that invariant instead of raw image angles so ordinary vehicle turns do
    // not break confirmation.
    const double offset_deg = loose_vpr_common::normalizeAngleDegrees(
        estimate_deg - camera_yaw_deg);
    const double difference_deg = confirmation_count_ > 0
        ? std::abs(loose_vpr_common::normalizeAngleDegrees(
              offset_deg - mean_offset_deg_)) : 0.0;
    if (confirmation_count_ == 0 || difference_deg > max_angle_difference_deg_)
    {
        if (confirmation_count_ > 0)
        {
            RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] reset yaw confirmation at query=%lu: offset %.2fdeg differs from %.2fdeg by %.2fdeg",
                     static_cast<unsigned long>(query_id), offset_deg,
                     mean_offset_deg_, difference_deg);
        }
        const double radians = loose_vpr_common::degreesToRadians(offset_deg);
        sin_sum_ = std::sin(radians);
        cos_sum_ = std::cos(radians);
        confirmation_count_ = 1;
    }
    else
    {
        const double radians = loose_vpr_common::degreesToRadians(offset_deg);
        sin_sum_ += std::sin(radians);
        cos_sum_ += std::cos(radians);
        ++confirmation_count_;
    }
    mean_offset_deg_ = loose_vpr_common::normalizeAngleDegrees(
        loose_vpr_common::radiansToDegrees(std::atan2(sin_sum_, cos_sum_)));
    if (confirmation_count) *confirmation_count = confirmation_count_;

    if (confirmation_count_ < required_consistent_)
    {
        RCLCPP_WARN(rclcpp::get_logger("loose_vpr_matcher"), "[LooseVprMatcher] provisional north rotation %.2fdeg (VIO-invariant offset %.2fdeg) at query=%lu; confirmation %d/%d",
                 estimate_deg, mean_offset_deg_, static_cast<unsigned long>(query_id),
                 confirmation_count_, required_consistent_);
        return false;
    }

    complete_ = true;
    if (confirmed_deg)
        *confirmed_deg = loose_vpr_common::normalizeAngleDegrees(
            mean_offset_deg_ + camera_yaw_deg);
    return true;
}

}  // namespace loose_vpr_matcher
