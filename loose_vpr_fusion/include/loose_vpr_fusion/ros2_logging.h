#pragma once

#include <rclcpp/rclcpp.hpp>

#include <cstdint>

namespace loose_vpr_fusion
{

inline rclcpp::Clock& loggingClock()
{
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}

}  // namespace loose_vpr_fusion

#define FUSION_LOGGER rclcpp::get_logger("loose_vpr_fusion")
#define FUSION_INFO(...) RCLCPP_INFO(FUSION_LOGGER, __VA_ARGS__)
#define FUSION_WARN(...) RCLCPP_WARN(FUSION_LOGGER, __VA_ARGS__)
#define FUSION_ERROR(...) RCLCPP_ERROR(FUSION_LOGGER, __VA_ARGS__)
#define FUSION_FATAL(...) RCLCPP_FATAL(FUSION_LOGGER, __VA_ARGS__)
#define FUSION_WARN_ONCE(...) RCLCPP_WARN_ONCE(FUSION_LOGGER, __VA_ARGS__)
#define FUSION_WARN_THROTTLE(seconds, ...) \
    RCLCPP_WARN_THROTTLE(FUSION_LOGGER, loose_vpr_fusion::loggingClock(), \
        static_cast<int64_t>((seconds) * 1000.0), __VA_ARGS__)
#define FUSION_INFO_THROTTLE(seconds, ...) \
    RCLCPP_INFO_THROTTLE(FUSION_LOGGER, loose_vpr_fusion::loggingClock(), \
        static_cast<int64_t>((seconds) * 1000.0), __VA_ARGS__)
#define FUSION_ERROR_THROTTLE(seconds, ...) \
    RCLCPP_ERROR_THROTTLE(FUSION_LOGGER, loose_vpr_fusion::loggingClock(), \
        static_cast<int64_t>((seconds) * 1000.0), __VA_ARGS__)
