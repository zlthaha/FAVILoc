#pragma once

#include <cstdint>

namespace loose_vpr_matcher
{

class YawInitializer
{
public:
    YawInitializer(int required_consistent, double max_angle_difference_deg);

    void reset();
    bool complete() const { return complete_; }
    bool confirm(uint64_t query_id, double estimate_deg, double camera_yaw_deg,
                 double* confirmed_deg, int* confirmation_count);

private:
    int required_consistent_;
    double max_angle_difference_deg_;
    int confirmation_count_ = 0;
    double sin_sum_ = 0.0;
    double cos_sum_ = 0.0;
    double mean_offset_deg_ = 0.0;
    bool complete_ = false;
};

}  // namespace loose_vpr_matcher
