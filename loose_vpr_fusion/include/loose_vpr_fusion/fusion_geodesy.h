#pragma once

#include "loose_vpr_fusion/fusion_config.h"

#include <nav_msgs/msg/path.hpp>

#include <memory>
#include <string>
#include <vector>

namespace loose_vpr_fusion
{

class FusionGeodesy
{
public:
    FusionGeodesy();
    ~FusionGeodesy();

    FusionGeodesy(const FusionGeodesy&) = delete;
    FusionGeodesy& operator=(const FusionGeodesy&) = delete;

    // Loads optional ECEF-TUM GT, lets its first pose define the ENU origin,
    // and builds the GT path in the configured map frame.
    void initialize(FusionGeodesyConfig* config, const std::string& map_frame);

    bool originFromGroundTruth() const;
    const nav_msgs::msg::Path& groundTruthPath() const;

    void forward(double latitude_deg, double longitude_deg, double altitude_m,
                 double* east_m, double* north_m, double* up_m,
                 std::vector<double>* tangent_rotation = nullptr) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace loose_vpr_fusion
