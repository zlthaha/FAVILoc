#pragma once
#include <eigen3/Eigen/Dense>
#include <iostream>
#include "../factor/imu_factor.h"
#include "../utility/utility.h"
#include "../utility/ros2_compat.h"
#include <map>
#include "../feature_manager.h"

using namespace Eigen;
using namespace std;

class ImageFrame
{
    public:
        ImageFrame(){};
        ImageFrame(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>>& _points, double _t):t{_t},is_key_frame{false}
        {
            points = _points;
        };
        map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>> > > points;
        double t;
        Matrix3d R;
        Vector3d T;
        IntegrationBase *pre_integration;
        bool is_key_frame;
};

// Compatibility helper retained for old tools; production dispatch uses only
// VisualIMUAlignmentWithKnownScale below.
bool VisualIMUAlignment(map<double, ImageFrame> &all_image_frame,
                        Vector3d* Bgs, Vector3d &g, VectorXd &x);

// Same alignment as VisualIMUAlignment, but with the metric translation scale
// supplied by an external source (GNSS).  The scale is not re-estimated from
// the degenerate monocular VIO window.
bool VisualIMUAlignmentWithKnownScale(map<double, ImageFrame> &all_image_frame,
                                      Vector3d* Bgs, Vector3d &g,
                                      double scale, VectorXd &x);
