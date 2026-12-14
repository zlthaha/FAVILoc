#pragma once

#include "utility/ros2_compat.h"
#include <vector>
#include <eigen3/Eigen/Dense>
#include "utility/utility.h"
#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>
#include <fstream>
#include <cmath>
#include <algorithm>

const double FOCAL_LENGTH = 460.0;
const int WINDOW_SIZE = 10;
const int NUM_OF_CAM = 1;
const int NUM_OF_F = 1000;
//#define UNIT_SPHERE_ERROR

extern double INIT_DEPTH;
extern double MIN_PARALLAX;
extern int ESTIMATE_EXTRINSIC;

extern double ACC_N, ACC_W;
extern double GYR_N, GYR_W;

extern std::vector<Eigen::Matrix3d> RIC;
extern std::vector<Eigen::Vector3d> TIC;
extern Eigen::Vector3d G;

extern double BIAS_ACC_THRESHOLD;
extern double BIAS_GYR_THRESHOLD;
extern double FAR_THRESHOLD;
extern int USE_FAR_WEIGHTING;
extern double SOLVER_TIME;
extern int NUM_ITERATIONS;
extern std::string EX_CALIB_RESULT_PATH;
extern std::string VINS_RESULT_PATH;
extern std::string IMU_TOPIC;
extern double TD;
extern double TR;
extern int ESTIMATE_TD;
extern int ROLLING_SHUTTER;
extern double ROW, COL;
// Minimum pixel parallax used by relativePose() during visual-inertial
// initialization. This is separate from keyframe_parallax, which controls
// keyframe insertion in FeatureManager.
extern double INITIAL_RELATIVE_PARALLAX_PX;
// Initialization policy. "legacy" runs the original VIO-only visual/IMU
// alignment; "gnss_assisted" initializes metric scale and ENU from GNSS.
extern std::string INITIALIZATION_MODE;
extern std::string GNSS_TOPIC;
extern int GNSS_INIT_MIN_SAMPLES;
extern double GNSS_INIT_MIN_BASELINE_M;
extern double GNSS_INIT_ASSOCIATION_TOLERANCE_SEC;
extern double GNSS_INIT_MAX_POSITION_SIGMA_M;
extern double GNSS_INIT_MAX_SPEED_MPS;
extern double GNSS_INIT_MAX_RMSE_M;
extern int GNSS_INIT_ANCHOR_OPTIMIZATIONS;
// Optional initial zero-mean bias prior.  The *_VAR names are retained for
// compatibility with VINS-Fusion; the factor uses them as the scale of the
// residual (i.e. sqrt information is 1 / value).
extern int USE_INITIAL_BIAS_PRIOR;
extern double INITIAL_BAS_VAR, INITIAL_BGS_VAR;
extern int FAILURE_DETECTION_ENABLED;

// Optional stricter visual-inertial initialization gate. When enabled,
// initialization requires enough long-lived tracks and limits the fraction
// of newly detected features, matching the stability checks used by
// VINS-Fusion. Defaults preserve the historical Mono behaviour.
extern int STRICT_INITIALIZATION_FEATURES;
extern int MIN_LONG_TRACK_NUM;
extern double MAX_NEW_FEATURE_RATIO;

// Input image geometry controls.  The feature tracker and estimator read the
// same values from the runtime YAML.  Scaling is applied in the tracker and
// reflected here for rolling-shutter row coordinates.
extern int IMAGE_RESIZE;
extern double IMAGE_RESIZE_SCALE;


void readParameters(rclcpp::Node &node);

enum SIZE_PARAMETERIZATION
{
    SIZE_POSE = 7,
    SIZE_SPEEDBIAS = 9,
    SIZE_FEATURE = 1
};

enum StateOrder
{
    O_P = 0,
    O_R = 3,
    O_V = 6,
    O_BA = 9,
    O_BG = 12
};

enum NoiseOrder
{
    O_AN = 0,
    O_GN = 3,
    O_AW = 6,
    O_GW = 9
};
