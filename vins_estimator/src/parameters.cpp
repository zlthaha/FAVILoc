#include "parameters.h"

double INIT_DEPTH;
double MIN_PARALLAX;
double ACC_N, ACC_W;
double GYR_N, GYR_W;

std::vector<Eigen::Matrix3d> RIC;
std::vector<Eigen::Vector3d> TIC;

Eigen::Vector3d G{0.0, 0.0, 9.8};

double BIAS_ACC_THRESHOLD;
double BIAS_GYR_THRESHOLD;
double FAR_THRESHOLD = 0.02;
int USE_FAR_WEIGHTING = 1;
double SOLVER_TIME;
int NUM_ITERATIONS;
int ESTIMATE_EXTRINSIC;
int ESTIMATE_TD;
int ROLLING_SHUTTER;
std::string EX_CALIB_RESULT_PATH;
std::string VINS_RESULT_PATH;
std::string IMU_TOPIC;
double ROW, COL;
double TD, TR;
int USE_INITIAL_BIAS_PRIOR = 0;
double INITIAL_BAS_VAR = 0.01;
double INITIAL_BGS_VAR = 0.01;
int FAILURE_DETECTION_ENABLED = 1;
int STRICT_INITIALIZATION_FEATURES = 0;
int MIN_LONG_TRACK_NUM = 40;
double MAX_NEW_FEATURE_RATIO = 0.1;
int IMAGE_RESIZE = 0;
double IMAGE_RESIZE_SCALE = 1.0;
double INITIAL_RELATIVE_PARALLAX_PX = 30.0;
std::string INITIALIZATION_MODE = "gnss_assisted";
std::string GNSS_TOPIC = "/mavros/global_position/global";
int GNSS_INIT_MIN_SAMPLES = 5;
double GNSS_INIT_MIN_BASELINE_M = 5.0;
double GNSS_INIT_ASSOCIATION_TOLERANCE_SEC = 0.08;
double GNSS_INIT_MAX_POSITION_SIGMA_M = 8.0;
double GNSS_INIT_MAX_SPEED_MPS = 30.0;
double GNSS_INIT_MAX_RMSE_M = 8.0;
int GNSS_INIT_ANCHOR_OPTIMIZATIONS = 12;

template <typename T>
T readParam(ros::NodeHandle &n, std::string name)
{
    T ans;
    if (n.getParam(name, ans))
    {
        ROS_INFO_STREAM("Loaded " << name << ": " << ans);
    }
    else
    {
        ROS_ERROR_STREAM("Failed to load " << name);
        n.shutdown();
    }
    return ans;
}

void readParameters(ros::NodeHandle &n)
{
    std::string config_file;
    config_file = readParam<std::string>(n, "config_file");
    cv::FileStorage fsSettings(config_file, cv::FileStorage::READ);
    if(!fsSettings.isOpened())
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }

    fsSettings["imu_topic"] >> IMU_TOPIC;

    SOLVER_TIME = fsSettings["max_solver_time"];
    NUM_ITERATIONS = fsSettings["max_num_iterations"];
    MIN_PARALLAX = fsSettings["keyframe_parallax"];
    MIN_PARALLAX = MIN_PARALLAX / FOCAL_LENGTH;
    if (!fsSettings["initial_relative_parallax_px"].isNone())
        INITIAL_RELATIVE_PARALLAX_PX =
            (double)fsSettings["initial_relative_parallax_px"];
    if (INITIAL_RELATIVE_PARALLAX_PX <= 0.0)
    {
        ROS_WARN("initial_relative_parallax_px <= 0; using 30 px");
        INITIAL_RELATIVE_PARALLAX_PX = 30.0;
    }
    ROS_INFO("initial relative-pose parallax: %.2f px",
             INITIAL_RELATIVE_PARALLAX_PX);
    if (!fsSettings["initialization_mode"].isNone())
        fsSettings["initialization_mode"] >> INITIALIZATION_MODE;
    if (INITIALIZATION_MODE != "legacy" &&
        INITIALIZATION_MODE != "gnss_assisted")
    {
        ROS_WARN("initialization_mode must be legacy or gnss_assisted; using gnss_assisted");
        INITIALIZATION_MODE = "gnss_assisted";
    }
    ROS_INFO("VIO initialization mode: %s", INITIALIZATION_MODE.c_str());

    if (INITIALIZATION_MODE == "gnss_assisted" &&
        !fsSettings["gnss_topic"].isNone())
        fsSettings["gnss_topic"] >> GNSS_TOPIC;
    if (!fsSettings["gnss_init_min_samples"].isNone())
        GNSS_INIT_MIN_SAMPLES = (int)fsSettings["gnss_init_min_samples"];
    if (!fsSettings["gnss_init_min_baseline_m"].isNone())
        GNSS_INIT_MIN_BASELINE_M = (double)fsSettings["gnss_init_min_baseline_m"];
    if (!fsSettings["gnss_init_association_tolerance_sec"].isNone())
        GNSS_INIT_ASSOCIATION_TOLERANCE_SEC =
            (double)fsSettings["gnss_init_association_tolerance_sec"];
    if (!fsSettings["gnss_init_max_position_sigma_m"].isNone())
        GNSS_INIT_MAX_POSITION_SIGMA_M =
            (double)fsSettings["gnss_init_max_position_sigma_m"];
    if (!fsSettings["gnss_init_max_speed_mps"].isNone())
        GNSS_INIT_MAX_SPEED_MPS = (double)fsSettings["gnss_init_max_speed_mps"];
    if (!fsSettings["gnss_init_max_rmse_m"].isNone())
        GNSS_INIT_MAX_RMSE_M = (double)fsSettings["gnss_init_max_rmse_m"];
    if (!fsSettings["gnss_init_anchor_optimizations"].isNone())
        GNSS_INIT_ANCHOR_OPTIMIZATIONS =
            (int)fsSettings["gnss_init_anchor_optimizations"];
    GNSS_INIT_MIN_SAMPLES = std::max(GNSS_INIT_MIN_SAMPLES, 3);
    GNSS_INIT_MIN_BASELINE_M = std::max(GNSS_INIT_MIN_BASELINE_M, 1.0);
    GNSS_INIT_ANCHOR_OPTIMIZATIONS =
        std::max(GNSS_INIT_ANCHOR_OPTIMIZATIONS, 1);
    ROS_INFO("GNSS initialization: topic=%s min_samples=%d min_baseline=%.2f m tolerance=%.3f s",
             GNSS_TOPIC.c_str(), GNSS_INIT_MIN_SAMPLES,
             GNSS_INIT_MIN_BASELINE_M, GNSS_INIT_ASSOCIATION_TOLERANCE_SEC);

    std::string OUTPUT_PATH;
    fsSettings["output_path"] >> OUTPUT_PATH;
    VINS_RESULT_PATH = OUTPUT_PATH + "/vins_result_no_loop.txt";
    std::cout << "result path " << VINS_RESULT_PATH << std::endl;

    // create folder if not exists
    FileSystemHelper::createDirectoryIfNotExists(OUTPUT_PATH.c_str());

    std::ofstream fout(VINS_RESULT_PATH, std::ios::out);
    fout.close();

    ACC_N = fsSettings["acc_n"];
    ACC_W = fsSettings["acc_w"];
    GYR_N = fsSettings["gyr_n"];
    GYR_W = fsSettings["gyr_w"];
    G.z() = fsSettings["g_norm"];
    ROW = fsSettings["image_height"];
    COL = fsSettings["image_width"];
    if (!fsSettings["image_resize"].isNone())
        IMAGE_RESIZE = (int)fsSettings["image_resize"];
    if (!fsSettings["image_resize_scale"].isNone())
        IMAGE_RESIZE_SCALE = (double)fsSettings["image_resize_scale"];
    if (IMAGE_RESIZE_SCALE <= 0.0)
    {
        ROS_WARN("image_resize_scale <= 0; using 1.0");
        IMAGE_RESIZE_SCALE = 1.0;
    }
    if (IMAGE_RESIZE && std::abs(IMAGE_RESIZE_SCALE - 1.0) > 1e-9)
    {
        ROW = std::round(ROW * IMAGE_RESIZE_SCALE);
        COL = std::round(COL * IMAGE_RESIZE_SCALE);
    }
    ROS_INFO("ROW: %f COL: %f ", ROW, COL);

    ESTIMATE_EXTRINSIC = fsSettings["estimate_extrinsic"];
    if (ESTIMATE_EXTRINSIC == 2)
    {
        ROS_WARN("have no prior about extrinsic param, calibrate extrinsic param");
        RIC.push_back(Eigen::Matrix3d::Identity());
        TIC.push_back(Eigen::Vector3d::Zero());
        EX_CALIB_RESULT_PATH = OUTPUT_PATH + "/extrinsic_parameter.csv";

    }
    else 
    {
        if ( ESTIMATE_EXTRINSIC == 1)
        {
            ROS_WARN(" Optimize extrinsic param around initial guess!");
            EX_CALIB_RESULT_PATH = OUTPUT_PATH + "/extrinsic_parameter.csv";
        }
        if (ESTIMATE_EXTRINSIC == 0)
            ROS_WARN(" fix extrinsic param ");

        cv::Mat cv_R, cv_T;
        fsSettings["extrinsicRotation"] >> cv_R;
        fsSettings["extrinsicTranslation"] >> cv_T;
        Eigen::Matrix3d eigen_R;
        Eigen::Vector3d eigen_T;
        cv::cv2eigen(cv_R, eigen_R);
        cv::cv2eigen(cv_T, eigen_T);
        Eigen::Quaterniond Q(eigen_R);
        eigen_R = Q.normalized();
        RIC.push_back(eigen_R);
        TIC.push_back(eigen_T);
        ROS_INFO_STREAM("Extrinsic_R : " << std::endl << RIC[0]);
        ROS_INFO_STREAM("Extrinsic_T : " << std::endl << TIC[0].transpose());
        
    } 

    INIT_DEPTH = 5.0;
    BIAS_ACC_THRESHOLD = 0.1;
    BIAS_GYR_THRESHOLD = 0.1;

    if (!fsSettings["far_threshold"].isNone())
        FAR_THRESHOLD = fsSettings["far_threshold"];
    if (!fsSettings["use_far_weighting"].isNone())
        USE_FAR_WEIGHTING = fsSettings["use_far_weighting"];
    if (FAR_THRESHOLD <= 0.0)
    {
        ROS_ERROR("far_threshold must be positive");
        n.shutdown();
    }
    ROS_INFO("far feature weighting: %s, inverse-depth threshold: %.6f (depth %.2fm)",
             USE_FAR_WEIGHTING ? "enabled" : "disabled", FAR_THRESHOLD,
             1.0 / FAR_THRESHOLD);

    if (!fsSettings["use_initial_bias_prior"].isNone())
        USE_INITIAL_BIAS_PRIOR = (int)fsSettings["use_initial_bias_prior"];
    if (!fsSettings["initial_bas_var"].isNone())
        INITIAL_BAS_VAR = (double)fsSettings["initial_bas_var"];
    if (!fsSettings["initial_bgs_var"].isNone())
        INITIAL_BGS_VAR = (double)fsSettings["initial_bgs_var"];
    if (INITIAL_BAS_VAR <= 0.0 || INITIAL_BGS_VAR <= 0.0)
    {
        ROS_WARN("initial bias prior scales must be positive; disabling prior");
        USE_INITIAL_BIAS_PRIOR = 0;
        INITIAL_BAS_VAR = std::max(INITIAL_BAS_VAR, 0.01);
        INITIAL_BGS_VAR = std::max(INITIAL_BGS_VAR, 0.01);
    }
    ROS_INFO("initial Ba/Bg prior: %s (Ba scale=%.6g, Bg scale=%.6g)",
             USE_INITIAL_BIAS_PRIOR ? "enabled" : "disabled",
             INITIAL_BAS_VAR, INITIAL_BGS_VAR);
    if (!fsSettings["failure_detection_enabled"].isNone())
        FAILURE_DETECTION_ENABLED = (int)fsSettings["failure_detection_enabled"];
    if (!fsSettings["strict_initialization_features"].isNone())
        STRICT_INITIALIZATION_FEATURES = (int)fsSettings["strict_initialization_features"];
    if (!fsSettings["min_long_track_num"].isNone())
        MIN_LONG_TRACK_NUM = (int)fsSettings["min_long_track_num"];
    if (!fsSettings["max_new_feature_ratio"].isNone())
        MAX_NEW_FEATURE_RATIO = (double)fsSettings["max_new_feature_ratio"];
    if (MIN_LONG_TRACK_NUM < 0)
        MIN_LONG_TRACK_NUM = 0;
    if (MAX_NEW_FEATURE_RATIO < 0.0)
        MAX_NEW_FEATURE_RATIO = 0.0;
    ROS_INFO("initialization feature gate: %s (long_track >= %d, new/track <= %.3f)",
             STRICT_INITIALIZATION_FEATURES ? "strict" : "legacy",
             MIN_LONG_TRACK_NUM, MAX_NEW_FEATURE_RATIO);
    ROS_INFO("failure detection restart: %s",
             FAILURE_DETECTION_ENABLED ? "enabled" : "disabled");
    ROS_INFO("image resize: %s (scale=%.4f, geometry=%dx%d)",
             IMAGE_RESIZE ? "enabled" : "disabled", IMAGE_RESIZE_SCALE,
             (int)COL, (int)ROW);

    TD = fsSettings["td"];
    ESTIMATE_TD = fsSettings["estimate_td"];
    if (ESTIMATE_TD)
        ROS_INFO_STREAM("Unsynchronized sensors, online estimate time offset, initial td: " << TD);
    else
        ROS_INFO_STREAM("Synchronized sensors, fix time offset: " << TD);

    ROLLING_SHUTTER = fsSettings["rolling_shutter"];
    if (ROLLING_SHUTTER)
    {
        TR = fsSettings["rolling_shutter_tr"];
        ROS_INFO_STREAM("rolling shutter camera, read out time per line: " << TR);
    }
    else
    {
        TR = 0;
    }
    
    fsSettings.release();
}
