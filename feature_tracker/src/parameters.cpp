#include "parameters.h"

std::string IMAGE_TOPIC;
std::string IMU_TOPIC;
std::vector<std::string> CAM_NAMES;
std::string FISHEYE_MASK;
int MAX_CNT;
int MIN_DIST;
int WINDOW_SIZE;
int FREQ;
double F_THRESHOLD;
int REJECT_FEATURE;
int FLOW_BACK;
int SHOW_TRACK;
int STEREO_TRACK;
int EQUALIZE;
int ROW;
int COL;
int FOCAL_LENGTH;
int FISHEYE;
int IMAGE_RESIZE = 0;
double IMAGE_RESIZE_SCALE = 1.0;
bool PUB_THIS_FRAME;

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
    std::string VINS_FOLDER_PATH = readParam<std::string>(n, "vins_folder");

    fsSettings["image_topic"] >> IMAGE_TOPIC;
    fsSettings["imu_topic"] >> IMU_TOPIC;
    MAX_CNT = fsSettings["max_cnt"];
    MIN_DIST = fsSettings["min_dist"];
    ROW = fsSettings["image_height"];
    COL = fsSettings["image_width"];
    FREQ = fsSettings["freq"];
    F_THRESHOLD = fsSettings["F_threshold"];
    REJECT_FEATURE = 0;
    if (!fsSettings["reject_feature"].empty())
        fsSettings["reject_feature"] >> REJECT_FEATURE;
    FLOW_BACK = 0;
    if (!fsSettings["flow_back"].empty())
        fsSettings["flow_back"] >> FLOW_BACK;
    SHOW_TRACK = fsSettings["show_track"];
    EQUALIZE = fsSettings["equalize"];
    FISHEYE = fsSettings["fisheye"];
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
        ROW = (int)std::round(ROW * IMAGE_RESIZE_SCALE);
        COL = (int)std::round(COL * IMAGE_RESIZE_SCALE);
    }
    if (FISHEYE == 1)
        n.param<std::string>("fisheye_mask", FISHEYE_MASK,
                             VINS_FOLDER_PATH + "config/fisheye_mask.jpg");
    CAM_NAMES.push_back(config_file);

    WINDOW_SIZE = 20;
    STEREO_TRACK = false;
    FOCAL_LENGTH = 460;
    PUB_THIS_FRAME = false;

    ROS_INFO("frontend RANSAC: %s (reject_feature=%d, F_threshold=%.3f px)",
             REJECT_FEATURE == 1 ? "enabled" : "disabled",
             REJECT_FEATURE, F_THRESHOLD);
    ROS_INFO("forward-backward optical flow: %s (flow_back=%d)",
             FLOW_BACK != 0 ? "enabled" : "disabled", FLOW_BACK);
    ROS_INFO("image resize: %s (scale=%.4f, geometry=%dx%d)",
             IMAGE_RESIZE ? "enabled" : "disabled", IMAGE_RESIZE_SCALE,
             COL, ROW);

    if (FREQ == 0)
        FREQ = 100;

    fsSettings.release();


}
