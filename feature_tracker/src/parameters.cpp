#include "parameters.h"
#include <stdexcept>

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

void readParameters(rclcpp::Node &node)
{
    const std::string config_file = node.declare_parameter<std::string>("config_file", "");
    if (config_file.empty())
        throw std::runtime_error("required parameter 'config_file' is empty");
    RCLCPP_INFO(node.get_logger(), "Loaded config_file: %s", config_file.c_str());

    cv::FileStorage fsSettings(config_file, cv::FileStorage::READ);
    if(!fsSettings.isOpened())
        throw std::runtime_error("cannot open feature tracker configuration: " + config_file);

    const std::string VINS_FOLDER_PATH = node.declare_parameter<std::string>("vins_folder", "");
    RCLCPP_INFO(node.get_logger(), "Loaded vins_folder: %s", VINS_FOLDER_PATH.c_str());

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
        RCLCPP_WARN(node.get_logger(), "image_resize_scale <= 0; using 1.0");
        IMAGE_RESIZE_SCALE = 1.0;
    }
    if (IMAGE_RESIZE && std::abs(IMAGE_RESIZE_SCALE - 1.0) > 1e-9)
    {
        ROW = (int)std::round(ROW * IMAGE_RESIZE_SCALE);
        COL = (int)std::round(COL * IMAGE_RESIZE_SCALE);
    }
    if (FISHEYE == 1)
    {
        const std::string default_mask = VINS_FOLDER_PATH.empty()
            ? "config/fisheye_mask.jpg"
            : VINS_FOLDER_PATH + (VINS_FOLDER_PATH.back() == '/' ? "" : "/") + "config/fisheye_mask.jpg";
        FISHEYE_MASK = node.declare_parameter<std::string>("fisheye_mask", default_mask);
    }
    CAM_NAMES.push_back(config_file);

    WINDOW_SIZE = 20;
    STEREO_TRACK = false;
    FOCAL_LENGTH = 460;
    PUB_THIS_FRAME = false;

    RCLCPP_INFO(node.get_logger(), "frontend RANSAC: %s (reject_feature=%d, F_threshold=%.3f px)",
             REJECT_FEATURE == 1 ? "enabled" : "disabled",
             REJECT_FEATURE, F_THRESHOLD);
    RCLCPP_INFO(node.get_logger(), "forward-backward optical flow: %s (flow_back=%d)",
             FLOW_BACK != 0 ? "enabled" : "disabled", FLOW_BACK);
    RCLCPP_INFO(node.get_logger(), "image resize: %s (scale=%.4f, geometry=%dx%d)",
             IMAGE_RESIZE ? "enabled" : "disabled", IMAGE_RESIZE_SCALE,
             COL, ROW);

    if (FREQ == 0)
        FREQ = 100;

    fsSettings.release();


}
