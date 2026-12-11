#pragma once
#include <rclcpp/rclcpp.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <cmath>

extern int ROW;
extern int COL;
extern int FOCAL_LENGTH;
const int NUM_OF_CAM = 1;


extern std::string IMAGE_TOPIC;
extern std::string IMU_TOPIC;
extern std::string FISHEYE_MASK;
extern std::vector<std::string> CAM_NAMES;
extern int MAX_CNT;
extern int MIN_DIST;
extern int WINDOW_SIZE;
extern int FREQ;
extern double F_THRESHOLD;
// Feature outlier rejection: 0 disables frontend RANSAC, 1 enables F-RANSAC.
extern int REJECT_FEATURE;
// Forward-backward LK consistency check. 0 disables it, 1 enables it.
extern int FLOW_BACK;
extern int SHOW_TRACK;
extern int STEREO_TRACK;
extern int EQUALIZE;
extern int FISHEYE;
extern int IMAGE_RESIZE;
extern double IMAGE_RESIZE_SCALE;
extern bool PUB_THIS_FRAME;

void readParameters(rclcpp::Node &node);
