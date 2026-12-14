#ifndef FEATURE_UTILS_H
#define FEATURE_UTILS_H

#include <opencv2/opencv.hpp>
#include <vector>
#include <string>
#include <Eigen/Core>
#include "camodocal/camera_models/Camera.h"

typedef Eigen::Matrix<float, 259, Eigen::Dynamic> SpFeatures;

enum FeatureMode
{
	MINDIST = 0, // 1) Min dist-based feature extraction, referring to VINS-Mono.
	GRID = 1     // 2) Grid-based feature extraction, inspried by https://github.com/KumarRobotics/msckf_vio.
};

struct SuperPointConfig {
  int max_keypoints = 512;
  float keypoint_threshold = 0.004f;
  int remove_borders = 4;
  int dla_core = -1;
  int resize_long_edge = 512;
  int resize_width = 512;
  int resize_height = 512;
  std::vector<std::string> input_tensor_names;
  std::vector<std::string> output_tensor_names;
  std::string onnx_file;
  std::string engine_file;
};

struct PointMatcherConfig {
  int matcher = 0;
  int image_width = 512;
  int image_height = 512;
  int dla_core = -1;
  float match_threshold = 0.1f;
  int ransac_type = 0;  // used only when outlier_rejection is true: 0 = F, 1 = H
  std::vector<std::string> input_tensor_names;
  std::vector<std::string> output_tensor_names;
  std::string onnx_file;
  std::string engine_file;
};

// 函数声明
void scaleCameraIfNeeded(camodocal::CameraPtr &camera);

bool inBorder(const cv::Point2f &pt, int col, int row);
double distance(cv::Point2f pt1, cv::Point2f pt2);
void reduceVector(std::vector<cv::Point2f> &v, std::vector<uchar> status);
void reduceVector(std::vector<int> &v, std::vector<uchar> status);
bool sort_by_response(const cv::KeyPoint &a, const cv::KeyPoint &b);

cv::Point2f FeaturePoint(const SpFeatures& features, int idx);
cv::Mat convertToGrayscale(const cv::Mat& img);

#endif // FEATURE_UTILS_H
