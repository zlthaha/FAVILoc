#pragma once

#include "ros2_compat.h"
#include <tf2_ros/transform_broadcaster.h>
#include "CameraPoseVisualization.h"
#include <eigen3/Eigen/Dense>
#include "../estimator.h"
#include "../parameters.h"
#include <fstream>

extern RosPublisher<nav_msgs::Odometry> pub_odometry;
extern RosPublisher<nav_msgs::Odometry> pub_latest_odometry;
extern RosPublisher<nav_msgs::Path> pub_path;
extern RosPublisher<sensor_msgs::PointCloud> pub_point_cloud;
extern RosPublisher<sensor_msgs::PointCloud> pub_margin_cloud;
extern RosPublisher<visualization_msgs::Marker> pub_key_poses;
extern RosPublisher<nav_msgs::Odometry> pub_camera_pose;
extern RosPublisher<visualization_msgs::MarkerArray> pub_camera_pose_visual;
extern RosPublisher<nav_msgs::Odometry> pub_keyframe_pose;
extern RosPublisher<sensor_msgs::PointCloud> pub_keyframe_point;
extern RosPublisher<nav_msgs::Odometry> pub_extrinsic;
extern nav_msgs::Path path;
extern int IMAGE_ROW, IMAGE_COL;

void registerPub(const rclcpp::Node::SharedPtr& node);
// Call after callbacks and the measurement worker have stopped.
void releaseVisualizationPublishers();

void pubLatestOdometry(const Eigen::Vector3d &P, const Eigen::Quaterniond &Q, const Eigen::Vector3d &V, const std_msgs::Header &header);

void printStatistics(const Estimator &estimator, double t);

void pubOdometry(const Estimator &estimator, const std_msgs::Header &header);

void pubInitialGuess(const Estimator &estimator, const std_msgs::Header &header);

void pubKeyPoses(const Estimator &estimator, const std_msgs::Header &header);

void pubCameraPose(const Estimator &estimator, const std_msgs::Header &header);

void pubPointCloud(const Estimator &estimator, const std_msgs::Header &header);

void pubTF(const Estimator &estimator, const std_msgs::Header &header);

void pubKeyframe(const Estimator &estimator);
