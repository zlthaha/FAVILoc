#include <stdio.h>
#include <queue>
#include <map>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <exception>
#include <cmath>
#include <algorithm>
#include "utility/ros2_compat.h"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include "estimator.h"
#include "parameters.h"
#include "utility/visualization.h"


Estimator estimator;

std::condition_variable con;
std::atomic<bool> stop_measurements{false};
double current_time = -1;
queue<sensor_msgs::ImuConstPtr> imu_buf;
queue<sensor_msgs::PointCloudConstPtr> feature_buf;
int sum_of_wait = 0;

// This event has a dedicated topic because the estimator also subscribes to
// /feature_tracker/restart.  Reusing that topic would make the estimator
// consume its own notification and reset twice.
RosPublisher<std_msgs::Bool> vins_restart_publisher;
std::shared_ptr<rclcpp::Node> vins_node;
std::string vins_restart_topic;

std::mutex m_buf;
std::mutex m_state;
std::mutex i_buf;
std::mutex m_estimator;

double latest_time;
Eigen::Vector3d tmp_P;
Eigen::Quaterniond tmp_Q;
Eigen::Vector3d tmp_V;
Eigen::Vector3d tmp_Ba;
Eigen::Vector3d tmp_Bg;
Eigen::Vector3d acc_0;
Eigen::Vector3d gyr_0;
bool init_feature = 0;
bool init_imu = 1;
double last_imu_t = 0;

void publishVinsRestartEvent(const char *reason)
{
    if (!vins_restart_publisher) return;
    std_msgs::Bool event;
    event.data = true;
    vins_restart_publisher.publish(event);
    RCLCPP_WARN(vins_node->get_logger(), "[VINS] published restart event on %s (%s)",
                vins_restart_topic.c_str(), reason);
}

void predict(const sensor_msgs::ImuConstPtr &imu_msg)
{
    double t = rclcpp::Time(imu_msg->header.stamp).seconds();
    if (init_imu)
    {
        latest_time = t;
        init_imu = 0;
        return;
    }
    double dt = t - latest_time;
    latest_time = t;

    double dx = imu_msg->linear_acceleration.x;
    double dy = imu_msg->linear_acceleration.y;
    double dz = imu_msg->linear_acceleration.z;
    Eigen::Vector3d linear_acceleration{dx, dy, dz};

    double rx = imu_msg->angular_velocity.x;
    double ry = imu_msg->angular_velocity.y;
    double rz = imu_msg->angular_velocity.z;
    Eigen::Vector3d angular_velocity{rx, ry, rz};

    Eigen::Vector3d un_acc_0 = tmp_Q * (acc_0 - tmp_Ba) - estimator.g;

    Eigen::Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - tmp_Bg;
    tmp_Q = tmp_Q * Utility::deltaQ(un_gyr * dt);

    Eigen::Vector3d un_acc_1 = tmp_Q * (linear_acceleration - tmp_Ba) - estimator.g;

    Eigen::Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);

    tmp_P = tmp_P + dt * tmp_V + 0.5 * dt * dt * un_acc;
    tmp_V = tmp_V + dt * un_acc;

    acc_0 = linear_acceleration;
    gyr_0 = angular_velocity;
}

void update()
{
    TicToc t_predict;
    latest_time = current_time;
    tmp_P = estimator.Ps[WINDOW_SIZE];
    tmp_Q = estimator.Rs[WINDOW_SIZE];
    tmp_V = estimator.Vs[WINDOW_SIZE];
    tmp_Ba = estimator.Bas[WINDOW_SIZE];
    tmp_Bg = estimator.Bgs[WINDOW_SIZE];
    acc_0 = estimator.acc_0;
    gyr_0 = estimator.gyr_0;

    queue<sensor_msgs::ImuConstPtr> tmp_imu_buf = imu_buf;
    for (sensor_msgs::ImuConstPtr tmp_imu_msg; !tmp_imu_buf.empty(); tmp_imu_buf.pop())
        predict(tmp_imu_buf.front());

}

std::vector<std::pair<std::vector<sensor_msgs::ImuConstPtr>, sensor_msgs::PointCloudConstPtr>>
getMeasurements()
{
    std::vector<std::pair<std::vector<sensor_msgs::ImuConstPtr>, sensor_msgs::PointCloudConstPtr>> measurements;

    while (true)
    {
        if (imu_buf.empty() || feature_buf.empty())
            return measurements;

        if (!(rclcpp::Time(imu_buf.back()->header.stamp).seconds() >
              rclcpp::Time(feature_buf.front()->header.stamp).seconds() + estimator.td))
        {
            //ROS_WARN("wait for imu, only should happen at the beginning");
            sum_of_wait++;
            return measurements;
        }

        if (!(rclcpp::Time(imu_buf.front()->header.stamp).seconds() <
              rclcpp::Time(feature_buf.front()->header.stamp).seconds() + estimator.td))
        {
            ROS_WARN("throw img, only should happen at the beginning");
            feature_buf.pop();
            continue;
        }
        sensor_msgs::PointCloudConstPtr img_msg = feature_buf.front();
        feature_buf.pop();

        std::vector<sensor_msgs::ImuConstPtr> IMUs;
        while (rclcpp::Time(imu_buf.front()->header.stamp).seconds() <
               rclcpp::Time(img_msg->header.stamp).seconds() + estimator.td)
        {
            IMUs.emplace_back(imu_buf.front());
            imu_buf.pop();
        }
        IMUs.emplace_back(imu_buf.front());
        if (IMUs.empty())
            ROS_WARN("no imu between two image");
        measurements.emplace_back(IMUs, img_msg);
    }
    return measurements;
}

void imu_callback(const sensor_msgs::ImuConstPtr &imu_msg)
{
    if (rclcpp::Time(imu_msg->header.stamp).seconds() <= last_imu_t)
    {
        ROS_WARN("imu message in disorder!");
        return;
    }
    last_imu_t = rclcpp::Time(imu_msg->header.stamp).seconds();

    m_buf.lock();
    imu_buf.push(imu_msg);
    m_buf.unlock();
    con.notify_one();

    last_imu_t = rclcpp::Time(imu_msg->header.stamp).seconds();

    {
        std::lock_guard<std::mutex> lg(m_state);
        predict(imu_msg);
        std_msgs::Header header = imu_msg->header;
        header.frame_id = "world";
        if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
            pubLatestOdometry(tmp_P, tmp_Q, tmp_V, header);
    }
}


void feature_callback(const sensor_msgs::PointCloudConstPtr &feature_msg)
{
    if (!init_feature)
    {
        //skip the first detected feature, which doesn't contain optical flow speed
        init_feature = 1;
        return;
    }
    m_buf.lock();
    feature_buf.push(feature_msg);
    m_buf.unlock();
    con.notify_one();
}

void restart_callback(const std_msgs::BoolConstPtr &restart_msg)
{
    if (restart_msg->data == true)
    {
        ROS_WARN("restart the estimator!");
        m_buf.lock();
        while(!feature_buf.empty())
            feature_buf.pop();
        while(!imu_buf.empty())
            imu_buf.pop();
        m_buf.unlock();
        m_estimator.lock();
        estimator.clearState();
        estimator.setParameter();
        m_estimator.unlock();
        current_time = -1;
        last_imu_t = 0;
        publishVinsRestartEvent("feature tracker restart");
    }
    return;
}

void gnss_initialization_callback(const sensor_msgs::NavSatFixConstPtr& message)
{
    if (!message)
        return;
    if (message->status.status < sensor_msgs::NavSatStatus::STATUS_FIX ||
        !std::isfinite(message->latitude) ||
        !std::isfinite(message->longitude) ||
        !std::isfinite(message->altitude))
    {
        RCLCPP_WARN_THROTTLE(vins_node->get_logger(), *vins_node->get_clock(), 2000,
                             "[VINS] ignoring GNSS initialization message: status=%d",
                             message->status.status);
        return;
    }
    double sigma_m = 0.0;
    if (message->position_covariance_type !=
            sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN &&
        std::isfinite(message->position_covariance[0]) &&
        std::isfinite(message->position_covariance[4]))
    {
        sigma_m = std::sqrt(std::max(0.0, std::max(
            message->position_covariance[0], message->position_covariance[4])));
    }
    estimator.addGnssObservation(rclcpp::Time(message->header.stamp).seconds(),
                                 message->longitude, message->latitude,
                                 message->altitude, sigma_m);
}

// thread: visual-inertial odometry
void process()
{
    while (!stop_measurements.load() && rclcpp::ok())
    {
        std::vector<std::pair<std::vector<sensor_msgs::ImuConstPtr>, sensor_msgs::PointCloudConstPtr>> measurements;
        std::unique_lock<std::mutex> lk(m_buf);
        con.wait(lk, [&]
                 {
            return stop_measurements.load() || !rclcpp::ok() ||
                   (measurements = getMeasurements()).size() != 0;
                 });
        lk.unlock();
        if (stop_measurements.load() || !rclcpp::ok())
            return;
        m_estimator.lock();
        for (auto &measurement : measurements)
        {
            if (stop_measurements.load() || !rclcpp::ok())
                break;
            auto img_msg = measurement.second;
            double dx = 0, dy = 0, dz = 0, rx = 0, ry = 0, rz = 0;
            for (auto &imu_msg : measurement.first)
            {
                double t = rclcpp::Time(imu_msg->header.stamp).seconds();
                double img_t = rclcpp::Time(img_msg->header.stamp).seconds() + estimator.td;
                if (t <= img_t)
                { 
                    if (current_time < 0)
                        current_time = t;
                    double dt = t - current_time;
                    ROS_ASSERT(dt >= 0);
                    current_time = t;
                    dx = imu_msg->linear_acceleration.x;
                    dy = imu_msg->linear_acceleration.y;
                    dz = imu_msg->linear_acceleration.z;
                    rx = imu_msg->angular_velocity.x;
                    ry = imu_msg->angular_velocity.y;
                    rz = imu_msg->angular_velocity.z;
                    estimator.processIMU(dt, Vector3d(dx, dy, dz), Vector3d(rx, ry, rz));
                    //printf("imu: dt:%f a: %f %f %f w: %f %f %f\n",dt, dx, dy, dz, rx, ry, rz);

                }
                else
                {
                    double dt_1 = img_t - current_time;
                    double dt_2 = t - img_t;
                    current_time = img_t;
                    ROS_ASSERT(dt_1 >= 0);
                    ROS_ASSERT(dt_2 >= 0);
                    ROS_ASSERT(dt_1 + dt_2 > 0);
                    double w1 = dt_2 / (dt_1 + dt_2);
                    double w2 = dt_1 / (dt_1 + dt_2);
                    dx = w1 * dx + w2 * imu_msg->linear_acceleration.x;
                    dy = w1 * dy + w2 * imu_msg->linear_acceleration.y;
                    dz = w1 * dz + w2 * imu_msg->linear_acceleration.z;
                    rx = w1 * rx + w2 * imu_msg->angular_velocity.x;
                    ry = w1 * ry + w2 * imu_msg->angular_velocity.y;
                    rz = w1 * rz + w2 * imu_msg->angular_velocity.z;
                    estimator.processIMU(dt_1, Vector3d(dx, dy, dz), Vector3d(rx, ry, rz));
                    //printf("dimu: dt:%f a: %f %f %f w: %f %f %f\n",dt_1, dx, dy, dz, rx, ry, rz);
                }
            }
            ROS_DEBUG("processing vision data with stamp %f \n", rclcpp::Time(img_msg->header.stamp).seconds());

            TicToc t_s;
            map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> image;
            for (unsigned int i = 0; i < img_msg->points.size(); i++)
            {
                int v = img_msg->channels[0].values[i] + 0.5;
                int feature_id = v / NUM_OF_CAM;
                int camera_id = v % NUM_OF_CAM;
                double x = img_msg->points[i].x;
                double y = img_msg->points[i].y;
                double z = img_msg->points[i].z;
                double p_u = img_msg->channels[1].values[i];
                double p_v = img_msg->channels[2].values[i];
                double velocity_x = img_msg->channels[3].values[i];
                double velocity_y = img_msg->channels[4].values[i];
                ROS_ASSERT(z == 1);
                Eigen::Matrix<double, 7, 1> xyz_uv_velocity;
                xyz_uv_velocity << x, y, z, p_u, p_v, velocity_x, velocity_y;
                image[feature_id].emplace_back(camera_id,  xyz_uv_velocity);
            }
            estimator.processImage(image, img_msg->header);

            double whole_t = t_s.toc();
            printStatistics(estimator, whole_t);
            std_msgs::Header header = img_msg->header;
            header.frame_id = "world";

            // A failure reset creates a new local world.  Do not publish the
            // reset frame under the old stream: the restart event is emitted
            // from processImage(), and Query/Fusion must see the new epoch
            // before accepting the first post-reset odometry sample.
            if (!estimator.consumeEpochReset())
            {
                pubOdometry(estimator, header);
                pubKeyPoses(estimator, header);
                pubCameraPose(estimator, header);
                pubPointCloud(estimator, header);
                pubTF(estimator, header);
                pubKeyframe(estimator);
            }
            else
            {
                ROS_WARN("[VINS] suppressing odometry publication at %.6f; new epoch starts after failure reset",
                         rclcpp::Time(img_msg->header.stamp).seconds());
            }
        }
        m_estimator.unlock();
        if (stop_measurements.load() || !rclcpp::ok())
            return;
        m_buf.lock();
        m_state.lock();
        if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
            update();
        m_state.unlock();
        m_buf.unlock();
    }
}

int main(int argc, char **argv)
{
    int exit_code = 0;
    bool ros_initialized = false;
    std::thread measurement_process;
    rclcpp::Subscription<sensor_msgs::Imu>::SharedPtr sub_imu;
    rclcpp::Subscription<sensor_msgs::PointCloud>::SharedPtr sub_image;
    rclcpp::Subscription<std_msgs::Bool>::SharedPtr sub_restart;
    rclcpp::Subscription<sensor_msgs::NavSatFix>::SharedPtr sub_gnss_initialization;

    try
    {
        rclcpp::init(argc, argv);
        ros_initialized = true;
        vins_node = std::make_shared<rclcpp::Node>("vins_estimator");
        vins_node->declare_parameter<std::string>("config_file", "");
        readParameters(*vins_node);
        estimator.setParameter();
#ifdef EIGEN_DONT_PARALLELIZE
        ROS_DEBUG("EIGEN_DONT_PARALLELIZE");
#endif
        ROS_WARN("waiting for image and imu...");

        registerPub(vins_node);

        // This is a fixed cross-node contract; keeping it out of the estimator
        // YAML avoids a second topic setting that can silently diverge from Query.
        vins_restart_topic = "/vins_estimator/restart";
        vins_restart_publisher = vins_node->create_publisher<std_msgs::Bool>(vins_restart_topic, 10);
        ROS_INFO("[VINS] restart event topic: %s", vins_restart_topic.c_str());

        sub_imu = vins_node->create_subscription<sensor_msgs::Imu>(
            IMU_TOPIC, rclcpp::QoS(2000).best_effort(), imu_callback);
        sub_image = vins_node->create_subscription<sensor_msgs::PointCloud>(
            "/feature_tracker/feature", rclcpp::QoS(2000), feature_callback);
        sub_restart = vins_node->create_subscription<std_msgs::Bool>(
            "/feature_tracker/restart", rclcpp::QoS(2000), restart_callback);
        sub_gnss_initialization = vins_node->create_subscription<sensor_msgs::NavSatFix>(
            GNSS_TOPIC, rclcpp::QoS(2000).best_effort(), gnss_initialization_callback);
        measurement_process = std::thread{process};
        rclcpp::spin(vins_node);
    }
    catch (const std::exception& error)
    {
        ROS_ERROR("VINS estimator failed: %s", error.what());
        exit_code = 1;
    }
    catch (...)
    {
        ROS_ERROR("VINS estimator failed with an unknown exception");
        exit_code = 1;
    }

    // spin() can also exit by exception while the ROS context is still valid.
    // Use the wait mutex so the stop request cannot lose its wakeup.
    {
        std::lock_guard<std::mutex> lock(m_buf);
        stop_measurements.store(true);
    }
    con.notify_all();
    if (measurement_process.joinable())
        measurement_process.join();

    // Destroy ROS handles in main, before middleware static teardown. SIGINT
    // may already have shut down the context, but it has not finalized it.
    sub_gnss_initialization.reset();
    sub_restart.reset();
    sub_image.reset();
    sub_imu.reset();
    releaseVisualizationPublishers();
    vins_restart_publisher = decltype(vins_restart_publisher)::SharedPtr{};
    vins_node.reset();
    if (ros_initialized)
        rclcpp::shutdown();

    return exit_code;
}
