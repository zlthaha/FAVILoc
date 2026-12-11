#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <sensor_msgs/msg/channel_float32.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/bool.hpp>
#include <cv_bridge/cv_bridge.h>
#include <memory>
#include <stdexcept>

#include "feature_tracker.h"

#define SHOW_UNDISTORTION 0

vector<uchar> r_status;
vector<float> r_err;
queue<sensor_msgs::msg::Image::ConstSharedPtr> img_buf;

std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::PointCloud>> pub_img;
std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::Image>> pub_match;
std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Bool>> pub_restart;

std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::Image>> pub_frontend_image;
static double last_pub_time_sec = -1.0;
static std::shared_ptr<rclcpp::Node> tracker_node;

FeatureTracker trackerData[NUM_OF_CAM];
double first_image_time;
int pub_count = 1;
bool first_image_flag = true;
double last_image_time = 0;
bool init_pub = 0;

//delete
void mask_corners(cv::Mat& img, int mask_size) {
    int h = img.rows;
    int w = img.cols;

    // 左上角
    cv::rectangle(img, cv::Point(0, 0), cv::Point(mask_size, mask_size), cv::Scalar(0, 0, 0), cv::FILLED);

    // 右上角
    cv::rectangle(img, cv::Point(w - mask_size, 0), cv::Point(w, mask_size), cv::Scalar(0, 0, 0), cv::FILLED);

    // 左下角
    cv::rectangle(img, cv::Point(0, h - mask_size), cv::Point(mask_size, h), cv::Scalar(0, 0, 0), cv::FILLED);

    // 右下角
    cv::rectangle(img, cv::Point(w - mask_size, h - mask_size), cv::Point(w, h), cv::Scalar(0, 0, 0), cv::FILLED);
}
//delete


void img_callback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg)
{
    if(first_image_flag)
    {
        first_image_flag = false;
        first_image_time = rclcpp::Time(img_msg->header.stamp).seconds();
        last_image_time = rclcpp::Time(img_msg->header.stamp).seconds();
        return;
    }
    // detect unstable camera stream
    const double image_time = rclcpp::Time(img_msg->header.stamp).seconds();
    if (image_time - last_image_time > 1.0 || image_time < last_image_time)
    {
        RCLCPP_WARN(tracker_node->get_logger(), "image discontinuity; reset the feature tracker");
        first_image_flag = true; 
        last_image_time = 0;
        pub_count = 1;
        last_pub_time_sec = -1.0;
        std_msgs::msg::Bool restart_flag;
        restart_flag.data = true;
        pub_restart->publish(restart_flag);
        return;
    }
    last_image_time = image_time;
    // frequency control
    if (round(1.0 * pub_count / (image_time - first_image_time)) <= FREQ)
    {
        PUB_THIS_FRAME = true;
        // reset the frequency control
        if (abs(1.0 * pub_count / (image_time - first_image_time) - FREQ) < 0.01 * FREQ)
        {
            first_image_time = image_time;
            pub_count = 0;
        }
    }
    else
        PUB_THIS_FRAME = false;

    // Keep an RGB copy with the original geometry for VPR.  Publishing the
    // complete image here preserves the VINS calibration; any VPR-specific
    // crop/resize belongs downstream in the retrieval or matcher.
    cv_bridge::CvImageConstPtr rgb_ptr =
        cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::RGB8);

    cv_bridge::CvImageConstPtr ptr;
    if (img_msg->encoding == "8UC1")
    {
        sensor_msgs::msg::Image img;
        img.header = img_msg->header;
        img.height = img_msg->height;
        img.width = img_msg->width;
        img.is_bigendian = img_msg->is_bigendian;
        img.step = img_msg->step;
        img.data = img_msg->data;
        img.encoding = "mono8";
        ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
    }
    else
        ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::MONO8);

    cv::Mat tracking_img = ptr->image;
    if (IMAGE_RESIZE && std::abs(IMAGE_RESIZE_SCALE - 1.0) > 1e-9)
    {
        cv::Mat resized;
        cv::resize(tracking_img, resized, cv::Size(), IMAGE_RESIZE_SCALE,
                   IMAGE_RESIZE_SCALE, cv::INTER_LINEAR);
        tracking_img = resized;
    }
    cv::Mat show_img = tracking_img;
    TicToc t_r;
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        RCLCPP_DEBUG(tracker_node->get_logger(), "processing camera %d", i);
        if (i != 1 || !STEREO_TRACK)
                trackerData[i].readImage(tracking_img.rowRange(ROW * i, ROW * (i + 1)), image_time);
        else
        {
            if (EQUALIZE)
            {
                cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE();
                clahe->apply(tracking_img.rowRange(ROW * i, ROW * (i + 1)), trackerData[i].cur_img);
            }
            else
                trackerData[i].cur_img = tracking_img.rowRange(ROW * i, ROW * (i + 1));
        }

#if SHOW_UNDISTORTION
        trackerData[i].showUndistortion("undistrotion_" + std::to_string(i));
#endif
    }

    for (unsigned int i = 0;; i++)
    {
        bool completed = false;
        for (int j = 0; j < NUM_OF_CAM; j++)
            if (j != 1 || !STEREO_TRACK)
                completed |= trackerData[j].updateID(i);
        if (!completed)
            break;
    }

   if (PUB_THIS_FRAME)
   {
        pub_count++;
        auto feature_points = std::make_shared<sensor_msgs::msg::PointCloud>();
        sensor_msgs::msg::ChannelFloat32 id_of_point;
        sensor_msgs::msg::ChannelFloat32 u_of_point;
        sensor_msgs::msg::ChannelFloat32 v_of_point;
        sensor_msgs::msg::ChannelFloat32 velocity_x_of_point;
        sensor_msgs::msg::ChannelFloat32 velocity_y_of_point;

        feature_points->header = img_msg->header;
        feature_points->header.frame_id = "world";

        vector<set<int>> hash_ids(NUM_OF_CAM);
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            auto &un_pts = trackerData[i].cur_un_pts;
            auto &cur_pts = trackerData[i].cur_pts;
            auto &ids = trackerData[i].ids;
            auto &pts_velocity = trackerData[i].pts_velocity;
            for (unsigned int j = 0; j < ids.size(); j++)
            {
                if (trackerData[i].track_cnt[j] > 1)
                {
                    int p_id = ids[j];
                    hash_ids[i].insert(p_id);
                    geometry_msgs::msg::Point32 p;
                    p.x = un_pts[j].x;
                    p.y = un_pts[j].y;
                    p.z = 1;

                    feature_points->points.push_back(p);
                    id_of_point.values.push_back(p_id * NUM_OF_CAM + i);
                    u_of_point.values.push_back(cur_pts[j].x);
                    v_of_point.values.push_back(cur_pts[j].y);
                    velocity_x_of_point.values.push_back(pts_velocity[j].x);
                    velocity_y_of_point.values.push_back(pts_velocity[j].y);
                }
            }
        }
        feature_points->channels.push_back(id_of_point);
        feature_points->channels.push_back(u_of_point);
        feature_points->channels.push_back(v_of_point);
        feature_points->channels.push_back(velocity_x_of_point);
        feature_points->channels.push_back(velocity_y_of_point);
        RCLCPP_DEBUG(tracker_node->get_logger(), "publish %.9f at %.9f",
                     image_time, tracker_node->get_clock()->now().seconds());
        // skip the first image; since no optical speed on frist image
        bool feature_frame_published = false;
        if (!init_pub)
        {
            init_pub = 1;
        }
        else
        {
            pub_img->publish(*feature_points);
            feature_frame_published = true;
        }

        // Publish only frames that were actually handed to VINS.  The image
        // and feature packet retain the exact same camera timestamp, allowing
        // loose_vpr_query to pair this image with optimized WINDOW_SIZE
        // odometry without interpolation.
        if (feature_frame_published &&
            (last_pub_time_sec < 0.0 || image_time - last_pub_time_sec >= 0.5))
        {
            cv_bridge::CvImage img_bridge;
            img_bridge.header = img_msg->header;
            img_bridge.encoding = sensor_msgs::image_encodings::RGB8;
            img_bridge.image = rgb_ptr->image;
            auto img_msg_out = img_bridge.toImageMsg();
            pub_frontend_image->publish(*img_msg_out);

            last_pub_time_sec = image_time;
        }

        if (SHOW_TRACK)
        {
            ptr = cv_bridge::cvtColor(ptr, sensor_msgs::image_encodings::BGR8);
            //cv::Mat stereo_img(ROW * NUM_OF_CAM, COL, CV_8UC3);
            // Visualize the same (possibly resized) image that was used by
            // the tracker.  Using the original full-resolution image here
            // would mismatch the scaled ROW/COL and can make cvtColor write
            // into a differently sized ROI.
            cv::Mat stereo_img = tracking_img;

            for (int i = 0; i < NUM_OF_CAM; i++)
            {
                cv::Mat tmp_img = stereo_img.rowRange(i * ROW, (i + 1) * ROW);
                cv::cvtColor(show_img, tmp_img, CV_GRAY2RGB);

                for (unsigned int j = 0; j < trackerData[i].cur_pts.size(); j++)
                {
                    double len = std::min(1.0, 1.0 * trackerData[i].track_cnt[j] / WINDOW_SIZE);
                    cv::circle(tmp_img, trackerData[i].cur_pts[j], 2, cv::Scalar(255 * (1 - len), 0, 255 * len), 2);
                    //draw speed line
                    /*
                    Vector2d tmp_cur_un_pts (trackerData[i].cur_un_pts[j].x, trackerData[i].cur_un_pts[j].y);
                    Vector2d tmp_pts_velocity (trackerData[i].pts_velocity[j].x, trackerData[i].pts_velocity[j].y);
                    Vector3d tmp_prev_un_pts;
                    tmp_prev_un_pts.head(2) = tmp_cur_un_pts - 0.10 * tmp_pts_velocity;
                    tmp_prev_un_pts.z() = 1;
                    Vector2d tmp_prev_uv;
                    trackerData[i].m_camera->spaceToPlane(tmp_prev_un_pts, tmp_prev_uv);
                    cv::line(tmp_img, trackerData[i].cur_pts[j], cv::Point2f(tmp_prev_uv.x(), tmp_prev_uv.y()), cv::Scalar(255 , 0, 0), 1 , 8, 0);
                    */
                    //char name[10];
                    //sprintf(name, "%d", trackerData[i].ids[j]);
                    //cv::putText(tmp_img, name, trackerData[i].cur_pts[j], cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0));
                }
            }
            //cv::imshow("vis", stereo_img);
            //cv::waitKey(5);
            pub_match->publish(*ptr->toImageMsg());
        }
    }
    RCLCPP_DEBUG(tracker_node->get_logger(), "whole feature tracker processing costs: %f ms", t_r.toc());
}

void releaseRosInterfaces()
{
    // Release the global holders while the middleware is still loaded, before
    // process-wide DDS objects begin their static destruction.
    pub_frontend_image.reset();
    pub_restart.reset();
    pub_match.reset();
    pub_img.reset();
    tracker_node.reset();
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    tracker_node = std::make_shared<rclcpp::Node>("feature_tracker");
    try
    {
        readParameters(*tracker_node);

        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            trackerData[i].readIntrinsicParameter(CAM_NAMES[i]);
            trackerData[i].scaleCameraIfNeeded();
        }

        if(FISHEYE)
        {
            for (int i = 0; i < NUM_OF_CAM; i++)
            {
                trackerData[i].fisheye_mask = cv::imread(FISHEYE_MASK, 0);
                if(trackerData[i].fisheye_mask.empty())
                    throw std::runtime_error("failed to load fisheye mask: " + FISHEYE_MASK);
                RCLCPP_INFO(tracker_node->get_logger(), "loaded fisheye mask: %s", FISHEYE_MASK.c_str());
            }
        }

        auto sub_img = tracker_node->create_subscription<sensor_msgs::msg::Image>(
            IMAGE_TOPIC, rclcpp::QoS(rclcpp::KeepLast(100)).best_effort(), img_callback);

        pub_img = tracker_node->create_publisher<sensor_msgs::msg::PointCloud>(
            "/feature_tracker/feature", rclcpp::QoS(rclcpp::KeepLast(1000)));
        pub_match = tracker_node->create_publisher<sensor_msgs::msg::Image>(
            "/feature_tracker/feature_img", rclcpp::QoS(rclcpp::KeepLast(10)));
        pub_restart = tracker_node->create_publisher<std_msgs::msg::Bool>(
            "/feature_tracker/restart", rclcpp::QoS(rclcpp::KeepLast(10)));

        pub_frontend_image = tracker_node->create_publisher<sensor_msgs::msg::Image>(
            "/frontend_image", rclcpp::QoS(rclcpp::KeepLast(1)));
        rclcpp::spin(tracker_node);
        (void)sub_img;
    }
    catch (const std::exception &error)
    {
        RCLCPP_FATAL(tracker_node->get_logger(), "feature tracker initialization failed: %s", error.what());
        releaseRosInterfaces();
        rclcpp::shutdown();
        return 1;
    }
    releaseRosInterfaces();
    rclcpp::shutdown();
    return 0;
}


// new points velocity is 0, pub or not?
// track cnt > 1 pub?
