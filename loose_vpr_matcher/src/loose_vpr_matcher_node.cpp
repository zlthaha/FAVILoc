#include "loose_vpr_common/recording.h"
#include "loose_vpr_matcher/loose_vpr_matcher.h"

#include <ros/ros.h>

#include <cstdio>
#include <exception>

int main(int argc, char** argv)
{
    ros::init(argc, argv, "loose_vpr_matcher");
    try
    {
        ros::NodeHandle private_nh("~");
        loose_vpr_common::configureLogging();
        loose_vpr_matcher::LooseVprMatcher matcher(private_nh);
        ros::spin();
    }
    catch (const std::exception& error)
    {
        // ROS may not have completed logger registration when construction fails.
        // Keep a synchronous stderr fallback so roslaunch always preserves the cause.
        std::fprintf(stderr, "Loose VPR matcher startup failed: %s\n", error.what());
        std::fflush(stderr);
        ROS_FATAL("Loose VPR matcher startup failed: %s", error.what());
        return 1;
    }
    return 0;
}
