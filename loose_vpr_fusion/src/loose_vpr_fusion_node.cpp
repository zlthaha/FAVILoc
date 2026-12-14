#include "loose_vpr_common/recording.h"
#include "loose_vpr_fusion.h"

#include <ros/ros.h>

#include <exception>

int main(int argc, char** argv)
{
    ros::init(argc, argv, "loose_vpr_fusion");
    // Keep ROS alive while reporting configuration/construction failures.
    // Destroying the final NodeHandle before the catch can silence ROS_FATAL.
    ros::NodeHandle private_nh("~");
    loose_vpr_common::configureLogging();
    try
    {
        loose_vpr_fusion::LooseVprFusion fusion(private_nh);
        ros::spin();
    }
    catch (const std::exception& error)
    {
        ROS_FATAL("Loose VPR fusion startup failed: %s", error.what());
        return 1;
    }
    return 0;
}
