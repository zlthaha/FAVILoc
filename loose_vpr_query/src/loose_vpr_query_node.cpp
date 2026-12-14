#include "loose_vpr_common/recording.h"
#include "loose_vpr_query/loose_vpr_query.h"

#include <ros/ros.h>

#include <exception>

int main(int argc, char** argv)
{
    ros::init(argc, argv, "loose_vpr_query");
    try
    {
        ros::NodeHandle private_nh("~");
        loose_vpr_common::configureLogging();
        loose_vpr_query::LooseVprQuery query(private_nh);
        ros::spin();
    }
    catch (const std::exception& error)
    {
        ROS_FATAL("Loose VPR query bridge startup failed: %s", error.what());
        return 1;
    }
    return 0;
}
