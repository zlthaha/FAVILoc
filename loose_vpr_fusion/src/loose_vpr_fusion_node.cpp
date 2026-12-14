#include "loose_vpr_fusion.h"

#include "loose_vpr_fusion/ros2_logging.h"

#include <exception>
#include <memory>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try
    {
        auto fusion = std::make_shared<loose_vpr_fusion::LooseVprFusion>();
        rclcpp::spin(fusion);
    }
    catch (const std::exception& error)
    {
        FUSION_FATAL("Loose VPR fusion startup failed: %s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
