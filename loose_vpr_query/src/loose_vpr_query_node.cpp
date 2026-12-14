#include "loose_vpr_query/loose_vpr_query.h"

#include <rclcpp/rclcpp.hpp>

#include <exception>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try
    {
        auto query = std::make_shared<loose_vpr_query::LooseVprQuery>();
        rclcpp::spin(query);
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("loose_vpr_query"),
                     "Loose VPR query bridge startup failed: %s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
