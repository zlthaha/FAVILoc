#include "loose_vpr_matcher/loose_vpr_matcher.h"

#include <rclcpp/rclcpp.hpp>

#include <cstdio>
#include <exception>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try
    {
        auto node = std::make_shared<rclcpp::Node>("loose_vpr_matcher");
        loose_vpr_matcher::LooseVprMatcher matcher(node);
        rclcpp::spin(node);
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "Loose VPR matcher startup failed: %s\n", error.what());
        std::fflush(stderr);
        RCLCPP_FATAL(rclcpp::get_logger("loose_vpr_matcher"),
                     "Loose VPR matcher startup failed: %s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
