#include "loose_vpr_fusion/fusion_config.h"

#include <gtest/gtest.h>

#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace loose_vpr_fusion
{
namespace
{

class FusionRecoveryConfigTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("map_origin_longitude_deg", 108.0),
            rclcpp::Parameter("map_origin_latitude_deg", 34.0)});
        node_ = std::make_shared<rclcpp::Node>("fusion_config_test", options);
        loadFusionConfig(*node_);
    }

    template <typename T>
    void setParam(const std::string& name, const T& value)
    {
        if (!node_->has_parameter(name))
            node_->declare_parameter<T>(name, value);
        else
            node_->set_parameter(rclcpp::Parameter(name, value));
    }

    std::shared_ptr<rclcpp::Node> node_;
};

TEST_F(FusionRecoveryConfigTest, DefaultsToUnifiedPerNodeScaleGraph)
{
    const FusionConfig config = loadFusionConfig(*node_);
    EXPECT_TRUE(config.pose_graph.window_scale_optimization_enabled);
    EXPECT_TRUE(config.pose_graph.routine_window_scale_optimization_enabled);
    EXPECT_DOUBLE_EQ(12.0, config.measurement.physical_residual_gate_m);
}

TEST_F(FusionRecoveryConfigTest, RejectsLegacyProductionGraphExplicitly)
{
    setParam("window_scale_optimization_enabled", false);
    try
    {
        loadFusionConfig(*node_);
        FAIL() << "Legacy graph mode must not silently use unified recovery.";
    }
    catch (const std::runtime_error& error)
    {
        EXPECT_NE(std::string::npos,
                  std::string(error.what()).find("window_scale_optimization_enabled"));
        EXPECT_NE(std::string::npos, std::string(error.what()).find("must be true"));
    }
}

TEST_F(FusionRecoveryConfigTest, RetainsRoutineOnlyScaleAblation)
{
    setParam("routine_window_scale_optimization_enabled", false);
    const FusionConfig config = loadFusionConfig(*node_);
    EXPECT_TRUE(config.pose_graph.window_scale_optimization_enabled);
    EXPECT_FALSE(config.pose_graph.routine_window_scale_optimization_enabled);
}

TEST_F(FusionRecoveryConfigTest, AcceptsObsoleteEnabledSim2KeyWithoutModeSwitch)
{
    setParam("sim2_recovery_enabled", true);
    EXPECT_TRUE(loadFusionConfig(*node_).pose_graph.window_scale_optimization_enabled);
}

TEST_F(FusionRecoveryConfigTest, RejectsObsoleteDisabledSim2Mode)
{
    setParam("sim2_recovery_enabled", false);
    EXPECT_THROW(loadFusionConfig(*node_), std::runtime_error);
}

TEST_F(FusionRecoveryConfigTest, AcceptsObsoleteDisabledRecentProposalKey)
{
    setParam("recovery_recent_scale_proposal_enabled", false);
    EXPECT_TRUE(loadFusionConfig(*node_).pose_graph.window_scale_optimization_enabled);
}

TEST_F(FusionRecoveryConfigTest, RejectsObsoleteEnabledRecentProposalMode)
{
    setParam("recovery_recent_scale_proposal_enabled", true);
    EXPECT_THROW(loadFusionConfig(*node_), std::runtime_error);
}

TEST_F(FusionRecoveryConfigTest, ObsoleteScaleAwareProbeFlagCannotSelectRecoveryModel)
{
    for (bool enabled : {false, true})
    {
        setParam("scale_aware_recovery_on_global_probe", enabled);
        EXPECT_TRUE(loadFusionConfig(*node_).pose_graph.window_scale_optimization_enabled);
    }
}

TEST_F(FusionRecoveryConfigTest, ObsoleteRecoveryTileCountHasNoEffectOnBootstrap)
{
    setParam("recovery_min_unique_tiles", -100);
    const FusionConfig config = loadFusionConfig(*node_);
    EXPECT_EQ(3, config.bootstrap.min_unique_tiles);
    EXPECT_TRUE(config.pose_graph.window_scale_optimization_enabled);
}

TEST_F(FusionRecoveryConfigTest, RejectsMalformedObsoleteBooleanType)
{
    setParam("sim2_recovery_enabled", std::string("not-a-boolean"));
    EXPECT_THROW(loadFusionConfig(*node_), std::exception);
}

}  // namespace
}  // namespace loose_vpr_fusion
