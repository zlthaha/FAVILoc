#include "loose_vpr_fusion/fusion_config.h"

#include <ros/master.h>
#include <ros/param.h>
#include <ros/ros.h>
#include <gtest/gtest.h>

#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <string>

namespace loose_vpr_fusion
{
namespace
{

// Run with the existing rostest target's isolated master. These tests exercise
// production parameter loading, not low-level research graph-mode helpers.
class FusionRecoveryConfigTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        if (!ros::isInitialized())
        {
            int argc = 1;
            char executable[] = "loose_vpr_fusion_config_tests";
            char* argv[] = {executable, nullptr};
            ros::init(argc, argv, executable,
                ros::init_options::AnonymousName | ros::init_options::NoSigintHandler);
        }
        ASSERT_TRUE(ros::master::check())
            << "Configuration tests require the isolated rostest ROS master.";
        static size_t index = 0;
        nh_.reset(new ros::NodeHandle("/loose_vpr_recovery_config_tests/case_" +
                                     std::to_string(++index)));
        nh_->setParam("map_origin_longitude_deg", 108.0);
        nh_->setParam("map_origin_latitude_deg", 34.0);
    }

    void TearDown() override
    {
        if (nh_) ros::param::del(nh_->getNamespace());
    }

    std::unique_ptr<ros::NodeHandle> nh_;
};

TEST_F(FusionRecoveryConfigTest, DefaultsToUnifiedPerNodeScaleGraph)
{
    const FusionConfig config = loadFusionConfig(*nh_);
    EXPECT_TRUE(config.pose_graph.window_scale_optimization_enabled);
    EXPECT_TRUE(config.pose_graph.routine_window_scale_optimization_enabled);
    EXPECT_DOUBLE_EQ(12.0, config.measurement.physical_residual_gate_m);
    EXPECT_EQ("ours", config.fusion_policy);
}

TEST_F(FusionRecoveryConfigTest, AcceptsBasicDirectFusionPolicy)
{
    nh_->setParam("fusion_policy", "basic");
    EXPECT_EQ("basic", loadFusionConfig(*nh_).fusion_policy);
}

TEST_F(FusionRecoveryConfigTest, RejectsUnknownFusionPolicy)
{
    nh_->setParam("fusion_policy", "unknown");
    EXPECT_THROW(loadFusionConfig(*nh_), std::runtime_error);
}

TEST_F(FusionRecoveryConfigTest, RejectsLegacyProductionGraphExplicitly)
{
    nh_->setParam("window_scale_optimization_enabled", false);
    try
    {
        loadFusionConfig(*nh_);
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
    nh_->setParam("window_scale_optimization_enabled", true);
    nh_->setParam("routine_window_scale_optimization_enabled", false);
    const FusionConfig config = loadFusionConfig(*nh_);
    EXPECT_TRUE(config.pose_graph.window_scale_optimization_enabled);
    EXPECT_FALSE(config.pose_graph.routine_window_scale_optimization_enabled);
}

TEST_F(FusionRecoveryConfigTest, AcceptsObsoleteEnabledSim2KeyWithoutModeSwitch)
{
    nh_->setParam("sim2_recovery_enabled", true);
    EXPECT_TRUE(loadFusionConfig(*nh_).pose_graph.window_scale_optimization_enabled);
}

TEST_F(FusionRecoveryConfigTest, RejectsObsoleteDisabledSim2Mode)
{
    nh_->setParam("sim2_recovery_enabled", false);
    EXPECT_THROW(loadFusionConfig(*nh_), std::runtime_error);
}

TEST_F(FusionRecoveryConfigTest, AcceptsObsoleteDisabledRecentProposalKey)
{
    nh_->setParam("recovery_recent_scale_proposal_enabled", false);
    EXPECT_TRUE(loadFusionConfig(*nh_).pose_graph.window_scale_optimization_enabled);
}

TEST_F(FusionRecoveryConfigTest, RejectsObsoleteEnabledRecentProposalMode)
{
    nh_->setParam("recovery_recent_scale_proposal_enabled", true);
    EXPECT_THROW(loadFusionConfig(*nh_), std::runtime_error);
}

TEST_F(FusionRecoveryConfigTest, ObsoleteScaleAwareProbeFlagCannotSelectRecoveryModel)
{
    for (bool enabled : {false, true})
    {
        nh_->setParam("scale_aware_recovery_on_global_probe", enabled);
        EXPECT_TRUE(loadFusionConfig(*nh_).pose_graph.window_scale_optimization_enabled);
    }
}

TEST_F(FusionRecoveryConfigTest, ObsoleteRecoveryTileCountHasNoEffectOnBootstrap)
{
    nh_->setParam("recovery_min_unique_tiles", -100);
    const FusionConfig config = loadFusionConfig(*nh_);
    EXPECT_EQ(3, config.bootstrap.min_unique_tiles);
    EXPECT_TRUE(config.pose_graph.window_scale_optimization_enabled);
}

TEST_F(FusionRecoveryConfigTest, RejectsRetiredAdaptiveTransition)
{
    nh_->setParam("adaptive_sim2_tracking_enabled", true);
    EXPECT_THROW(loadFusionConfig(*nh_), std::runtime_error);
}

TEST_F(FusionRecoveryConfigTest, RejectsMalformedObsoleteBoolean)
{
    nh_->setParam("sim2_recovery_enabled", std::string("not-a-boolean"));
    EXPECT_THROW(loadFusionConfig(*nh_), std::runtime_error);
}

}  // namespace
}  // namespace loose_vpr_fusion
