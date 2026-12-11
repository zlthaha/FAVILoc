#include "loose_vpr_matcher/yaw_initializer.h"

#include "loose_vpr_common/planar_math.h"

#include <gtest/gtest.h>

namespace loose_vpr_matcher
{
namespace
{

TEST(YawInitializer, ConfirmsInvariantOffsetAcrossCameraTurns)
{
    YawInitializer initializer(2, 10.0);
    double confirmed = 0.0;
    int count = 0;
    EXPECT_FALSE(initializer.confirm(1, 50.0, 20.0, &confirmed, &count));
    EXPECT_EQ(1, count);
    EXPECT_TRUE(initializer.confirm(2, 70.0, 40.0, &confirmed, &count));
    EXPECT_EQ(2, count);
    EXPECT_NEAR(70.0, confirmed, 1e-9);
    EXPECT_TRUE(initializer.complete());
}

TEST(YawInitializer, AveragesAcrossTheAngleWrapBoundary)
{
    YawInitializer initializer(2, 5.0);
    double confirmed = 0.0;
    EXPECT_FALSE(initializer.confirm(1, 179.0, 0.0, &confirmed, nullptr));
    EXPECT_TRUE(initializer.confirm(2, -179.0, 0.0, &confirmed, nullptr));
    EXPECT_NEAR(0.0,
                loose_vpr_common::normalizeAngleDegrees(confirmed - 180.0),
                1e-9);
}

TEST(YawInitializer, RestartsConfirmationAfterAnInconsistentEstimate)
{
    YawInitializer initializer(2, 10.0);
    double confirmed = 0.0;
    int count = 0;
    EXPECT_FALSE(initializer.confirm(1, 30.0, 0.0, &confirmed, &count));
    EXPECT_FALSE(initializer.confirm(2, 60.0, 0.0, &confirmed, &count));
    EXPECT_EQ(1, count);
    EXPECT_TRUE(initializer.confirm(3, 61.0, 0.0, &confirmed, &count));
    EXPECT_EQ(2, count);
    EXPECT_NEAR(60.5, confirmed, 1e-6);
}

}  // namespace
}  // namespace loose_vpr_matcher
