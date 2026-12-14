#include "loose_vpr_common/planar_math.h"
#include "loose_vpr_common/quaternion_utils.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <limits>

namespace
{

TEST(PlanarMathTest, PreservesAngleConventions)
{
    EXPECT_DOUBLE_EQ(180.0, loose_vpr_common::normalizeAngleDegrees(540.0));
    EXPECT_DOUBLE_EQ(-180.0, loose_vpr_common::normalizeAngleDegrees(-540.0));
    EXPECT_NEAR(-0.5 * loose_vpr_common::kPi,
                loose_vpr_common::normalizeAngleRadians(1.5 * loose_vpr_common::kPi),
                1e-12);
}

TEST(PlanarMathTest, BuildsCounterClockwiseRotation)
{
    const Eigen::Vector2d rotated =
        loose_vpr_common::rotationMatrix2d(0.5 * loose_vpr_common::kPi) *
        Eigen::Vector2d::UnitX();
    EXPECT_NEAR(0.0, rotated.x(), 1e-12);
    EXPECT_NEAR(1.0, rotated.y(), 1e-12);
}

TEST(QuaternionUtilsTest, SeparatesNormalizableAndNearUnitContracts)
{
    const Eigen::Quaterniond non_unit(2.0, 0.0, 0.0, 0.0);
    EXPECT_TRUE(loose_vpr_common::isFiniteNonzeroQuaternion(non_unit));
    EXPECT_FALSE(loose_vpr_common::isNormalizedQuaternion(non_unit));

    const Eigen::Quaterniond too_small(0.4, 0.0, 0.0, 0.0);
    EXPECT_FALSE(loose_vpr_common::isFiniteNonzeroQuaternion(too_small));
}

TEST(QuaternionUtilsTest, ExtractsYawUsingExistingConvention)
{
    const Eigen::Quaterniond orientation(
        Eigen::AngleAxisd(0.25 * loose_vpr_common::kPi,
                          Eigen::Vector3d::UnitZ()));
    EXPECT_NEAR(45.0, loose_vpr_common::quaternionYawDegrees(orientation), 1e-12);
}

TEST(QuaternionUtilsTest, RejectsNonFiniteMessage)
{
    geometry_msgs::msg::Quaternion quaternion;
    quaternion.w = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(loose_vpr_common::isNormalizedQuaternion(quaternion));
}

}  // namespace

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
