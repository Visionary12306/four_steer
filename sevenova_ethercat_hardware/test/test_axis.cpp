#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>

#include "sevenova_ethercat_hardware/axis.hpp"

namespace sevenova_ethercat_hardware
{
namespace
{

AxisConfig steeringAxis()
{
  AxisConfig axis;
  axis.joint_name = "steering";
  axis.role = AxisRole::kSteering;
  axis.operation_mode = 8;
  axis.maximum_velocity = kSteeringMaximumVelocity;
  return axis;
}

TEST(AxisConversion, UsesLoadSideEncoderCounts)
{
  auto axis = steeringAxis();
  EXPECT_EQ(positionToCounts(axis, kPi), 262144);
  EXPECT_EQ(positionToCounts(axis, -kPi), -262144);
  EXPECT_NEAR(countsToPosition(axis, 262144), kPi, 1e-12);
  EXPECT_EQ(velocityToCounts(axis, kTwoPi), 524288);
  EXPECT_NEAR(countsToVelocity(axis, 524288), kTwoPi, 1e-12);
}

TEST(AxisConversion, AppliesDirectionAndZeroOffset)
{
  auto axis = steeringAxis();
  axis.direction = -1;
  axis.zero_offset_counts = 1000;
  EXPECT_EQ(positionToCounts(axis, kPi), -261144);
  EXPECT_NEAR(countsToPosition(axis, -261144), kPi, 1e-12);
  EXPECT_EQ(velocityToCounts(axis, kTwoPi), -524288);
}

TEST(AxisLimits, SteeringIsLimitedToPlusMinusPi)
{
  const auto axis = steeringAxis();
  EXPECT_DOUBLE_EQ(clampPosition(axis, 2.0 * kPi), kPi);
  EXPECT_DOUBLE_EQ(clampPosition(axis, -2.0 * kPi), -kPi);
  EXPECT_DOUBLE_EQ(clampVelocity(axis, 1.0), kSteeringMaximumVelocity);
}

TEST(AxisLimits, DriveLimitIsTwentyFiveRpm)
{
  AxisConfig axis;
  axis.joint_name = "drive";
  axis.role = AxisRole::kDrive;
  axis.operation_mode = 9;
  axis.maximum_velocity = kDriveMaximumVelocity;
  EXPECT_NEAR(kDriveMaximumVelocity, 2.6179938779914944, 1e-12);
  EXPECT_NEAR(clampVelocity(axis, 10.0), kDriveMaximumVelocity, 1e-12);
  EXPECT_NEAR(velocityToCounts(axis, kDriveMaximumVelocity), 218453, 1.0);
}

TEST(AxisLimits, AppliesAccelerationRateLimit)
{
  EXPECT_DOUBLE_EQ(limitVelocityRate(0.0, 10.0, 2.0, 0.25), 0.5);
  EXPECT_DOUBLE_EQ(limitVelocityRate(1.0, -10.0, 2.0, 0.25), 0.5);
}

TEST(AxisFeedback, RejectsImplausibleVelocityAndPositionJump)
{
  auto axis = steeringAxis();
  std::string error;
  EXPECT_FALSE(validateFeedbackMotion(axis, 0.0, 0.0, 2.0, 0.020, true, error));
  EXPECT_FALSE(validateFeedbackMotion(axis, 0.0, 1.0, 0.0, 0.020, true, error));
  EXPECT_TRUE(validateFeedbackMotion(axis, 0.0, 0.01, 0.1, 0.020, true, error));
}

TEST(AxisValidation, RejectsWrongModeAndDirection)
{
  auto axis = steeringAxis();
  std::string error;
  axis.operation_mode = 9;
  EXPECT_FALSE(validateAxisConfig(axis, error));
  axis.operation_mode = 8;
  axis.direction = 0;
  EXPECT_FALSE(validateAxisConfig(axis, error));
}

}  // namespace
}  // namespace sevenova_ethercat_hardware
