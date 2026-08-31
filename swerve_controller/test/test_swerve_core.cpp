// Copyright 2026 visionaryhs
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "gtest/gtest.h"

#include "swerve_controller/dji_protocol.hpp"
#include "swerve_controller/math_utils.hpp"
#include "swerve_controller/pid.hpp"
#include "swerve_controller/swerve_kinematics.hpp"
#include "swerve_controller/swerve_module.hpp"

namespace swerve_controller
{
namespace
{

TEST(MathUtils, NormalizesAndFindsShortestDistance)
{
  EXPECT_NEAR(normalizeAngle(3.0 * kPi), -kPi, 1e-12);
  EXPECT_NEAR(
    shortestAngularDistance(170.0 * kPi / 180.0, -170.0 * kPi / 180.0),
    20.0 * kPi / 180.0, 1e-12);
  EXPECT_NEAR(motorRpmToLinearSpeed(190.0, 0.1, 19.0), kTwoPi * 0.1 / 6.0, 1e-12);
}

TEST(Pid, AppliesOutputAndIntegralLimits)
{
  Pid controller({2.0, 1.0, 0.0, 0.5, 3.0});
  EXPECT_DOUBLE_EQ(controller.update(10.0, 1.0), 3.0);
  EXPECT_DOUBLE_EQ(controller.update(-10.0, 1.0), -3.0);
  EXPECT_DOUBLE_EQ(controller.update(0.0, 1.0), -0.5);
}

TEST(Pid, RejectsNonFiniteGains)
{
  EXPECT_THROW(
    Pid({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0, 1.0}),
    std::invalid_argument);
}

TEST(DjiProtocol, UsesManualSpecifiedIdentifiers)
{
  EXPECT_EQ(commandCanId(MotorModel::kC620, 1), 0x200U);
  EXPECT_EQ(commandCanId(MotorModel::kC620, 5), 0x1FFU);
  EXPECT_EQ(feedbackCanId(MotorModel::kC620, 4), 0x204U);
  EXPECT_EQ(commandCanId(MotorModel::kGm6020, 1), 0x1FFU);
  EXPECT_EQ(commandCanId(MotorModel::kGm6020, 5), 0x2FFU);
  EXPECT_EQ(feedbackCanId(MotorModel::kGm6020, 4), 0x208U);
}

TEST(DjiProtocol, PacksSignedBigEndianCommands)
{
  const auto frame = makeCommandFrame(
    MotorModel::kC620, 0x200U, {0x1234, -2, 16384, -16384});
  const std::array<std::uint8_t, 8> expected{0x12, 0x34, 0xFF, 0xFE, 0x40, 0x00, 0xC0, 0x00};
  EXPECT_EQ(frame.id, 0x200U);
  EXPECT_EQ(frame.data, expected);
}

TEST(DjiProtocol, DecodesFeedback)
{
  CanFrame frame;
  frame.id = 0x201U;
  frame.data = {0x1F, 0xFF, 0xFF, 0x9C, 0x12, 0x34, 75, 3};
  const auto feedback = decodeFeedback(MotorModel::kC620, 1, frame);
  ASSERT_TRUE(feedback.has_value());
  EXPECT_EQ(feedback->encoder, 8191U);
  EXPECT_EQ(feedback->rpm, -100);
  EXPECT_EQ(feedback->torque, 0x1234);
  EXPECT_EQ(feedback->temperature, 75U);
  EXPECT_EQ(feedback->error, 3U);
}

TEST(SwerveKinematics, ForwardAndInverseAreConsistent)
{
  SwerveKinematics kinematics(0.4, 0.4);
  const ChassisVelocity expected{1.2, -0.35, 0.8};
  const auto modules = kinematics.toModuleStates(expected, 100.0);
  const auto actual = kinematics.toChassisVelocity(modules);
  EXPECT_NEAR(actual.vx, expected.vx, 1e-12);
  EXPECT_NEAR(actual.vy, expected.vy, 1e-12);
  EXPECT_NEAR(actual.wz, expected.wz, 1e-12);
}

TEST(SwerveKinematics, DesaturatesTogether)
{
  SwerveKinematics kinematics(0.4, 0.4);
  const auto modules = kinematics.toModuleStates({4.0, 0.0, 2.0}, 2.0);
  double maximum = 0.0;
  for (const auto & module : modules) {
    maximum = std::max(maximum, std::abs(module.speed));
  }
  EXPECT_NEAR(maximum, 2.0, 1e-12);
}

TEST(SwerveModule, OptimizesSteeringByReversingDrive)
{
  ModuleConfig config;
  config.name = "test";
  config.turn_id = 1;
  config.drive_id = 1;
  config.wheel_radius = 0.1;
  config.drive_gear_ratio = 19.0;
  SwerveModule module(config, {1.0, 0.0, 0.0, 0.0, 100.0},
    {1.0, 0.0, 0.0, 0.0, 100.0});
  module.setSimulatedState({0.0, 0.0});
  module.setTarget({1.0, kPi});
  EXPECT_NEAR(module.targetState().speed, -1.0, 1e-12);
  EXPECT_NEAR(module.targetState().angle, 0.0, 1e-12);
}

TEST(SwerveModule, WaitsForFeedbackBeforeHoldingAStoppedAngle)
{
  ModuleConfig config;
  config.name = "test";
  config.turn_id = 1;
  config.drive_id = 1;
  config.wheel_radius = 0.1;
  config.drive_gear_ratio = 19.0;
  SwerveModule module(config, {}, {});

  module.setTarget({});
  MotorFeedback turn_feedback;
  turn_feedback.encoder = 2048;
  module.updateTurnFeedback(turn_feedback);
  module.setTarget({});
  EXPECT_NEAR(module.targetState().angle, kPi * 0.5, 1e-12);
}

TEST(SwerveModule, AppliesCosineSteeringAlignmentGate)
{
  ModuleConfig config;
  config.name = "test";
  config.turn_id = 1;
  config.drive_id = 1;
  config.wheel_radius = 0.1;
  config.drive_gear_ratio = 19.0;
  SwerveModule module(config, {}, {});
  module.setSimulatedState({0.0, 0.0});

  module.setTarget({1.0, 3.0 * kPi / 180.0});
  EXPECT_NEAR(module.driveAlignmentScale(), 1.0, 1e-12);

  module.setTarget({1.0, 9.0 * kPi / 180.0});
  EXPECT_NEAR(module.driveAlignmentScale(), 0.5, 1e-12);

  module.setTarget({1.0, 15.0 * kPi / 180.0});
  EXPECT_NEAR(module.driveAlignmentScale(), 0.0, 1e-12);

  module.setTarget({0.0, kPi * 0.5});
  EXPECT_NEAR(module.driveAlignmentScale(), 1.0, 1e-12);
}

TEST(SwerveModule, AppliesGlobalAlignmentScaleToDriveTarget)
{
  ModuleConfig config;
  config.name = "test";
  config.turn_id = 1;
  config.drive_id = 1;
  config.wheel_radius = 0.1;
  config.drive_gear_ratio = 19.0;
  SwerveModule module(config, {1000.0, 0.0, 0.0, 0.0, 2000.0}, {});
  module.setSimulatedState({0.0, 0.0});
  module.setTarget({1.0, 0.0});

  const auto command = module.calculateCommand(0.005, true, 0.25);
  EXPECT_EQ(command.drive_current, 250);
}

}  // namespace
}  // namespace swerve_controller
