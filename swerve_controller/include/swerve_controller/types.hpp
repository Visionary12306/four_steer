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

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace swerve_controller
{

constexpr std::size_t kModuleCount = 4;

enum class MotorModel
{
  kC620,
  kGm6020,
};

struct ChassisVelocity
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct ModulePosition
{
  double x{0.0};
  double y{0.0};
};

struct ModuleState
{
  double speed{0.0};
  double angle{0.0};
};

using ModuleStates = std::array<ModuleState, kModuleCount>;
using ModulePositions = std::array<ModulePosition, kModuleCount>;

struct MotorFeedback
{
  std::uint16_t encoder{0};
  std::int16_t rpm{0};
  std::int16_t torque{0};
  std::uint8_t temperature{0};
  std::uint8_t error{0};
};

struct ModuleCommand
{
  std::int16_t drive_current{0};
  std::int16_t turn_voltage{0};
};

struct ModuleConfig
{
  std::string name;
  std::uint8_t turn_id{0};
  std::uint8_t drive_id{0};
  double turn_offset{0.0};
  bool turn_inverted{false};
  bool drive_inverted{false};
  double wheel_radius{0.0};
  double drive_gear_ratio{1.0};
  double stop_speed_threshold{1e-3};
  double alignment_full_speed_angle{0.0523598775598299};
  double alignment_stop_angle{0.2617993877991494};
  std::int16_t max_drive_command{16384};
  std::int16_t max_turn_command{30000};
};

}  // namespace swerve_controller
