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

#include "swerve_controller/swerve_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace swerve_controller
{

SwerveKinematics::SwerveKinematics(const double wheel_base, const double track_width)
{
  setGeometry(wheel_base, track_width);
}

void SwerveKinematics::setGeometry(const double wheel_base, const double track_width)
{
  if (!std::isfinite(wheel_base) || !std::isfinite(track_width) ||
    wheel_base <= 0.0 || track_width <= 0.0)
  {
    throw std::invalid_argument("wheel_base and track_width must be finite and positive");
  }

  const double half_length = wheel_base * 0.5;
  const double half_width = track_width * 0.5;
  positions_ = {{{half_length, half_width}, {half_length, -half_width},
    {-half_length, half_width}, {-half_length, -half_width}}};
}

ModuleStates SwerveKinematics::toModuleStates(
  const ChassisVelocity & chassis_velocity, const double max_wheel_speed) const
{
  ModuleStates states{};
  double largest_speed = 0.0;
  for (std::size_t index = 0; index < states.size(); ++index) {
    const auto & position = positions_[index];
    const double wheel_vx = chassis_velocity.vx - chassis_velocity.wz * position.y;
    const double wheel_vy = chassis_velocity.vy + chassis_velocity.wz * position.x;
    states[index].speed = std::hypot(wheel_vx, wheel_vy);
    states[index].angle = std::atan2(wheel_vy, wheel_vx);
    largest_speed = std::max(largest_speed, states[index].speed);
  }

  if (max_wheel_speed > 0.0 && largest_speed > max_wheel_speed) {
    const double scale = max_wheel_speed / largest_speed;
    for (auto & state : states) {
      state.speed *= scale;
    }
  }
  return states;
}

ChassisVelocity SwerveKinematics::toChassisVelocity(const ModuleStates & module_states) const
{
  ChassisVelocity velocity;
  double rotation_numerator = 0.0;
  double rotation_denominator = 0.0;

  for (std::size_t index = 0; index < module_states.size(); ++index) {
    const double wheel_vx = module_states[index].speed * std::cos(module_states[index].angle);
    const double wheel_vy = module_states[index].speed * std::sin(module_states[index].angle);
    velocity.vx += wheel_vx;
    velocity.vy += wheel_vy;
    rotation_numerator += -positions_[index].y * wheel_vx + positions_[index].x * wheel_vy;
    rotation_denominator +=
      positions_[index].x * positions_[index].x + positions_[index].y * positions_[index].y;
  }

  velocity.vx /= static_cast<double>(module_states.size());
  velocity.vy /= static_cast<double>(module_states.size());
  velocity.wz = rotation_denominator > 0.0 ? rotation_numerator / rotation_denominator : 0.0;
  return velocity;
}

}  // namespace swerve_controller
