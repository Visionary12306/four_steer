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

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace swerve_controller
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kDjiEncoderCounts = 8192.0;

template<typename T>
constexpr T clamp(const T value, const T low, const T high)
{
  return std::min(std::max(value, low), high);
}

inline double normalizeAngle(double angle)
{
  angle = std::fmod(angle + kPi, kTwoPi);
  if (angle < 0.0) {
    angle += kTwoPi;
  }
  return angle - kPi;
}

inline double shortestAngularDistance(const double from, const double to)
{
  return normalizeAngle(to - from);
}

inline double encoderToRadians(const std::uint16_t encoder)
{
  return static_cast<double>(encoder % 8192U) * kTwoPi / kDjiEncoderCounts;
}

inline double motorRpmToLinearSpeed(
  const double motor_rpm, const double wheel_radius, const double gear_ratio)
{
  return motor_rpm / gear_ratio * kTwoPi * wheel_radius / 60.0;
}

inline double linearSpeedToMotorRpm(
  const double linear_speed, const double wheel_radius, const double gear_ratio)
{
  return linear_speed * 60.0 * gear_ratio / (kTwoPi * wheel_radius);
}

}  // namespace swerve_controller
