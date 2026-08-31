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

#include "swerve_controller/pid.hpp"

#include <cmath>
#include <stdexcept>

#include "swerve_controller/math_utils.hpp"

namespace swerve_controller
{

Pid::Pid(const PidGains & gains)
{
  setGains(gains);
}

void Pid::setGains(const PidGains & gains)
{
  if (!std::isfinite(gains.kp) || !std::isfinite(gains.ki) ||
    !std::isfinite(gains.kd) || !std::isfinite(gains.integral_limit) ||
    !std::isfinite(gains.output_limit) ||
    gains.kp < 0.0 || gains.ki < 0.0 || gains.kd < 0.0 ||
    gains.integral_limit < 0.0 || gains.output_limit < 0.0)
  {
    throw std::invalid_argument("PID gains and limits must be non-negative");
  }
  gains_ = gains;
  reset();
}

void Pid::reset()
{
  integral_ = 0.0;
  previous_error_ = 0.0;
  has_previous_error_ = false;
}

double Pid::update(const double error, const double dt_seconds)
{
  if (!std::isfinite(error) || !std::isfinite(dt_seconds) || dt_seconds <= 0.0) {
    return 0.0;
  }

  integral_ += error * dt_seconds;
  if (gains_.integral_limit > 0.0) {
    integral_ = clamp(integral_, -gains_.integral_limit, gains_.integral_limit);
  }

  double derivative = 0.0;
  if (has_previous_error_) {
    derivative = (error - previous_error_) / dt_seconds;
  }
  previous_error_ = error;
  has_previous_error_ = true;

  double output = gains_.kp * error + gains_.ki * integral_ + gains_.kd * derivative;
  if (gains_.output_limit > 0.0) {
    output = clamp(output, -gains_.output_limit, gains_.output_limit);
  }
  return output;
}

}  // namespace swerve_controller
