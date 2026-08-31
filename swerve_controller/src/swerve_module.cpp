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

#include "swerve_controller/swerve_module.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include "swerve_controller/math_utils.hpp"

namespace swerve_controller
{

SwerveModule::SwerveModule(
  const ModuleConfig & config, const PidGains & drive_gains,
  const PidGains & turn_gains)
: config_(config), drive_pid_(drive_gains), turn_pid_(turn_gains)
{
  if (config_.name.empty() || !std::isfinite(config_.turn_offset) ||
    !std::isfinite(config_.wheel_radius) || !std::isfinite(config_.drive_gear_ratio) ||
    !std::isfinite(config_.stop_speed_threshold) ||
    !std::isfinite(config_.alignment_full_speed_angle) ||
    !std::isfinite(config_.alignment_stop_angle) || config_.wheel_radius <= 0.0 ||
    config_.drive_gear_ratio <= 0.0 || config_.stop_speed_threshold < 0.0 ||
    config_.alignment_full_speed_angle < 0.0 ||
    config_.alignment_stop_angle <= config_.alignment_full_speed_angle ||
    config_.alignment_stop_angle > kPi * 0.5 ||
    config_.max_drive_command <= 0 || config_.max_turn_command <= 0)
  {
    throw std::invalid_argument("Invalid swerve module configuration");
  }
}

void SwerveModule::setTarget(const ModuleState & desired_state)
{
  if (!std::isfinite(desired_state.speed) || !std::isfinite(desired_state.angle)) {
    target_state_ = {};
    resetControllers();
    return;
  }

  if (std::abs(desired_state.speed) < config_.stop_speed_threshold) {
    target_state_.speed = 0.0;
    if (!target_initialized_ || !has_turn_feedback_) {
      target_state_.angle = measured_state_.angle;
      target_initialized_ = has_turn_feedback_;
    }
    return;
  }

  target_state_ = desired_state;
  target_state_.angle = normalizeAngle(target_state_.angle);
  const double error = shortestAngularDistance(measured_state_.angle, target_state_.angle);
  if (std::abs(error) > kPi * 0.5) {
    target_state_.angle = normalizeAngle(target_state_.angle + kPi);
    target_state_.speed = -target_state_.speed;
  }
  target_initialized_ = true;
}

void SwerveModule::updateDriveFeedback(const MotorFeedback & feedback)
{
  const double direction = config_.drive_inverted ? -1.0 : 1.0;
  measured_state_.speed = direction * motorRpmToLinearSpeed(
    feedback.rpm, config_.wheel_radius, config_.drive_gear_ratio);
  has_drive_feedback_ = true;
}

void SwerveModule::updateTurnFeedback(const MotorFeedback & feedback)
{
  const double direction = config_.turn_inverted ? -1.0 : 1.0;
  measured_state_.angle = normalizeAngle(
    direction * encoderToRadians(feedback.encoder) - config_.turn_offset);
  has_turn_feedback_ = true;
}

void SwerveModule::setSimulatedState(const ModuleState & state)
{
  measured_state_.speed = state.speed;
  measured_state_.angle = normalizeAngle(state.angle);
  has_drive_feedback_ = true;
  has_turn_feedback_ = true;
}

double SwerveModule::driveAlignmentScale() const
{
  if (std::abs(target_state_.speed) < config_.stop_speed_threshold) {
    return 1.0;
  }
  if (!has_turn_feedback_) {
    return 0.0;
  }

  const double error = std::abs(
    shortestAngularDistance(measured_state_.angle, target_state_.angle));
  if (error <= config_.alignment_full_speed_angle) {
    return 1.0;
  }
  if (error >= config_.alignment_stop_angle) {
    return 0.0;
  }

  const double progress =
    (config_.alignment_stop_angle - error) /
    (config_.alignment_stop_angle - config_.alignment_full_speed_angle);
  return 0.5 - 0.5 * std::cos(kPi * progress);
}

ModuleCommand SwerveModule::calculateCommand(
  const double dt_seconds, const bool output_enabled, const double drive_scale)
{
  if (!output_enabled || !has_drive_feedback_ || !has_turn_feedback_) {
    resetControllers();
    return {};
  }

  const double safe_drive_scale = std::isfinite(drive_scale) ?
    clamp(drive_scale, 0.0, 1.0) : 0.0;
  const double aligned_target_speed = target_state_.speed * safe_drive_scale;
  const double drive_error = aligned_target_speed - measured_state_.speed;
  const double turn_error = shortestAngularDistance(measured_state_.angle, target_state_.angle);
  const double drive_output = clamp(
    drive_pid_.update(drive_error, dt_seconds),
    -static_cast<double>(config_.max_drive_command),
    static_cast<double>(config_.max_drive_command));
  const double turn_output = clamp(
    turn_pid_.update(turn_error, dt_seconds),
    -static_cast<double>(config_.max_turn_command),
    static_cast<double>(config_.max_turn_command));

  return {
    static_cast<std::int16_t>(std::lround(drive_output)),
    static_cast<std::int16_t>(std::lround(turn_output))};
}

void SwerveModule::resetControllers()
{
  drive_pid_.reset();
  turn_pid_.reset();
}

}  // namespace swerve_controller
