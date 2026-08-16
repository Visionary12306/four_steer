#include "sevenova_ethercat_hardware/axis.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace sevenova_ethercat_hardware
{
namespace
{

std::int32_t saturatingRound(double value)
{
  const auto minimum = static_cast<double>(std::numeric_limits<std::int32_t>::min());
  const auto maximum = static_cast<double>(std::numeric_limits<std::int32_t>::max());
  return static_cast<std::int32_t>(std::llround(std::clamp(value, minimum, maximum)));
}

}  // namespace

bool validateAxisConfig(const AxisConfig & config, std::string & error)
{
  if (config.joint_name.empty()) {
    error = "joint_name must not be empty";
    return false;
  }
  if (config.direction != 1 && config.direction != -1) {
    error = config.joint_name + ": direction must be +1 or -1";
    return false;
  }
  if (config.counts_per_revolution == 0U) {
    error = config.joint_name + ": counts_per_revolution must be greater than zero";
    return false;
  }
  if (!std::isfinite(config.maximum_velocity) || config.maximum_velocity <= 0.0) {
    error = config.joint_name + ": maximum_velocity must be finite and greater than zero";
    return false;
  }
  if (!std::isfinite(config.maximum_acceleration) || config.maximum_acceleration <= 0.0) {
    error = config.joint_name + ": maximum_acceleration must be finite and greater than zero";
    return false;
  }
  if (config.role == AxisRole::kSteering) {
    if (config.operation_mode != 8) {
      error = config.joint_name + ": steering axes must use CSP mode 8";
      return false;
    }
    if (!std::isfinite(config.minimum_position) || !std::isfinite(config.maximum_position) ||
      config.minimum_position >= config.maximum_position)
    {
      error = config.joint_name + ": invalid steering position range";
      return false;
    }
  } else if (config.operation_mode != 9) {
    error = config.joint_name + ": drive axes must use CSV mode 9";
    return false;
  }
  error.clear();
  return true;
}

std::int32_t positionToCounts(const AxisConfig & config, double position_rad)
{
  const double revolutions = position_rad / kTwoPi;
  const double directed_counts =
    revolutions * static_cast<double>(config.counts_per_revolution) * config.direction;
  return saturatingRound(directed_counts + static_cast<double>(config.zero_offset_counts));
}

std::int32_t velocityToCounts(const AxisConfig & config, double velocity_rad_s)
{
  const double revolutions_per_second = velocity_rad_s / kTwoPi;
  return saturatingRound(
    revolutions_per_second * static_cast<double>(config.counts_per_revolution) * config.direction);
}

double countsToPosition(const AxisConfig & config, std::int64_t counts)
{
  const auto relative_counts = static_cast<double>(counts) - config.zero_offset_counts;
  return relative_counts * config.direction * kTwoPi /
         static_cast<double>(config.counts_per_revolution);
}

double countsToVelocity(const AxisConfig & config, std::int32_t counts_per_second)
{
  return static_cast<double>(counts_per_second) * config.direction * kTwoPi /
         static_cast<double>(config.counts_per_revolution);
}

double clampPosition(const AxisConfig & config, double position_rad)
{
  if (config.role != AxisRole::kSteering) {
    return position_rad;
  }
  return std::clamp(position_rad, config.minimum_position, config.maximum_position);
}

double clampVelocity(const AxisConfig & config, double velocity_rad_s)
{
  return std::clamp(velocity_rad_s, -config.maximum_velocity, config.maximum_velocity);
}

double limitVelocityRate(
  double previous_velocity, double desired_velocity,
  double maximum_acceleration, double period_seconds)
{
  if (!std::isfinite(previous_velocity) || !std::isfinite(desired_velocity) ||
    !std::isfinite(maximum_acceleration) || maximum_acceleration <= 0.0 ||
    !std::isfinite(period_seconds) || period_seconds <= 0.0)
  {
    return 0.0;
  }
  const double maximum_step = maximum_acceleration * period_seconds;
  return std::clamp(
    desired_velocity, previous_velocity - maximum_step, previous_velocity + maximum_step);
}

bool validateFeedbackMotion(
  const AxisConfig & config, double previous_position, double current_position,
  double current_velocity, double period_seconds, bool initialized, std::string & error)
{
  if (!std::isfinite(current_position) || !std::isfinite(current_velocity)) {
    error = config.joint_name + ": non-finite encoder feedback";
    return false;
  }

  constexpr double kVelocityToleranceFactor = 1.5;
  constexpr double kVelocityToleranceRadPerSecond = 0.05;
  const double velocity_limit =
    config.maximum_velocity * kVelocityToleranceFactor + kVelocityToleranceRadPerSecond;
  if (std::abs(current_velocity) > velocity_limit) {
    error = config.joint_name + ": encoder velocity exceeds the plausibility limit";
    return false;
  }

  if (config.role == AxisRole::kSteering) {
    constexpr double kSteeringPositionMargin = 10.0 * kPi / 180.0;
    if (current_position < config.minimum_position - kSteeringPositionMargin ||
      current_position > config.maximum_position + kSteeringPositionMargin)
    {
      error = config.joint_name + ": steering position is outside the calibrated range";
      return false;
    }
  }

  if (initialized && std::isfinite(previous_position) && std::isfinite(period_seconds) &&
    period_seconds > 0.0)
  {
    constexpr double kJumpToleranceFactor = 5.0;
    constexpr double kJumpToleranceRadians = 0.05;
    const double maximum_delta =
      config.maximum_velocity * period_seconds * kJumpToleranceFactor + kJumpToleranceRadians;
    if (std::abs(current_position - previous_position) > maximum_delta) {
      error = config.joint_name + ": encoder position jump exceeds the plausibility limit";
      return false;
    }
  }

  error.clear();
  return true;
}

}  // namespace sevenova_ethercat_hardware
