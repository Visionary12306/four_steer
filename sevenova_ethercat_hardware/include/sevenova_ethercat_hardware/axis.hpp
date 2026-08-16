#ifndef SEVENOVA_ETHERCAT_HARDWARE__AXIS_HPP_
#define SEVENOVA_ETHERCAT_HARDWARE__AXIS_HPP_

#include <cstdint>
#include <string>

namespace sevenova_ethercat_hardware
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr std::uint32_t kLoadEncoderCountsPerRevolution = 524288U;
constexpr double kSteeringMaximumVelocity = kPi / 6.0;  // 30 deg/s
constexpr double kDriveMaximumVelocity = 25.0 * kTwoPi / 60.0;
constexpr double kSteeringMaximumAcceleration = 1.0;
constexpr double kDriveMaximumAcceleration = 25.0;  // 1 m/s^2 at a 0.04 m wheel radius.

enum class AxisRole
{
  kSteering,
  kDrive,
};

struct AxisConfig
{
  std::string joint_name;
  std::uint16_t slave_position{0};
  AxisRole role{AxisRole::kDrive};
  std::int8_t operation_mode{9};
  std::int8_t direction{1};
  std::int32_t zero_offset_counts{0};
  std::uint32_t counts_per_revolution{kLoadEncoderCountsPerRevolution};
  bool calibrated{false};
  double minimum_position{-kPi};
  double maximum_position{kPi};
  double maximum_velocity{kDriveMaximumVelocity};
  double maximum_acceleration{kDriveMaximumAcceleration};
};

struct AxisCommand
{
  std::int32_t target_position{0};
  std::int32_t target_velocity{0};
  std::int16_t target_torque{0};
  std::uint16_t maximum_torque{0};
  std::uint16_t control_word{0};
  std::int8_t operation_mode{0};
};

struct AxisFeedback
{
  std::uint16_t error_code{0};
  std::uint16_t status_word{0};
  std::int32_t actual_position{0};
  std::int32_t actual_velocity{0};
  std::int16_t actual_torque{0};
  std::int8_t operation_mode_display{0};
};

bool validateAxisConfig(const AxisConfig & config, std::string & error);
std::int32_t positionToCounts(const AxisConfig & config, double position_rad);
std::int32_t velocityToCounts(const AxisConfig & config, double velocity_rad_s);
double countsToPosition(const AxisConfig & config, std::int64_t counts);
double countsToVelocity(const AxisConfig & config, std::int32_t counts_per_second);
double clampPosition(const AxisConfig & config, double position_rad);
double clampVelocity(const AxisConfig & config, double velocity_rad_s);
double limitVelocityRate(
  double previous_velocity, double desired_velocity,
  double maximum_acceleration, double period_seconds);
bool validateFeedbackMotion(
  const AxisConfig & config, double previous_position, double current_position,
  double current_velocity, double period_seconds, bool initialized, std::string & error);

}  // namespace sevenova_ethercat_hardware

#endif  // SEVENOVA_ETHERCAT_HARDWARE__AXIS_HPP_
