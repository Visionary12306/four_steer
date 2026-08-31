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
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "swerve_controller/dji_protocol.hpp"
#include "swerve_controller/math_utils.hpp"
#include "swerve_controller/pid.hpp"
#include "swerve_controller/swerve_kinematics.hpp"
#include "swerve_controller/swerve_module.hpp"
#include "swerve_controller/types.hpp"

namespace swerve_controller
{
namespace
{

using SteadyClock = std::chrono::steady_clock;

std::chrono::nanoseconds timerPeriod(const double frequency)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / frequency));
}

bool finiteTwist(const geometry_msgs::msg::Twist & message)
{
  return std::isfinite(message.linear.x) && std::isfinite(message.linear.y) &&
         std::isfinite(message.angular.z);
}

}  // namespace

class SwerveControllerNode : public rclcpp::Node
{
public:
  SwerveControllerNode()
  : Node("swerve_controller"), kinematics_(0.307, 0.307)
  {
    loadParameters();
    validateConfiguration();
    createModules();

    if (hardware_enabled_) {
      can_ = std::make_unique<SocketCan>(can_interface_);
      RCLCPP_INFO(
        get_logger(),
        "Hardware armed on %s; non-zero output requires fresh feedback and cmd_vel",
        can_interface_.c_str());
    }

    cmd_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {onCmdVel(*message);});
    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(10));
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    last_control_time_ = SteadyClock::now();
    control_timer_ = create_wall_timer(
      timerPeriod(control_frequency_), [this]() {controlStep();});
    odom_timer_ = create_wall_timer(
      timerPeriod(odom_frequency_), [this]() {publishOdometry();});

    RCLCPP_INFO(
      get_logger(),
      "Ready: mode=%s, geometry=%.3f x %.3f m, wheel_radius=%.3f m, output=%s",
      simulation_mode_ ? "simulation" : "hardware/passive", wheel_base_, track_width_,
      wheel_radius_, hardware_enabled_ ? "ARMED" : "DISABLED");
    if (wheel_radius_ >= 0.2) {
      RCLCPP_WARN(
        get_logger(),
        "wheel_radius=%.3f m is unusually large; confirm this is radius, not diameter",
        wheel_radius_);
    }
  }

  ~SwerveControllerNode() override
  {
    if (can_ && can_->isOpen()) {
      try {
        sendCommands({});
      } catch (const std::exception &) {
        // Destructors must not throw. A physical emergency stop is still required.
      }
    }
  }

private:
  void loadParameters()
  {
    wheel_base_ = declare_parameter<double>("wheel_base", 0.307);
    track_width_ = declare_parameter<double>("track_width", 0.307);
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.058);
    drive_gear_ratio_ = declare_parameter<double>("drive_gear_ratio", 19.0);
    max_wheel_speed_ = declare_parameter<double>("max_wheel_speed", 3.0);
    stop_speed_threshold_ = declare_parameter<double>("stop_speed_threshold", 0.01);
    alignment_full_speed_angle_deg_ =
      declare_parameter<double>("alignment.full_speed_angle_deg", 3.0);
    alignment_stop_angle_deg_ =
      declare_parameter<double>("alignment.stop_angle_deg", 15.0);

    hardware_enabled_ = declare_parameter<bool>("hardware_enabled", false);
    simulation_mode_ = declare_parameter<bool>("simulation_mode", true);
    calibration_mode_ = declare_parameter<bool>("calibration_mode", false);
    can_interface_ = declare_parameter<std::string>("can_interface", "can0");
    control_frequency_ = declare_parameter<double>("control_frequency", 200.0);
    odom_frequency_ = declare_parameter<double>("odom_frequency", 50.0);
    cmd_vel_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.25);
    feedback_timeout_ = declare_parameter<double>("feedback_timeout", 0.10);
    simulation_time_constant_ = declare_parameter<double>("simulation_time_constant", 0.08);
    max_motor_temperature_ = declare_parameter<int>("max_motor_temperature", 100);

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);

    drive_gains_.kp = declare_parameter<double>("drive_pid.kp", 2500.0);
    drive_gains_.ki = declare_parameter<double>("drive_pid.ki", 200.0);
    drive_gains_.kd = declare_parameter<double>("drive_pid.kd", 0.0);
    drive_gains_.integral_limit = declare_parameter<double>("drive_pid.integral_limit", 5.0);
    drive_gains_.output_limit = declare_parameter<double>("drive_pid.output_limit", 12000.0);
    turn_gains_.kp = declare_parameter<double>("turn_pid.kp", 12000.0);
    turn_gains_.ki = declare_parameter<double>("turn_pid.ki", 0.0);
    turn_gains_.kd = declare_parameter<double>("turn_pid.kd", 250.0);
    turn_gains_.integral_limit = declare_parameter<double>("turn_pid.integral_limit", 1.0);
    turn_gains_.output_limit = declare_parameter<double>("turn_pid.output_limit", 24000.0);

    const std::array<std::string, kModuleCount> names{
      "front_left", "front_right", "rear_left", "rear_right"};
    module_configs_.reserve(kModuleCount);
    for (std::size_t index = 0; index < names.size(); ++index) {
      const std::string prefix = "modules." + names[index] + ".";
      ModuleConfig config;
      config.name = names[index];
      const int turn_id =
        declare_parameter<int>(prefix + "turn_id", static_cast<int>(index + 1U));
      const int drive_id =
        declare_parameter<int>(prefix + "drive_id", static_cast<int>(index + 1U));
      if (turn_id < 1 || turn_id > 7 || drive_id < 1 || drive_id > 8) {
        throw std::invalid_argument("C620 IDs must be 1..8 and GM6020 IDs must be 1..7");
      }
      config.turn_id = static_cast<std::uint8_t>(turn_id);
      config.drive_id = static_cast<std::uint8_t>(drive_id);
      config.turn_offset = declare_parameter<double>(prefix + "turn_offset", 0.0);
      config.turn_inverted = declare_parameter<bool>(prefix + "turn_inverted", false);
      config.drive_inverted = declare_parameter<bool>(prefix + "drive_inverted", false);
      config.wheel_radius = wheel_radius_;
      config.drive_gear_ratio = drive_gear_ratio_;
      config.stop_speed_threshold = stop_speed_threshold_;
      config.alignment_full_speed_angle = alignment_full_speed_angle_deg_ * kPi / 180.0;
      config.alignment_stop_angle = alignment_stop_angle_deg_ * kPi / 180.0;
      config.max_drive_command = 16384;
      config.max_turn_command = 30000;
      module_configs_.push_back(config);
    }

    kinematics_.setGeometry(wheel_base_, track_width_);
  }

  void validateConfiguration()
  {
    if (hardware_enabled_ && simulation_mode_) {
      throw std::invalid_argument("hardware_enabled and simulation_mode cannot both be true");
    }
    if (!std::isfinite(wheel_radius_) || !std::isfinite(drive_gear_ratio_) ||
      !std::isfinite(max_wheel_speed_) || !std::isfinite(stop_speed_threshold_) ||
      !std::isfinite(alignment_full_speed_angle_deg_) ||
      !std::isfinite(alignment_stop_angle_deg_) ||
      !std::isfinite(control_frequency_) || !std::isfinite(odom_frequency_) ||
      !std::isfinite(cmd_vel_timeout_) || !std::isfinite(feedback_timeout_) ||
      !std::isfinite(simulation_time_constant_) ||
      wheel_radius_ <= 0.0 || drive_gear_ratio_ <= 0.0 || max_wheel_speed_ <= 0.0 ||
      stop_speed_threshold_ < 0.0 || control_frequency_ <= 0.0 || odom_frequency_ <= 0.0 ||
      alignment_full_speed_angle_deg_ < 0.0 ||
      alignment_stop_angle_deg_ <= alignment_full_speed_angle_deg_ ||
      alignment_stop_angle_deg_ > 90.0 ||
      cmd_vel_timeout_ <= 0.0 || feedback_timeout_ <= 0.0 ||
      simulation_time_constant_ <= 0.0 || max_motor_temperature_ <= 0 ||
      max_motor_temperature_ > 255 || odom_frame_.empty() || base_frame_.empty())
    {
      throw std::invalid_argument(
              "One or more controller parameters are outside their valid range");
    }

    std::set<std::uint8_t> drive_ids;
    std::set<std::uint8_t> turn_ids;
    std::set<std::uint32_t> feedback_ids;
    std::set<std::uint32_t> drive_command_ids;
    std::set<std::uint32_t> turn_command_ids;
    for (const auto & config : module_configs_) {
      if (config.drive_id == 0U || config.drive_id > 8U ||
        config.turn_id == 0U || config.turn_id > 7U)
      {
        throw std::invalid_argument("C620 IDs must be 1..8 and GM6020 IDs must be 1..7");
      }
      if (!drive_ids.insert(config.drive_id).second || !turn_ids.insert(config.turn_id).second) {
        throw std::invalid_argument("Motor IDs must be unique within each motor model");
      }
      if (!feedback_ids.insert(feedbackCanId(MotorModel::kC620, config.drive_id)).second ||
        !feedback_ids.insert(feedbackCanId(MotorModel::kGm6020, config.turn_id)).second)
      {
        throw std::invalid_argument("Configured C620 and GM6020 feedback CAN IDs overlap");
      }
      drive_command_ids.insert(commandCanId(MotorModel::kC620, config.drive_id));
      turn_command_ids.insert(commandCanId(MotorModel::kGm6020, config.turn_id));
    }
    for (const auto id : drive_command_ids) {
      if (turn_command_ids.count(id) != 0U) {
        throw std::invalid_argument("Configured C620 and GM6020 command CAN IDs overlap");
      }
    }
  }

  void createModules()
  {
    modules_.reserve(kModuleCount);
    for (const auto & config : module_configs_) {
      modules_.push_back(std::make_unique<SwerveModule>(config, drive_gains_, turn_gains_));
    }
    if (simulation_mode_) {
      for (auto & module : modules_) {
        module->setSimulatedState({});
      }
    }
  }

  void onCmdVel(const geometry_msgs::msg::Twist & message)
  {
    if (!finiteTwist(message)) {
      RCLCPP_WARN(get_logger(), "Ignoring cmd_vel containing NaN or infinity");
      return;
    }
    latest_command_ = {message.linear.x, message.linear.y, message.angular.z};
    last_command_time_ = SteadyClock::now();
    command_received_ = true;
  }

  bool commandIsFresh(const SteadyClock::time_point now) const
  {
    return command_received_ &&
           std::chrono::duration<double>(now - last_command_time_).count() <= cmd_vel_timeout_;
  }

  bool feedbackIsFresh(const SteadyClock::time_point now) const
  {
    if (simulation_mode_) {
      return true;
    }
    for (std::size_t index = 0; index < kModuleCount; ++index) {
      if (last_drive_feedback_[index] == SteadyClock::time_point{} ||
        last_turn_feedback_[index] == SteadyClock::time_point{} ||
        std::chrono::duration<double>(now - last_drive_feedback_[index]).count() >
        feedback_timeout_ ||
        std::chrono::duration<double>(now - last_turn_feedback_[index]).count() >
        feedback_timeout_ ||
        drive_fault_[index] || turn_fault_[index])
      {
        return false;
      }
    }
    return true;
  }

  void receiveCanFeedback(const SteadyClock::time_point now)
  {
    if (!can_) {
      return;
    }
    try {
      for (std::size_t frame_count = 0; frame_count < 256U; ++frame_count) {
        const auto frame = can_->receive();
        if (!frame) {
          break;
        }
        for (std::size_t index = 0; index < modules_.size(); ++index) {
          const auto & config = module_configs_[index];
          if (frame->id == feedbackCanId(MotorModel::kC620, config.drive_id)) {
            const auto feedback = decodeFeedback(MotorModel::kC620, config.drive_id, *frame);
            if (feedback) {
              modules_[index]->updateDriveFeedback(*feedback);
              last_drive_feedback_[index] = now;
              drive_fault_[index] = feedback->error != 0U ||
                feedback->temperature >= static_cast<std::uint8_t>(max_motor_temperature_);
              if (drive_fault_[index]) {
                RCLCPP_ERROR_THROTTLE(
                  get_logger(), *get_clock(), 1000,
                  "%s C620 fault: error=%u temperature=%u C", config.name.c_str(),
                  feedback->error, feedback->temperature);
              }
            }
          }
          if (frame->id == feedbackCanId(MotorModel::kGm6020, config.turn_id)) {
            const auto feedback = decodeFeedback(MotorModel::kGm6020, config.turn_id, *frame);
            if (feedback) {
              modules_[index]->updateTurnFeedback(*feedback);
              last_turn_feedback_[index] = now;
              turn_fault_[index] =
                feedback->temperature >= static_cast<std::uint8_t>(max_motor_temperature_);
              if (turn_fault_[index]) {
                RCLCPP_ERROR_THROTTLE(
                  get_logger(), *get_clock(), 1000, "%s GM6020 over temperature: %u C",
                  config.name.c_str(), feedback->temperature);
              }
            }
          }
        }
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000, "CAN receive failed: %s", error.what());
    }
  }

  void updateSimulation(const double dt_seconds, const double drive_scale)
  {
    const double alpha = 1.0 - std::exp(-dt_seconds / simulation_time_constant_);
    for (std::size_t index = 0; index < modules_.size(); ++index) {
      const auto measured = modules_[index]->measuredState();
      const auto target = modules_[index]->targetState();
      ModuleState simulated;
      const double aligned_target_speed = target.speed * drive_scale;
      simulated.speed = measured.speed + alpha * (aligned_target_speed - measured.speed);
      simulated.angle = normalizeAngle(
        measured.angle + alpha * shortestAngularDistance(measured.angle, target.angle));
      modules_[index]->setSimulatedState(simulated);
    }
  }

  void controlStep()
  {
    const auto now = SteadyClock::now();
    double dt_seconds = std::chrono::duration<double>(now - last_control_time_).count();
    last_control_time_ = now;
    if (!std::isfinite(dt_seconds) || dt_seconds <= 0.0 || dt_seconds > 0.1) {
      dt_seconds = 1.0 / control_frequency_;
    }

    receiveCanFeedback(now);
    const bool command_fresh = commandIsFresh(now);
    const ChassisVelocity requested = command_fresh ? latest_command_ : ChassisVelocity{};
    const auto desired_states = kinematics_.toModuleStates(requested, max_wheel_speed_);
    for (std::size_t index = 0; index < modules_.size(); ++index) {
      modules_[index]->setTarget(desired_states[index]);
    }

    double drive_alignment_scale = 1.0;
    for (const auto & module : modules_) {
      drive_alignment_scale = std::min(drive_alignment_scale, module->driveAlignmentScale());
    }

    if (simulation_mode_) {
      updateSimulation(dt_seconds, drive_alignment_scale);
    }

    const bool feedback_fresh = feedbackIsFresh(now);
    const bool output_enabled =
      hardware_enabled_ && command_fresh && feedback_fresh && !calibration_mode_;
    std::array<ModuleCommand, kModuleCount> commands{};
    for (std::size_t index = 0; index < modules_.size(); ++index) {
      commands[index] = modules_[index]->calculateCommand(
        dt_seconds, output_enabled, drive_alignment_scale);
    }

    if (can_) {
      try {
        sendCommands(commands);
      } catch (const std::exception & error) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 1000, "CAN transmit failed: %s", error.what());
      }
    }

    if (hardware_enabled_ && output_enabled != output_was_enabled_) {
      if (output_enabled) {
        RCLCPP_INFO(get_logger(), "Motor output enabled");
      } else {
        RCLCPP_WARN(
          get_logger(), "Motor output inhibited: cmd=%s feedback=%s calibration=%s",
          command_fresh ? "fresh" : "stale", feedback_fresh ? "fresh" : "stale/faulted",
          calibration_mode_ ? "on" : "off");
      }
      output_was_enabled_ = output_enabled;
    }
    if (calibration_mode_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Calibration (zero-output) angles [rad]: FL %.4f FR %.4f RL %.4f RR %.4f",
        modules_[0]->measuredState().angle, modules_[1]->measuredState().angle,
        modules_[2]->measuredState().angle, modules_[3]->measuredState().angle);
    }

    integrateOdometry(dt_seconds, feedback_fresh);
  }

  void sendCommands(const std::array<ModuleCommand, kModuleCount> & commands)
  {
    if (!can_) {
      return;
    }
    std::map<std::uint32_t, std::array<std::int16_t, 4>> drive_groups;
    std::map<std::uint32_t, std::array<std::int16_t, 4>> turn_groups;
    for (std::size_t index = 0; index < module_configs_.size(); ++index) {
      const auto & config = module_configs_[index];
      const auto drive_can_id = commandCanId(MotorModel::kC620, config.drive_id);
      const auto turn_can_id = commandCanId(MotorModel::kGm6020, config.turn_id);
      drive_groups[drive_can_id][commandSlot(config.drive_id)] = commands[index].drive_current;
      turn_groups[turn_can_id][commandSlot(config.turn_id)] = commands[index].turn_voltage;
    }
    for (const auto & [can_id, values] : drive_groups) {
      can_->send(makeCommandFrame(MotorModel::kC620, can_id, values));
    }
    for (const auto & [can_id, values] : turn_groups) {
      can_->send(makeCommandFrame(MotorModel::kGm6020, can_id, values));
    }
  }

  void integrateOdometry(const double dt_seconds, const bool feedback_fresh)
  {
    ModuleStates measured_states{};
    for (std::size_t index = 0; index < modules_.size(); ++index) {
      measured_states[index] = modules_[index]->measuredState();
      if (!feedback_fresh) {
        measured_states[index].speed = 0.0;
      }
    }
    measured_chassis_velocity_ = kinematics_.toChassisVelocity(measured_states);

    const double heading_midpoint = heading_ + measured_chassis_velocity_.wz * dt_seconds * 0.5;
    position_x_ += (
      measured_chassis_velocity_.vx * std::cos(heading_midpoint) -
      measured_chassis_velocity_.vy * std::sin(heading_midpoint)) * dt_seconds;
    position_y_ += (
      measured_chassis_velocity_.vx * std::sin(heading_midpoint) +
      measured_chassis_velocity_.vy * std::cos(heading_midpoint)) * dt_seconds;
    heading_ = normalizeAngle(heading_ + measured_chassis_velocity_.wz * dt_seconds);
  }

  void publishOdometry()
  {
    const auto stamp = now();
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = odom_frame_;
    odometry.child_frame_id = base_frame_;
    odometry.pose.pose.position.x = position_x_;
    odometry.pose.pose.position.y = position_y_;
    odometry.pose.pose.orientation.z = std::sin(heading_ * 0.5);
    odometry.pose.pose.orientation.w = std::cos(heading_ * 0.5);
    odometry.twist.twist.linear.x = measured_chassis_velocity_.vx;
    odometry.twist.twist.linear.y = measured_chassis_velocity_.vy;
    odometry.twist.twist.angular.z = measured_chassis_velocity_.wz;
    odometry.pose.covariance[0] = 0.02;
    odometry.pose.covariance[7] = 0.02;
    odometry.pose.covariance[35] = 0.05;
    odometry.twist.covariance[0] = 0.03;
    odometry.twist.covariance[7] = 0.03;
    odometry.twist.covariance[35] = 0.08;
    odom_publisher_->publish(odometry);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odometry.header;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = position_x_;
      transform.transform.translation.y = position_y_;
      transform.transform.rotation = odometry.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
  }

  SwerveKinematics kinematics_;
  std::vector<ModuleConfig> module_configs_;
  std::vector<std::unique_ptr<SwerveModule>> modules_;
  PidGains drive_gains_;
  PidGains turn_gains_;

  double wheel_base_{0.307};
  double track_width_{0.307};
  double wheel_radius_{0.058};
  double drive_gear_ratio_{19.0};
  double max_wheel_speed_{3.0};
  double stop_speed_threshold_{0.01};
  double alignment_full_speed_angle_deg_{3.0};
  double alignment_stop_angle_deg_{15.0};
  double control_frequency_{200.0};
  double odom_frequency_{50.0};
  double cmd_vel_timeout_{0.25};
  double feedback_timeout_{0.10};
  double simulation_time_constant_{0.08};
  int max_motor_temperature_{100};
  bool hardware_enabled_{false};
  bool simulation_mode_{true};
  bool calibration_mode_{false};
  bool publish_tf_{true};
  bool command_received_{false};
  bool output_was_enabled_{false};
  std::string can_interface_{"can0"};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};

  ChassisVelocity latest_command_{};
  ChassisVelocity measured_chassis_velocity_{};
  SteadyClock::time_point last_command_time_{};
  SteadyClock::time_point last_control_time_{};
  std::array<SteadyClock::time_point, kModuleCount> last_drive_feedback_{};
  std::array<SteadyClock::time_point, kModuleCount> last_turn_feedback_{};
  std::array<bool, kModuleCount> drive_fault_{};
  std::array<bool, kModuleCount> turn_fault_{};
  double position_x_{0.0};
  double position_y_{0.0};
  double heading_{0.0};

  std::unique_ptr<SocketCan> can_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr odom_timer_;
};

}  // namespace swerve_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<swerve_controller::SwerveControllerNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("swerve_controller"), "Fatal error: %s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
