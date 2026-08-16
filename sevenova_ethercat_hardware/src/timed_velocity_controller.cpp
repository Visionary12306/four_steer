#include "sevenova_ethercat_hardware/timed_velocity_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include "pluginlib/class_list_macros.hpp"

namespace sevenova_ethercat_hardware
{

bool velocityCommandIsUsable(
  const std::vector<double> & values, std::size_t expected_size,
  double age_seconds, double timeout_seconds)
{
  return values.size() == expected_size && std::isfinite(age_seconds) && age_seconds >= 0.0 &&
         std::isfinite(timeout_seconds) && timeout_seconds > 0.0 &&
         age_seconds <= timeout_seconds &&
         std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);});
}

void TimedJointGroupVelocityController::declare_parameters()
{
  forward_command_controller::ForwardCommandController::declare_parameters();
  auto_declare<double>("command_timeout", command_timeout_seconds_);
}

controller_interface::CallbackReturn TimedJointGroupVelocityController::read_parameters()
{
  const auto result = forward_command_controller::ForwardCommandController::read_parameters();
  if (result != controller_interface::CallbackReturn::SUCCESS) {
    return result;
  }

  command_timeout_seconds_ = get_node()->get_parameter("command_timeout").as_double();
  if (!std::isfinite(command_timeout_seconds_) || command_timeout_seconds_ <= 0.0) {
    RCLCPP_ERROR(get_node()->get_logger(), "command_timeout must be finite and greater than zero");
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn TimedJointGroupVelocityController::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{
  const auto result =
    forward_command_controller::ForwardCommandController::on_activate(previous_state);
  last_command_.reset();
  last_command_time_.reset();
  safety_stop_active_ = true;
  if (result == controller_interface::CallbackReturn::SUCCESS) {
    writeZeroCommand();
  }
  return result;
}

controller_interface::CallbackReturn TimedJointGroupVelocityController::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  writeZeroCommand();
  last_command_.reset();
  last_command_time_.reset();
  safety_stop_active_ = true;
  return forward_command_controller::ForwardCommandController::on_deactivate(previous_state);
}

controller_interface::return_type TimedJointGroupVelocityController::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  const auto command_buffer = rt_command_ptr_.readFromRT();
  const auto command = command_buffer == nullptr ? nullptr : *command_buffer;
  if (command && command != last_command_) {
    last_command_ = command;
    last_command_time_ = time;
  }

  const double age_seconds = last_command_time_.has_value() ?
    (time - last_command_time_.value()).seconds() :
    std::numeric_limits<double>::infinity();
  const bool usable = last_command_ && velocityCommandIsUsable(
    last_command_->data, command_interfaces_.size(), age_seconds, command_timeout_seconds_);

  if (!usable) {
    writeZeroCommand();
    if (!safety_stop_active_) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Drive command missing, invalid, or older than %.3f s; commanding zero velocity",
        command_timeout_seconds_);
    }
    safety_stop_active_ = true;
    return controller_interface::return_type::OK;
  }

  for (std::size_t index = 0; index < command_interfaces_.size(); ++index) {
    command_interfaces_[index].set_value(last_command_->data[index]);
  }
  safety_stop_active_ = false;
  return controller_interface::return_type::OK;
}

void TimedJointGroupVelocityController::writeZeroCommand()
{
  for (auto & command_interface : command_interfaces_) {
    command_interface.set_value(0.0);
  }
}

}  // namespace sevenova_ethercat_hardware

PLUGINLIB_EXPORT_CLASS(
  sevenova_ethercat_hardware::TimedJointGroupVelocityController,
  controller_interface::ControllerInterface)
