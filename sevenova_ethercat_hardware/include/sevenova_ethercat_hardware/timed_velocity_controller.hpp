#ifndef SEVENOVA_ETHERCAT_HARDWARE__TIMED_VELOCITY_CONTROLLER_HPP_
#define SEVENOVA_ETHERCAT_HARDWARE__TIMED_VELOCITY_CONTROLLER_HPP_

#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "forward_command_controller/forward_command_controller.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace sevenova_ethercat_hardware
{

bool velocityCommandIsUsable(
  const std::vector<double> & values, std::size_t expected_size,
  double age_seconds, double timeout_seconds);

class TimedJointGroupVelocityController
  : public forward_command_controller::ForwardCommandController
{
public:
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  void declare_parameters() override;
  controller_interface::CallbackReturn read_parameters() override;

private:
  void writeZeroCommand();

  double command_timeout_seconds_{0.20};
  std::shared_ptr<forward_command_controller::CmdType> last_command_;
  std::optional<rclcpp::Time> last_command_time_;
  bool safety_stop_active_{true};
};

}  // namespace sevenova_ethercat_hardware

#endif  // SEVENOVA_ETHERCAT_HARDWARE__TIMED_VELOCITY_CONTROLLER_HPP_
