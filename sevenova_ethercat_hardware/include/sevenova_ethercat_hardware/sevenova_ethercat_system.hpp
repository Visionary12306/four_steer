#ifndef SEVENOVA_ETHERCAT_HARDWARE__SEVENOVA_ETHERCAT_SYSTEM_HPP_
#define SEVENOVA_ETHERCAT_HARDWARE__SEVENOVA_ETHERCAT_SYSTEM_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sevenova_ethercat_hardware/axis.hpp"
#include "sevenova_ethercat_hardware/ethercat_master.hpp"

namespace sevenova_ethercat_hardware
{

class SevenovaEthercatSystem : public hardware_interface::SystemInterface
{
public:
  using MasterFactory = std::function<std::unique_ptr<EthercatMaster>()>;

  SevenovaEthercatSystem();
  explicit SevenovaEthercatSystem(MasterFactory master_factory);

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class ActivationPhase
  {
    kWaitingForBus,
    kWaitingForDisabled,
    kEngagingBrakes,
    kReleasingBrakes,
    kBrakeReleaseSettling,
    kEnablingAxes,
    kEnableSettling,
    kRunning,
    kDisarmed,
    kFaultDisabling,
    kFaultEngagingBrakes,
    kFaulted,
  };

  struct JointStorage
  {
    double command{std::numeric_limits<double>::quiet_NaN()};
    double position{0.0};
    double velocity{0.0};
    double acceleration{0.0};
    double last_velocity{0.0};
    double limited_command_velocity{0.0};
    double steering_hold_position{0.0};
    std::int32_t last_raw_position{0};
    std::int64_t unwrapped_position{0};
    bool feedback_initialized{false};
    bool steering_hold_initialized{false};
  };

  bool parseConfiguration(std::string & error);
  bool validateInterfaces(std::string & error) const;
  void fillDisabledCommands();
  void updateActivationState();
  void transitionTo(ActivationPhase phase);
  bool phaseTimedOut(std::uint32_t timeout_ms) const;
  bool startBrakeRequests(bool release);
  RequestState combinedBrakeRequestState() const;
  bool allAxesOperationEnabled() const;
  bool anyAxisFaulted() const;
  void latchFault(const std::string & reason);
  bool controlledShutdown(std::string & error);
  bool updateJointFeedback(double period_seconds);
  void latchSteeringHoldPositions();
  void updateRunningCommands(double period_seconds);

  rclcpp::Logger logger_{rclcpp::get_logger("SevenovaEthercatSystem")};
  MasterConfiguration master_config_;
  std::vector<AxisConfig> axes_;
  std::vector<JointStorage> joints_;
  std::vector<AxisCommand> axis_commands_;
  std::vector<AxisFeedback> axis_feedback_;
  BusState bus_state_;
  std::unique_ptr<EthercatMaster> master_;
  MasterFactory master_factory_;

  ActivationPhase phase_{ActivationPhase::kDisarmed};
  std::chrono::steady_clock::time_point phase_started_at_{};
  bool allow_motion_{false};
  bool calibration_verified_{false};
  bool bus_was_complete_{false};
  bool brake_requests_started_{false};
  bool fault_latched_{false};
  std::string fault_reason_;
  std::uint16_t maximum_torque_per_mille_{0};
  std::uint32_t brake_release_delay_ms_{0};
  std::uint32_t brake_engage_delay_ms_{0};
  std::uint32_t enable_settle_ms_{500};
  std::uint32_t bus_wait_timeout_ms_{60000};
  std::uint32_t disable_timeout_ms_{2000};
  std::uint32_t brake_request_timeout_ms_{2000};
  std::uint32_t enable_timeout_ms_{5000};
};

}  // namespace sevenova_ethercat_hardware

#endif  // SEVENOVA_ETHERCAT_HARDWARE__SEVENOVA_ETHERCAT_SYSTEM_HPP_
