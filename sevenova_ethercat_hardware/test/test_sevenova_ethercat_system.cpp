#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sevenova_ethercat_hardware/cia402.hpp"
#include "sevenova_ethercat_hardware/ethercat_master.hpp"
#include "sevenova_ethercat_hardware/sevenova_ethercat_system.hpp"

namespace sevenova_ethercat_hardware
{
namespace
{

struct FakeMasterState
{
  MasterConfiguration configuration;
  BusState bus;
  std::vector<AxisFeedback> feedback;
  std::vector<AxisCommand> last_commands;
  std::array<RequestState, 8> brake_states{};
  std::vector<std::pair<std::uint16_t, bool>> brake_requests;
  std::size_t incomplete_reads_remaining{0};
  std::size_t incomplete_reads_after_brake_close_remaining{0};
  bool activated{false};
};

class FakeMaster final : public EthercatMaster
{
public:
  explicit FakeMaster(std::shared_ptr<FakeMasterState> state)
  : state_(std::move(state)) {}

  bool configure(
    const MasterConfiguration & configuration, const std::vector<AxisConfig> & axes,
    std::string & error) override
  {
    state_->configuration = configuration;
    state_->feedback.resize(axes.size());
    state_->last_commands.resize(axes.size());
    for (std::size_t index = 0; index < axes.size(); ++index) {
      state_->feedback[index].status_word = 0x0040;
      state_->feedback[index].operation_mode_display = axes[index].operation_mode;
      state_->brake_states[index] = RequestState::kIdle;
    }
    error.clear();
    return true;
  }

  bool activate(std::string & error) override
  {
    state_->activated = true;
    error.clear();
    return true;
  }

  void deactivate() override {state_->activated = false;}

  bool read(
    std::vector<AxisFeedback> & feedback, BusState & bus_state,
    std::string & error) override
  {
    feedback = state_->feedback;
    bus_state = state_->bus;
    if (state_->incomplete_reads_remaining > 0U) {
      --state_->incomplete_reads_remaining;
      bus_state.domain_working_counter_complete = false;
    } else if (state_->brake_requests.size() >= 16U &&
      state_->incomplete_reads_after_brake_close_remaining > 0U)
    {
      --state_->incomplete_reads_after_brake_close_remaining;
      bus_state.domain_working_counter_complete = false;
    }
    error.clear();
    return true;
  }

  bool write(const std::vector<AxisCommand> & commands, std::string & error) override
  {
    state_->last_commands = commands;
    error.clear();
    return true;
  }

  bool requestBrake(
    std::uint16_t slave_position, bool release, std::string & error) override
  {
    state_->brake_requests.emplace_back(slave_position, release);
    state_->brake_states.at(slave_position) = RequestState::kSuccess;
    error.clear();
    return true;
  }

  RequestState brakeRequestState(std::uint16_t slave_position) const override
  {
    return state_->brake_states.at(slave_position);
  }

private:
  std::shared_ptr<FakeMasterState> state_;
};

hardware_interface::InterfaceInfo interface(const std::string & name)
{
  hardware_interface::InterfaceInfo value;
  value.name = name;
  return value;
}

hardware_interface::HardwareInfo hardwareInfo(bool allow_motion = false)
{
  constexpr std::array<const char *, 8> joint_names = {
    "joint_chassis_to_steering_left_front",
    "joint_steering_to_wheel_left_front",
    "joint_chassis_to_steering_right_front",
    "joint_steering_to_wheel_right_front",
    "joint_chassis_to_steering_left_rear",
    "joint_steering_to_wheel_left_rear",
    "joint_chassis_to_steering_right_rear",
    "joint_steering_to_wheel_right_rear",
  };

  hardware_interface::HardwareInfo info;
  info.name = "SevenovaJointControl";
  info.type = "system";
  info.hardware_class_type = "sevenova_ethercat_hardware/SevenovaEthercatSystem";
  info.hardware_parameters = {
    {"allow_motion", allow_motion ? "true" : "false"},
    {"calibration_verified", allow_motion ? "true" : "false"},
    {"maximum_torque_per_mille", allow_motion ? "100" : "0"},
    {"brake_release_delay_ms", allow_motion ? "1" : "0"},
    {"brake_engage_delay_ms", allow_motion ? "1" : "0"},
    {"bus_wait_timeout_ms", "100"},
    {"disable_timeout_ms", "100"},
    {"brake_request_timeout_ms", "100"},
    {"enable_timeout_ms", "100"},
  };

  for (std::size_t index = 0; index < joint_names.size(); ++index) {
    hardware_interface::ComponentInfo joint;
    joint.name = joint_names[index];
    joint.type = "joint";
    const bool steering = joint.name.find("chassis_to_steering") != std::string::npos;
    joint.command_interfaces.push_back(interface(
      steering ? hardware_interface::HW_IF_POSITION : hardware_interface::HW_IF_VELOCITY));
    joint.state_interfaces = {
      interface(hardware_interface::HW_IF_POSITION),
      interface(hardware_interface::HW_IF_VELOCITY),
      interface(hardware_interface::HW_IF_ACCELERATION),
    };
    joint.parameters = {
      {"slave_position", std::to_string(index)},
      {"direction", "1"},
      {"zero_offset_counts", "0"},
      {"counts_per_revolution", "524288"},
      {"calibrated", allow_motion ? "true" : "false"},
      {"maximum_velocity", steering ? "0.5235987755982988" : "2.6179938779914944"},
      {"maximum_acceleration", steering ? "1.0" : "25.0"},
    };
    info.joints.push_back(joint);
  }
  return info;
}

std::unique_ptr<SevenovaEthercatSystem> makeSystem(
  const std::shared_ptr<FakeMasterState> & state)
{
  return std::make_unique<SevenovaEthercatSystem>(
    [state]() {return std::make_unique<FakeMaster>(state);});
}

void setCompleteBus(FakeMasterState & state)
{
  state.bus.link_up = true;
  state.bus.all_slaves_responding = true;
  state.bus.domain_working_counter_complete = true;
  state.bus.dc_sync_valid = true;
  state.bus.responding_slave_count = 8;
  state.bus.dc_max_sync_difference_ns = 0;
  state.bus.al_states = 0x08;
}

TEST(SevenovaEthercatSystem, DisarmedStartupExplicitlyClosesEveryBrake)
{
  auto state = std::make_shared<FakeMasterState>();
  setCompleteBus(*state);
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(hardwareInfo()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);

  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  for (int iteration = 0; iteration < 3; ++iteration) {
    ASSERT_EQ(
      system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
      hardware_interface::return_type::OK);
  }

  ASSERT_EQ(state->brake_requests.size(), 8U);
  for (const auto & request : state->brake_requests) {
    EXPECT_FALSE(request.second);
  }
  for (const auto & command : state->last_commands) {
    EXPECT_EQ(command.control_word, kControlwordDisableVoltage);
    EXPECT_EQ(command.maximum_torque, 0U);
  }
}

TEST(SevenovaEthercatSystem, ActivationInitializesCommandsToSafeHoldState)
{
  auto state = std::make_shared<FakeMasterState>();
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(hardwareInfo()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);

  auto command_interfaces = system->export_command_interfaces();
  for (auto & command_interface : command_interfaces) {
    command_interface.set_value(1.0);
  }

  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  for (const auto & command_interface : command_interfaces) {
    EXPECT_FALSE(std::isfinite(command_interface.get_value()));
  }
}

TEST(SevenovaEthercatSystem, DefaultsToSlave0AsDcReferenceClock)
{
  auto state = std::make_shared<FakeMasterState>();
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(hardwareInfo()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(state->configuration.dc_reference_slave_position, 0U);
}

TEST(SevenovaEthercatSystem, RejectsDcReferenceOutsideApprovedTopology)
{
  auto state = std::make_shared<FakeMasterState>();
  auto info = hardwareInfo();
  info.hardware_parameters["dc_reference_slave_position"] = "8";
  auto system = makeSystem(state);
  EXPECT_EQ(system->on_init(info), hardware_interface::CallbackReturn::ERROR);
}

TEST(SevenovaEthercatSystem, ArmedStartupRequiresEveryAxisCalibrationFlag)
{
  auto state = std::make_shared<FakeMasterState>();
  auto info = hardwareInfo(true);
  info.joints.front().parameters["calibrated"] = "false";
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::ERROR);
  EXPECT_FALSE(state->activated);
}

TEST(SevenovaEthercatSystem, ArmedStartupWaitsForDcSynchronyBeforeReleasingBrakes)
{
  auto state = std::make_shared<FakeMasterState>();
  setCompleteBus(*state);
  state->bus.dc_sync_valid = true;
  state->bus.dc_max_sync_difference_ns = 20000001;
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(hardwareInfo(true)), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);

  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  ASSERT_EQ(
    system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);

  EXPECT_TRUE(state->brake_requests.empty());
  for (const auto & command : state->last_commands) {
    EXPECT_EQ(command.control_word, kControlwordDisableVoltage);
  }
}

TEST(SevenovaEthercatSystem, ArmedStartupAcceptsDcSynchronyAtTwentyMilliseconds)
{
  auto state = std::make_shared<FakeMasterState>();
  setCompleteBus(*state);
  state->bus.dc_max_sync_difference_ns = 20000000;
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(hardwareInfo(true)), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);

  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  for (int iteration = 0; iteration < 3; ++iteration) {
    ASSERT_EQ(
      system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
      hardware_interface::return_type::OK);
  }

  ASSERT_EQ(state->brake_requests.size(), 8U);
  for (const auto & request : state->brake_requests) {
    EXPECT_TRUE(request.second);
  }
}

TEST(SevenovaEthercatSystem, NoSteeringControllerHoldsPostBrakeReleasePosition)
{
  auto state = std::make_shared<FakeMasterState>();
  setCompleteBus(*state);
  auto info = hardwareInfo(true);
  info.hardware_parameters["enable_settle_ms"] = "1";
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);

  for (std::size_t index = 0; index < state->feedback.size(); index += 2U) {
    state->feedback[index].actual_position = 10000 + static_cast<std::int32_t>(index * 1000U);
  }
  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  for (int iteration = 0; iteration < 3; ++iteration) {
    ASSERT_EQ(
      system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
      hardware_interface::return_type::OK);
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  for (std::size_t index = 0; index < state->feedback.size(); index += 2U) {
    state->feedback[index].actual_position += 100;
  }
  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  ASSERT_EQ(
    system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);

  std::array<std::int32_t, 4> held_positions{};
  for (std::size_t module = 0; module < held_positions.size(); ++module) {
    const auto index = module * 2U;
    held_positions[module] = state->feedback[index].actual_position;
    EXPECT_EQ(state->last_commands[index].target_position, held_positions[module]);
  }
  for (auto & feedback : state->feedback) {
    feedback.status_word = 0x0027;
  }
  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  ASSERT_EQ(
    system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  ASSERT_EQ(
    system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);

  for (std::size_t module = 0; module < held_positions.size(); ++module) {
    const auto index = module * 2U;
    state->feedback[index].actual_position = held_positions[module] + 500;
  }
  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  ASSERT_EQ(
    system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);

  for (std::size_t module = 0; module < held_positions.size(); ++module) {
    const auto index = module * 2U;
    EXPECT_LT(
      state->last_commands[index].target_position, state->feedback[index].actual_position);
    EXPECT_GE(state->last_commands[index].target_position, held_positions[module]);
  }
}

TEST(SevenovaEthercatSystem, DisarmedStartupCanCloseBrakesWithoutDcSynchrony)
{
  auto state = std::make_shared<FakeMasterState>();
  setCompleteBus(*state);
  state->bus.dc_sync_valid = false;
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(hardwareInfo()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);

  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  for (int iteration = 0; iteration < 3; ++iteration) {
    ASSERT_EQ(
      system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
      hardware_interface::return_type::OK);
  }

  ASSERT_EQ(state->brake_requests.size(), 8U);
  for (const auto & request : state->brake_requests) {
    EXPECT_FALSE(request.second);
  }
}

TEST(SevenovaEthercatSystem, ShutdownRetriesOneTransientIncompleteWorkingCounter)
{
  auto state = std::make_shared<FakeMasterState>();
  setCompleteBus(*state);
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(hardwareInfo()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);

  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  for (int iteration = 0; iteration < 3; ++iteration) {
    ASSERT_EQ(
      system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
      hardware_interface::return_type::OK);
  }
  ASSERT_EQ(state->brake_requests.size(), 8U);

  state->incomplete_reads_remaining = 1U;
  EXPECT_EQ(
    system->on_deactivate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_FALSE(state->activated);
  ASSERT_EQ(state->brake_requests.size(), 16U);
  for (std::size_t index = 8; index < state->brake_requests.size(); ++index) {
    EXPECT_FALSE(state->brake_requests[index].second);
  }
}

TEST(SevenovaEthercatSystem, ShutdownRetriesIncompleteWorkingCounterDuringBrakeSettle)
{
  auto state = std::make_shared<FakeMasterState>();
  setCompleteBus(*state);
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(hardwareInfo(true)), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);

  ASSERT_EQ(
    system->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  for (int iteration = 0; iteration < 3; ++iteration) {
    ASSERT_EQ(
      system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
      hardware_interface::return_type::OK);
  }
  ASSERT_EQ(state->brake_requests.size(), 8U);

  state->incomplete_reads_after_brake_close_remaining = 1U;
  EXPECT_EQ(
    system->on_deactivate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_FALSE(state->activated);
  ASSERT_EQ(state->brake_requests.size(), 16U);
  for (std::size_t index = 8; index < state->brake_requests.size(); ++index) {
    EXPECT_FALSE(state->brake_requests[index].second);
  }
}

TEST(SevenovaEthercatSystem, RejectsTorqueOutsidePerMilleRange)
{
  auto state = std::make_shared<FakeMasterState>();
  auto info = hardwareInfo(true);
  info.hardware_parameters["maximum_torque_per_mille"] = "1001";
  auto system = makeSystem(state);
  EXPECT_EQ(system->on_init(info), hardware_interface::CallbackReturn::ERROR);
}

TEST(SevenovaEthercatSystem, BusWaitTimeoutKeepsDisableVoltageCommand)
{
  auto state = std::make_shared<FakeMasterState>();
  auto info = hardwareInfo();
  info.hardware_parameters["bus_wait_timeout_ms"] = "1";
  auto system = makeSystem(state);
  const rclcpp_lifecycle::State lifecycle_state;
  ASSERT_EQ(system->on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_configure(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system->on_activate(lifecycle_state), hardware_interface::CallbackReturn::SUCCESS);
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  ASSERT_EQ(
    system->write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.020)),
    hardware_interface::return_type::OK);
  for (const auto & command : state->last_commands) {
    EXPECT_EQ(command.control_word, kControlwordDisableVoltage);
  }
}

}  // namespace
}  // namespace sevenova_ethercat_hardware
