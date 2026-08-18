#include "sevenova_ethercat_hardware/sevenova_ethercat_system.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sevenova_ethercat_hardware/cia402.hpp"

namespace sevenova_ethercat_hardware
{
namespace
{

using CallbackReturn = hardware_interface::CallbackReturn;
using HardwareInfo = hardware_interface::HardwareInfo;

constexpr std::array<const char *, 8> kExpectedJoints = {
  "joint_chassis_to_steering_left_front",
  "joint_steering_to_wheel_left_front",
  "joint_chassis_to_steering_right_front",
  "joint_steering_to_wheel_right_front",
  "joint_chassis_to_steering_left_rear",
  "joint_steering_to_wheel_left_rear",
  "joint_chassis_to_steering_right_rear",
  "joint_steering_to_wheel_right_rear",
};

constexpr std::uint16_t kMaximumTorquePerMilleLimit = 1000U;
constexpr std::uint32_t kMaximumBrakeDelayMs = 10000U;
constexpr std::uint32_t kMaximumPhaseTimeoutMs = 30000U;
constexpr std::uint32_t kMaximumBusWaitTimeoutMs = 60000U;
constexpr std::uint32_t kMaximumDcSyncDifferenceNs = 20000000U;

bool parseBool(const std::string & value)
{
  std::string normalized = value;
  std::transform(
    normalized.begin(), normalized.end(), normalized.begin(),
    [](unsigned char character) {return static_cast<char>(std::tolower(character));});
  return normalized == "true" || normalized == "1" || normalized == "yes";
}

template<typename T>
T parseUnsigned(const std::string & value, const std::string & name)
{
  const auto parsed = std::stoull(value, nullptr, 0);
  if (parsed > static_cast<unsigned long long>(std::numeric_limits<T>::max())) {
    throw std::out_of_range(name + " is out of range");
  }
  return static_cast<T>(parsed);
}

std::string hardwareParameter(
  const HardwareInfo & info, const std::string & name, const std::string & default_value)
{
  const auto found = info.hardware_parameters.find(name);
  return found == info.hardware_parameters.end() ? default_value : found->second;
}

std::string jointParameter(
  const hardware_interface::ComponentInfo & joint, const std::string & name,
  const std::string & default_value)
{
  const auto found = joint.parameters.find(name);
  return found == joint.parameters.end() ? default_value : found->second;
}

bool busOperational(const BusState & state)
{
  return state.link_up && state.all_slaves_responding &&
         state.domain_working_counter_complete && state.al_states == 0x08U;
}

bool dcSynchronized(const BusState & state)
{
  return state.dc_sync_valid &&
         state.dc_max_sync_difference_ns <= kMaximumDcSyncDifferenceNs;
}

}  // namespace

SevenovaEthercatSystem::SevenovaEthercatSystem()
: SevenovaEthercatSystem([]() {return makeEthercatMaster();})
{
}

SevenovaEthercatSystem::SevenovaEthercatSystem(MasterFactory master_factory)
: master_factory_(std::move(master_factory))
{
}

CallbackReturn SevenovaEthercatSystem::on_init(const HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  std::string error;
  if (!validateInterfaces(error) || !parseConfiguration(error)) {
    RCLCPP_ERROR(logger_, "Invalid Sevenova EtherCAT configuration: %s", error.c_str());
    return CallbackReturn::ERROR;
  }

  joints_.resize(axes_.size());
  axis_commands_.resize(axes_.size());
  axis_feedback_.resize(axes_.size());
  RCLCPP_INFO(
    logger_, "Initialized %zu ZeroErr axes at 50 Hz; allow_motion=%s", axes_.size(),
    allow_motion_ ? "true" : "false");
  return CallbackReturn::SUCCESS;
}

CallbackReturn SevenovaEthercatSystem::on_configure(const rclcpp_lifecycle::State &)
{
  master_ = master_factory_ ? master_factory_() : makeEthercatMaster();
  std::string error;
  if (!master_->configure(master_config_, axes_, error)) {
    RCLCPP_ERROR(logger_, "EtherCAT master configuration failed: %s", error.c_str());
    master_.reset();
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    logger_, "IgH master configured for eight ZeroErr slaves; DC reference slave position=%u",
    master_config_.dc_reference_slave_position);
  return CallbackReturn::SUCCESS;
}

CallbackReturn SevenovaEthercatSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!master_) {
    RCLCPP_ERROR(logger_, "EtherCAT master is not configured");
    return CallbackReturn::ERROR;
  }
  if (allow_motion_) {
    if (!calibration_verified_) {
      RCLCPP_ERROR(logger_, "Motion is blocked until calibration_verified=true");
      return CallbackReturn::ERROR;
    }
    if (maximum_torque_per_mille_ == 0U) {
      RCLCPP_ERROR(logger_, "Motion is blocked until maximum_torque_per_mille is commissioned");
      return CallbackReturn::ERROR;
    }
    if (brake_release_delay_ms_ == 0U || brake_engage_delay_ms_ == 0U) {
      RCLCPP_ERROR(logger_, "Motion is blocked until both brake delays are commissioned");
      return CallbackReturn::ERROR;
    }
    if (std::any_of(axes_.begin(), axes_.end(), [](const AxisConfig & axis) {
        return !axis.calibrated;
      }))
    {
      RCLCPP_ERROR(logger_, "Motion is blocked until every axis has calibrated=true");
      return CallbackReturn::ERROR;
    }
  }

  std::string error;
  if (!master_->activate(error)) {
    RCLCPP_ERROR(logger_, "EtherCAT master activation failed: %s", error.c_str());
    return CallbackReturn::ERROR;
  }

  for (auto & joint : joints_) {
    joint = JointStorage{};
  }
  bus_state_ = BusState{};
  bus_was_complete_ = false;
  brake_requests_started_ = false;
  fault_latched_ = false;
  fault_reason_.clear();
  transitionTo(ActivationPhase::kWaitingForBus);

  if (!allow_motion_) {
    RCLCPP_WARN(
      logger_, "EtherCAT is active in DISARMED mode. Axes remain Disable Voltage and brakes are "
      "explicitly commanded closed");
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn SevenovaEthercatSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (!master_) {
    return CallbackReturn::SUCCESS;
  }

  std::string shutdown_error;
  if (!controlledShutdown(shutdown_error)) {
    RCLCPP_ERROR(
      logger_, "Controlled shutdown could not verify all brakes closed: %s. Physical safety "
      "remains the responsibility of the independent safety circuit", shutdown_error.c_str());
  }
  master_->deactivate();
  phase_ = ActivationPhase::kDisarmed;
  RCLCPP_INFO(logger_, "EtherCAT master deactivated");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
SevenovaEthercatSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const auto & joint = info_.joints[index];
    for (const auto & interface : joint.state_interfaces) {
      if (interface.name == hardware_interface::HW_IF_POSITION) {
        interfaces.emplace_back(joint.name, interface.name, &joints_[index].position);
      } else if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        interfaces.emplace_back(joint.name, interface.name, &joints_[index].velocity);
      } else if (interface.name == hardware_interface::HW_IF_ACCELERATION) {
        interfaces.emplace_back(joint.name, interface.name, &joints_[index].acceleration);
      }
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
SevenovaEthercatSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const auto & joint = info_.joints[index];
    for (const auto & interface : joint.command_interfaces) {
      interfaces.emplace_back(joint.name, interface.name, &joints_[index].command);
    }
  }
  return interfaces;
}

hardware_interface::return_type SevenovaEthercatSystem::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (!master_) {
    return hardware_interface::return_type::ERROR;
  }

  std::string error;
  if (!master_->read(axis_feedback_, bus_state_, error)) {
    latchFault("EtherCAT receive failed: " + error);
    return hardware_interface::return_type::OK;
  }

  const bool complete = busOperational(bus_state_);
  if (complete) {
    bus_was_complete_ = true;
  } else if (bus_was_complete_) {
    latchFault(
      "EtherCAT bus lost completeness: responding=" +
      std::to_string(bus_state_.responding_slave_count) + ", WC=" +
      std::to_string(bus_state_.working_counter) + ", AL=" +
      std::to_string(bus_state_.al_states));
  }

  if (complete) {
    if (!updateJointFeedback(period.seconds())) {
      return hardware_interface::return_type::OK;
    }
    if (anyAxisFaulted()) {
      latchFault("one or more CiA 402 axes entered Fault/Fault Reaction Active");
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SevenovaEthercatSystem::write(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (!master_) {
    return hardware_interface::return_type::ERROR;
  }

  fillDisabledCommands();
  updateActivationState();

  if (phase_ == ActivationPhase::kEnablingAxes ||
    phase_ == ActivationPhase::kEnableSettling)
  {
    for (std::size_t index = 0; index < axes_.size(); ++index) {
      axis_commands_[index].control_word =
        nextEnableControlword(axis_feedback_[index].status_word);
    }
  } else if (phase_ == ActivationPhase::kRunning) {
    updateRunningCommands(period.seconds());
  } else {
    for (auto & joint : joints_) {
      joint.limited_command_velocity = 0.0;
    }
  }

  std::string error;
  if (!master_->write(axis_commands_, error)) {
    latchFault("EtherCAT send failed: " + error);
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

bool SevenovaEthercatSystem::validateInterfaces(std::string & error) const
{
  if (info_.joints.size() != kExpectedJoints.size()) {
    error = "exactly eight joints are required";
    return false;
  }

  std::set<std::string> expected(kExpectedJoints.begin(), kExpectedJoints.end());
  for (const auto & joint : info_.joints) {
    if (expected.erase(joint.name) != 1U) {
      error = "unexpected or duplicate joint: " + joint.name;
      return false;
    }
    if (joint.command_interfaces.size() != 1U) {
      error = joint.name + ": exactly one command interface is required";
      return false;
    }
    const bool steering = joint.name.find("chassis_to_steering") != std::string::npos;
    const auto & command_name = joint.command_interfaces.front().name;
    if (steering && command_name != hardware_interface::HW_IF_POSITION) {
      error = joint.name + ": steering command interface must be position";
      return false;
    }
    if (!steering && command_name != hardware_interface::HW_IF_VELOCITY) {
      error = joint.name + ": drive command interface must be velocity";
      return false;
    }
    for (const auto & state : joint.state_interfaces) {
      if (state.name != hardware_interface::HW_IF_POSITION &&
        state.name != hardware_interface::HW_IF_VELOCITY &&
        state.name != hardware_interface::HW_IF_ACCELERATION)
      {
        error = joint.name + ": unsupported state interface " + state.name;
        return false;
      }
    }
  }
  return true;
}

bool SevenovaEthercatSystem::parseConfiguration(std::string & error)
{
  try {
    master_config_.master_index = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "master_index", "0"), "master_index");
    master_config_.vendor_id = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "vendor_id", "0x5A65726F"), "vendor_id");
    master_config_.product_code = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "product_code", "0x00029252"), "product_code");
    master_config_.revision = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "revision", "0x00000001"), "revision");
    master_config_.cycle_time_ns = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "cycle_time_ns", "20000000"), "cycle_time_ns");
    master_config_.sync0_shift_ns = std::stoi(
      hardwareParameter(info_, "sync0_shift_ns", "0"));
    master_config_.dc_assign_activate = parseUnsigned<std::uint16_t>(
      hardwareParameter(info_, "dc_assign_activate", "0x0300"), "dc_assign_activate");
    master_config_.dc_reference_slave_position = parseUnsigned<std::uint16_t>(
      hardwareParameter(info_, "dc_reference_slave_position", "0"),
      "dc_reference_slave_position");
    master_config_.expected_slave_count = parseUnsigned<std::size_t>(
      hardwareParameter(info_, "expected_slave_count", "8"), "expected_slave_count");
    maximum_torque_per_mille_ = parseUnsigned<std::uint16_t>(
      hardwareParameter(info_, "maximum_torque_per_mille", "0"),
      "maximum_torque_per_mille");
    brake_release_delay_ms_ = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "brake_release_delay_ms", "0"), "brake_release_delay_ms");
    brake_engage_delay_ms_ = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "brake_engage_delay_ms", "0"), "brake_engage_delay_ms");
    enable_settle_ms_ = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "enable_settle_ms", "500"), "enable_settle_ms");
    bus_wait_timeout_ms_ = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "bus_wait_timeout_ms", "60000"), "bus_wait_timeout_ms");
    disable_timeout_ms_ = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "disable_timeout_ms", "2000"), "disable_timeout_ms");
    brake_request_timeout_ms_ = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "brake_request_timeout_ms", "2000"),
      "brake_request_timeout_ms");
    enable_timeout_ms_ = parseUnsigned<std::uint32_t>(
      hardwareParameter(info_, "enable_timeout_ms", "5000"), "enable_timeout_ms");
    allow_motion_ = parseBool(hardwareParameter(info_, "allow_motion", "false"));
    calibration_verified_ = parseBool(
      hardwareParameter(info_, "calibration_verified", "false"));

    if (master_config_.vendor_id != kZeroErrVendorId ||
      master_config_.product_code != kZeroErrProductCode ||
      master_config_.revision != kZeroErrRevision)
    {
      error = "ZeroErr vendor/product/revision differs from the approved device identity";
      return false;
    }
    if (master_config_.cycle_time_ns != kControlCycleNanoseconds) {
      error = "cycle_time_ns must be 20000000 (50 Hz)";
      return false;
    }
    if (master_config_.dc_assign_activate != kDcAssignActivate) {
      error = "dc_assign_activate must be 0x0300";
      return false;
    }
    if (master_config_.expected_slave_count != 8U) {
      error = "expected_slave_count must be 8";
      return false;
    }
    if (master_config_.dc_reference_slave_position >= master_config_.expected_slave_count) {
      error = "dc_reference_slave_position must be in the range 0..7";
      return false;
    }
    if (maximum_torque_per_mille_ > kMaximumTorquePerMilleLimit) {
      error = "maximum_torque_per_mille must be in the range 0..1000";
      return false;
    }
    if (brake_release_delay_ms_ > kMaximumBrakeDelayMs ||
      brake_engage_delay_ms_ > kMaximumBrakeDelayMs)
    {
      error = "brake delays must not exceed 10000 ms";
      return false;
    }
    if (bus_wait_timeout_ms_ == 0U || bus_wait_timeout_ms_ > kMaximumBusWaitTimeoutMs) {
      error = "bus_wait_timeout_ms must be in the range 1..60000 ms";
      return false;
    }
    for (const auto timeout : {
        disable_timeout_ms_, brake_request_timeout_ms_, enable_timeout_ms_})
    {
      if (timeout == 0U || timeout > kMaximumPhaseTimeoutMs) {
        error = "activation phase timeouts must be in the range 1..30000 ms";
        return false;
      }
    }

    axes_.clear();
    axes_.reserve(info_.joints.size());
    std::set<std::uint16_t> positions;
    for (const auto & joint : info_.joints) {
      AxisConfig axis;
      axis.joint_name = joint.name;
      axis.slave_position = parseUnsigned<std::uint16_t>(
        jointParameter(joint, "slave_position", "65535"), "slave_position");
      axis.direction = static_cast<std::int8_t>(
        std::stoi(jointParameter(joint, "direction", "1")));
      axis.zero_offset_counts = std::stoi(
        jointParameter(joint, "zero_offset_counts", "0"));
      axis.counts_per_revolution = parseUnsigned<std::uint32_t>(
        jointParameter(joint, "counts_per_revolution", "524288"),
        "counts_per_revolution");
      axis.calibrated = parseBool(jointParameter(joint, "calibrated", "false"));

      const bool steering = joint.name.find("chassis_to_steering") != std::string::npos;
      axis.role = steering ? AxisRole::kSteering : AxisRole::kDrive;
      axis.operation_mode = steering ? 8 : 9;
      axis.minimum_position = steering ? -kPi : -std::numeric_limits<double>::infinity();
      axis.maximum_position = steering ? kPi : std::numeric_limits<double>::infinity();
      axis.maximum_velocity = std::stod(jointParameter(
        joint, "maximum_velocity",
        steering ? std::to_string(kSteeringMaximumVelocity) :
        std::to_string(kDriveMaximumVelocity)));
      axis.maximum_acceleration = std::stod(jointParameter(
        joint, "maximum_acceleration",
        steering ? std::to_string(kSteeringMaximumAcceleration) :
        std::to_string(kDriveMaximumAcceleration)));

      if (axis.slave_position >= kExpectedJoints.size() ||
        kExpectedJoints[axis.slave_position] != joint.name)
      {
        error = joint.name + ": slave_position does not match the approved 0..7 topology";
        return false;
      }
      if (!positions.insert(axis.slave_position).second) {
        error = "duplicate slave_position " + std::to_string(axis.slave_position);
        return false;
      }
      if (axis.maximum_velocity >
        (steering ? kSteeringMaximumVelocity : kDriveMaximumVelocity) + 1e-9)
      {
        error = joint.name + ": maximum_velocity exceeds the approved hardware limit";
        return false;
      }
      if (axis.maximum_acceleration >
        (steering ? kSteeringMaximumAcceleration : kDriveMaximumAcceleration) + 1e-9)
      {
        error = joint.name + ": maximum_acceleration exceeds the approved hardware limit";
        return false;
      }
      if (!validateAxisConfig(axis, error)) {
        return false;
      }
      axes_.push_back(axis);
    }
  } catch (const std::exception & exception) {
    error = exception.what();
    return false;
  }
  return true;
}

void SevenovaEthercatSystem::fillDisabledCommands()
{
  for (std::size_t index = 0; index < axes_.size(); ++index) {
    auto & command = axis_commands_[index];
    command = AxisCommand{};
    command.target_position =
      axes_[index].role == AxisRole::kSteering && joints_[index].steering_hold_initialized ?
      positionToCounts(axes_[index], joints_[index].steering_hold_position) :
      axis_feedback_[index].actual_position;
    command.maximum_torque = allow_motion_ && !fault_latched_ ? maximum_torque_per_mille_ : 0U;
    command.control_word = kControlwordDisableVoltage;
    command.operation_mode = axes_[index].operation_mode;
  }
}

void SevenovaEthercatSystem::updateActivationState()
{
  if (fault_latched_) {
    if (!busOperational(bus_state_)) {
      return;
    }
    if (phase_ == ActivationPhase::kFaultDisabling) {
      const bool all_disabled = std::none_of(
        axis_feedback_.begin(), axis_feedback_.end(),
        [](const AxisFeedback & feedback) {
          return isOperationEnabled(feedback.status_word);
        });
      if (all_disabled) {
        transitionTo(ActivationPhase::kFaultEngagingBrakes);
        brake_requests_started_ = false;
      } else if (phaseTimedOut(disable_timeout_ms_)) {
        transitionTo(ActivationPhase::kFaulted);
        RCLCPP_ERROR(logger_, "Timed out waiting for axes to leave Operation Enabled");
      }
      return;
    }
    if (phase_ == ActivationPhase::kFaultEngagingBrakes) {
      if (!brake_requests_started_) {
        const bool previous_request_busy = std::any_of(
          axes_.begin(), axes_.end(),
          [this](const AxisConfig & axis) {
            return master_->brakeRequestState(axis.slave_position) == RequestState::kBusy;
          });
        if (previous_request_busy || !startBrakeRequests(false)) {
          return;
        }
      }
      const auto state = combinedBrakeRequestState();
      if (state == RequestState::kSuccess) {
        transitionTo(ActivationPhase::kFaulted);
        RCLCPP_ERROR(
          logger_, "Fault shutdown completed 0x4602=0 for all reachable axes");
      } else if (state == RequestState::kError) {
        transitionTo(ActivationPhase::kFaulted);
        RCLCPP_ERROR(
          logger_, "Fault shutdown could not verify all 0x4602=0 requests");
      }
    }
    return;
  }
  if (!busOperational(bus_state_)) {
    if (phase_ == ActivationPhase::kWaitingForBus && phaseTimedOut(bus_wait_timeout_ms_)) {
      latchFault("timed out waiting for a complete EtherCAT bus");
    }
    return;
  }

  if (allow_motion_ && !dcSynchronized(bus_state_)) {
    if (phase_ == ActivationPhase::kWaitingForBus && phaseTimedOut(bus_wait_timeout_ms_)) {
      const auto detail = bus_state_.dc_sync_valid ?
        std::to_string(bus_state_.dc_max_sync_difference_ns) + " ns" : "unavailable";
      latchFault("timed out waiting for EtherCAT DC synchrony; maximum difference=" + detail);
    } else if (phase_ != ActivationPhase::kWaitingForBus) {
      const auto detail = bus_state_.dc_sync_valid ?
        std::to_string(bus_state_.dc_max_sync_difference_ns) + " ns" : "unavailable";
      latchFault("EtherCAT DC synchrony was lost; maximum difference=" + detail);
    }
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  switch (phase_) {
    case ActivationPhase::kWaitingForBus:
      transitionTo(ActivationPhase::kWaitingForDisabled);
      brake_requests_started_ = false;
      break;

    case ActivationPhase::kWaitingForDisabled:
      if (std::none_of(
          axis_feedback_.begin(), axis_feedback_.end(),
          [](const AxisFeedback & feedback) {
            return isOperationEnabled(feedback.status_word);
          }))
      {
        transitionTo(allow_motion_ ? ActivationPhase::kReleasingBrakes :
          ActivationPhase::kEngagingBrakes);
      } else if (phaseTimedOut(disable_timeout_ms_)) {
        latchFault("timed out waiting for all axes to leave Operation Enabled");
      }
      break;

    case ActivationPhase::kEngagingBrakes:
      if (!brake_requests_started_ && !startBrakeRequests(false)) {
        return;
      }
      if (combinedBrakeRequestState() == RequestState::kSuccess) {
        transitionTo(ActivationPhase::kDisarmed);
        RCLCPP_INFO(logger_, "All eight brake-close SDO requests completed; system is disarmed");
        if (!dcSynchronized(bus_state_)) {
          if (bus_state_.dc_sync_valid) {
            RCLCPP_WARN(
              logger_,
              "Disarmed PDO communication is operational, but DC maximum difference is %u ns "
              "(motion requires <= %u ns)",
              bus_state_.dc_max_sync_difference_ns, kMaximumDcSyncDifferenceNs);
          } else {
            RCLCPP_WARN(
              logger_,
              "Disarmed PDO communication is operational, but no valid DC synchrony sample is "
              "available; motion remains blocked");
          }
        }
      } else if (combinedBrakeRequestState() == RequestState::kError) {
        latchFault("one or more 0x4602 brake-close SDO requests failed");
      } else if (phaseTimedOut(brake_request_timeout_ms_)) {
        latchFault("timed out waiting for brake-close SDO requests");
      }
      break;

    case ActivationPhase::kReleasingBrakes:
      if (!brake_requests_started_ && !startBrakeRequests(true)) {
        return;
      }
      if (combinedBrakeRequestState() == RequestState::kSuccess) {
        transitionTo(ActivationPhase::kBrakeReleaseSettling);
        RCLCPP_INFO(logger_, "All eight explicit 0x4602=1 requests completed");
      } else if (combinedBrakeRequestState() == RequestState::kError) {
        latchFault("one or more 0x4602 brake-release SDO requests failed");
      } else if (phaseTimedOut(brake_request_timeout_ms_)) {
        latchFault("timed out waiting for brake-release SDO requests");
      }
      break;

    case ActivationPhase::kBrakeReleaseSettling:
      if (now - phase_started_at_ >= std::chrono::milliseconds(brake_release_delay_ms_)) {
        latchSteeringHoldPositions();
        transitionTo(ActivationPhase::kEnablingAxes);
      }
      break;

    case ActivationPhase::kEnablingAxes:
      if (anyAxisFaulted()) {
        latchFault("axis fault while enabling; automatic fault reset is intentionally disabled");
      } else if (allAxesOperationEnabled()) {
        transitionTo(ActivationPhase::kEnableSettling);
        RCLCPP_INFO(logger_, "All eight axes reached Operation Enabled; holding zero motion");
      } else if (phaseTimedOut(enable_timeout_ms_)) {
        latchFault("timed out waiting for all axes to reach Operation Enabled");
      }
      break;

    case ActivationPhase::kEnableSettling:
      if (!allAxesOperationEnabled()) {
        latchFault("an axis left Operation Enabled during the enable settling interval");
      } else if (now - phase_started_at_ >= std::chrono::milliseconds(enable_settle_ms_)) {
        transitionTo(ActivationPhase::kRunning);
        RCLCPP_INFO(logger_, "Sevenova EtherCAT hardware is armed and accepting commands");
      }
      break;

    case ActivationPhase::kRunning:
      if (!allAxesOperationEnabled()) {
        latchFault("an axis left Operation Enabled while running");
      }
      for (std::size_t index = 0; index < axes_.size(); ++index) {
        if (axis_feedback_[index].operation_mode_display != axes_[index].operation_mode) {
          latchFault("operation mode display mismatch on " + axes_[index].joint_name);
          break;
        }
      }
      break;

    case ActivationPhase::kDisarmed:
    case ActivationPhase::kFaultDisabling:
    case ActivationPhase::kFaultEngagingBrakes:
    case ActivationPhase::kFaulted:
      break;
  }
}

void SevenovaEthercatSystem::transitionTo(ActivationPhase phase)
{
  phase_ = phase;
  phase_started_at_ = std::chrono::steady_clock::now();
}

bool SevenovaEthercatSystem::phaseTimedOut(std::uint32_t timeout_ms) const
{
  return std::chrono::steady_clock::now() - phase_started_at_ >=
         std::chrono::milliseconds(timeout_ms);
}

bool SevenovaEthercatSystem::startBrakeRequests(bool release)
{
  for (const auto & axis : axes_) {
    std::string error;
    if (!master_->requestBrake(axis.slave_position, release, error)) {
      latchFault(
        "failed to queue 0x4602 SDO for " + axis.joint_name + ": " + error);
      return false;
    }
  }
  brake_requests_started_ = true;
  return true;
}

RequestState SevenovaEthercatSystem::combinedBrakeRequestState() const
{
  bool any_busy = false;
  for (const auto & axis : axes_) {
    const auto state = master_->brakeRequestState(axis.slave_position);
    if (state == RequestState::kError) {
      return RequestState::kError;
    }
    if (state == RequestState::kIdle || state == RequestState::kBusy) {
      any_busy = true;
    }
  }
  return any_busy ? RequestState::kBusy : RequestState::kSuccess;
}

bool SevenovaEthercatSystem::allAxesOperationEnabled() const
{
  return std::all_of(
    axis_feedback_.begin(), axis_feedback_.end(),
    [](const AxisFeedback & feedback) {return isOperationEnabled(feedback.status_word);});
}

bool SevenovaEthercatSystem::anyAxisFaulted() const
{
  return std::any_of(
    axis_feedback_.begin(), axis_feedback_.end(),
    [](const AxisFeedback & feedback) {
      return feedback.error_code != 0U || isFaultState(feedback.status_word);
    });
}

void SevenovaEthercatSystem::latchFault(const std::string & reason)
{
  if (fault_latched_) {
    return;
  }
  fault_latched_ = true;
  fault_reason_ = reason;
  transitionTo(ActivationPhase::kFaultDisabling);
  brake_requests_started_ = false;
  RCLCPP_ERROR(
    logger_, "Safety fault latched: %s. All reachable axes are commanded Disable Voltage; no "
    "automatic recovery will be attempted", reason.c_str());
}

bool SevenovaEthercatSystem::updateJointFeedback(double period_seconds)
{
  for (std::size_t index = 0; index < axes_.size(); ++index) {
    auto & joint = joints_[index];
    const auto & feedback = axis_feedback_[index];

    const bool feedback_was_initialized = joint.feedback_initialized;
    const double previous_position = joint.position;
    if (!joint.feedback_initialized) {
      joint.last_raw_position = feedback.actual_position;
      joint.unwrapped_position = feedback.actual_position;
      joint.feedback_initialized = true;
    } else if (axes_[index].role == AxisRole::kDrive) {
      const auto current_unsigned = static_cast<std::uint32_t>(feedback.actual_position);
      const auto previous_unsigned = static_cast<std::uint32_t>(joint.last_raw_position);
      const auto modular_delta = static_cast<std::int32_t>(current_unsigned - previous_unsigned);
      joint.unwrapped_position += modular_delta;
      joint.last_raw_position = feedback.actual_position;
    } else {
      joint.unwrapped_position = feedback.actual_position;
      joint.last_raw_position = feedback.actual_position;
    }

    const double current_position = countsToPosition(axes_[index], joint.unwrapped_position);
    const double current_velocity = countsToVelocity(axes_[index], feedback.actual_velocity);
    std::string error;
    if (!validateFeedbackMotion(
        axes_[index], previous_position, current_position, current_velocity,
        period_seconds, feedback_was_initialized, error))
    {
      latchFault(error);
      return false;
    }
    joint.position = current_position;
    joint.velocity = current_velocity;
    joint.acceleration = period_seconds > 0.0 ?
      (joint.velocity - joint.last_velocity) / period_seconds : 0.0;
    joint.last_velocity = joint.velocity;
  }
  return true;
}

void SevenovaEthercatSystem::latchSteeringHoldPositions()
{
  for (std::size_t index = 0; index < axes_.size(); ++index) {
    if (axes_[index].role != AxisRole::kSteering) {
      continue;
    }
    joints_[index].steering_hold_position = joints_[index].position;
    joints_[index].steering_hold_initialized = true;
  }
}

void SevenovaEthercatSystem::updateRunningCommands(double period_seconds)
{
  for (std::size_t index = 0; index < axes_.size(); ++index) {
    auto & command = axis_commands_[index];
    auto & joint = joints_[index];
    command.control_word = kControlwordEnableOperation;
    if (axes_[index].role == AxisRole::kSteering) {
      const double actual = joints_[index].position;
      const double desired = std::isfinite(joints_[index].command) ?
        clampPosition(axes_[index], joints_[index].command) :
        (joint.steering_hold_initialized ? joint.steering_hold_position : actual);
      const double safe_period = std::max(0.0, period_seconds);
      const double desired_velocity = safe_period > 0.0 ?
        clampVelocity(axes_[index], (desired - actual) / safe_period) : 0.0;
      joint.limited_command_velocity = limitVelocityRate(
        joint.limited_command_velocity, desired_velocity,
        axes_[index].maximum_acceleration, safe_period);
      const double requested_step = joint.limited_command_velocity * safe_period;
      const double position_error = desired - actual;
      const bool would_overshoot = requested_step * position_error >= 0.0 &&
        std::abs(requested_step) > std::abs(position_error);
      const double rate_limited = would_overshoot ? desired : actual + requested_step;
      if (would_overshoot) {
        joint.limited_command_velocity = 0.0;
      }
      if (std::isfinite(joint.command)) {
        joint.steering_hold_position = rate_limited;
        joint.steering_hold_initialized = true;
      }
      command.target_position = positionToCounts(axes_[index], rate_limited);
    } else {
      const double desired = std::isfinite(joints_[index].command) ?
        joints_[index].command : 0.0;
      joint.limited_command_velocity = limitVelocityRate(
        joint.limited_command_velocity, clampVelocity(axes_[index], desired),
        axes_[index].maximum_acceleration, period_seconds);
      command.target_velocity = velocityToCounts(
        axes_[index], joint.limited_command_velocity);
    }
  }
}

bool SevenovaEthercatSystem::controlledShutdown(std::string & shutdown_error)
{
  const auto cycle = std::chrono::nanoseconds(master_config_.cycle_time_ns);
  std::string communication_error;
  bool disabled_verified = false;
  const auto disable_deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(disable_timeout_ms_);

  // A single incomplete WC can occur while controller_manager hands the
  // cyclic loop over to on_deactivate(). Keep transmitting Disable Voltage
  // and require a later complete cycle instead of failing on that transient.
  while (std::chrono::steady_clock::now() < disable_deadline) {
    const bool read_ok = master_->read(axis_feedback_, bus_state_, communication_error);
    fillDisabledCommands();
    const bool write_ok = master_->write(axis_commands_, communication_error);
    if (read_ok && write_ok && busOperational(bus_state_) && std::none_of(
        axis_feedback_.begin(), axis_feedback_.end(),
        [](const AxisFeedback & feedback) {return isOperationEnabled(feedback.status_word);}))
    {
      disabled_verified = true;
      break;
    }
    std::this_thread::sleep_for(cycle);
  }
  if (!disabled_verified) {
    shutdown_error = communication_error.empty() ?
      "timed out waiting for a complete cycle with all axes disabled" : communication_error;
    return false;
  }

  brake_requests_started_ = false;
  bool brake_close_queued = false;
  const auto brake_deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(brake_request_timeout_ms_);
  while (std::chrono::steady_clock::now() < brake_deadline) {
    const bool read_ok = master_->read(axis_feedback_, bus_state_, communication_error);
    fillDisabledCommands();
    const bool write_ok = master_->write(axis_commands_, communication_error);
    if (!read_ok || !write_ok || !busOperational(bus_state_)) {
      std::this_thread::sleep_for(cycle);
      continue;
    }

    if (!brake_close_queued) {
      const bool request_busy = std::any_of(
        axes_.begin(), axes_.end(), [this](const AxisConfig & axis) {
          return master_->brakeRequestState(axis.slave_position) == RequestState::kBusy;
        });
      if (request_busy) {
        std::this_thread::sleep_for(cycle);
        continue;
      }
      if (!startBrakeRequests(false)) {
        shutdown_error = fault_reason_.empty() ?
          "failed to queue brake-close requests" : fault_reason_;
        return false;
      }
      brake_close_queued = true;
    }

    const auto state = combinedBrakeRequestState();
    if (state == RequestState::kSuccess) {
      const auto settle_deadline = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(brake_engage_delay_ms_);
      const auto verification_deadline = settle_deadline +
        std::chrono::milliseconds(disable_timeout_ms_);
      while (std::chrono::steady_clock::now() < verification_deadline) {
        const bool settle_read_ok = master_->read(
          axis_feedback_, bus_state_, communication_error);
        fillDisabledCommands();
        const bool settle_write_ok = master_->write(axis_commands_, communication_error);
        const bool all_disabled = std::none_of(
          axis_feedback_.begin(), axis_feedback_.end(),
          [](const AxisFeedback & feedback) {return isOperationEnabled(feedback.status_word);});
        if (settle_read_ok && settle_write_ok && busOperational(bus_state_) && all_disabled &&
          std::chrono::steady_clock::now() >= settle_deadline)
        {
          shutdown_error.clear();
          return true;
        }
        std::this_thread::sleep_for(cycle);
      }
      shutdown_error = communication_error.empty() ?
        "timed out waiting for a complete disabled cycle after brake-engage delay" :
        communication_error;
      return false;
    }
    if (state == RequestState::kError) {
      shutdown_error = "one or more brake-close SDO requests failed";
      return false;
    }
    std::this_thread::sleep_for(cycle);
  }
  shutdown_error = communication_error.empty() ?
    "timed out waiting for brake-close SDO requests" : communication_error;
  return false;
}

}  // namespace sevenova_ethercat_hardware

PLUGINLIB_EXPORT_CLASS(
  sevenova_ethercat_hardware::SevenovaEthercatSystem,
  hardware_interface::SystemInterface)
