#include "sevenova_ethercat_hardware/ethercat_master.hpp"

#include <ecrt.h>

#include <array>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace sevenova_ethercat_hardware
{
namespace
{

constexpr std::uint16_t kRxPdoIndex = 0x1605;
constexpr std::uint16_t kTxPdoIndex = 0x1A06;
constexpr std::uint16_t kReleaseBrakeIndex = 0x4602;
constexpr std::uint8_t kReleaseBrakeSubindex = 0x00;
constexpr std::uint32_t kDcMonitorPeriodNanoseconds = 100000000U;
constexpr std::uint32_t kDcMonitorPeriodCycles =
  kDcMonitorPeriodNanoseconds / kControlCycleNanoseconds;
static_assert(
  kDcMonitorPeriodNanoseconds % kControlCycleNanoseconds == 0U,
  "the DC monitor period must be an integer number of control cycles");

constexpr std::array<ec_pdo_entry_info_t, 7> kExpectedRxEntries{{
  {0x607A, 0x00, 32},  // Target position
  {0x60FF, 0x00, 32},  // Target velocity
  {0x6071, 0x00, 16},  // Target torque
  {0x6072, 0x00, 16},  // Maximum torque
  {0x6040, 0x00, 16},  // Controlword
  {0x6060, 0x00, 8},   // Modes of operation
  {0x0000, 0x00, 8},   // ESI fixed dummy byte
}};

constexpr std::array<ec_pdo_entry_info_t, 7> kExpectedTxEntries{{
  {0x603F, 0x00, 16},  // Error code
  {0x6041, 0x00, 16},  // Statusword
  {0x6064, 0x00, 32},  // Position actual value
  {0x606C, 0x00, 32},  // Velocity actual value
  {0x6077, 0x00, 16},  // Torque actual value
  {0x6061, 0x00, 8},   // Modes of operation display
  {0x0000, 0x00, 8},   // ESI fixed dummy byte
}};

struct ExpectedPdo
{
  std::uint16_t pdo_index;
  const std::array<ec_pdo_entry_info_t, 7> * entries;
};

constexpr std::array<ExpectedPdo, 2> kExpectedPdos{{
  {kRxPdoIndex, &kExpectedRxEntries},
  {kTxPdoIndex, &kExpectedTxEntries},
}};

ec_pdo_info_t kPdos[] = {
  {kRxPdoIndex, kExpectedRxEntries.size(), kExpectedRxEntries.data()},
  {kTxPdoIndex, kExpectedTxEntries.size(), kExpectedTxEntries.data()},
};

ec_sync_info_t kSyncs[] = {
  {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
  {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
  {2, EC_DIR_OUTPUT, 1, &kPdos[0], EC_WD_ENABLE},
  {3, EC_DIR_INPUT, 1, &kPdos[1], EC_WD_DISABLE},
  {0xFF, EC_DIR_INVALID, 0, nullptr, EC_WD_DEFAULT}
};

struct PdoOffsets
{
  unsigned int target_position{0};
  unsigned int target_velocity{0};
  unsigned int target_torque{0};
  unsigned int maximum_torque{0};
  unsigned int control_word{0};
  unsigned int operation_mode{0};
  unsigned int error_code{0};
  unsigned int status_word{0};
  unsigned int actual_position{0};
  unsigned int actual_velocity{0};
  unsigned int actual_torque{0};
  unsigned int operation_mode_display{0};
};

struct SlaveRuntime
{
  ec_slave_config_t * config{nullptr};
  ec_sdo_request_t * brake_request{nullptr};
  PdoOffsets offsets;
};

RequestState convertRequestState(ec_request_state_t state)
{
  switch (state) {
    case EC_REQUEST_UNUSED:
      return RequestState::kIdle;
    case EC_REQUEST_BUSY:
      return RequestState::kBusy;
    case EC_REQUEST_SUCCESS:
      return RequestState::kSuccess;
    case EC_REQUEST_ERROR:
      return RequestState::kError;
  }
  return RequestState::kError;
}

std::uint64_t monotonicTimeNanoseconds()
{
  timespec value{};
  if (clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
    return 0U;
  }
  return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(value.tv_nsec);
}

bool validateFixedPdoObjects(
  ec_master_t * master, std::uint16_t slave_position, std::string & error)
{
  for (const auto & expected : kExpectedPdos) {
    std::uint8_t entry_count{0};
    std::size_t result_size{0};
    std::uint32_t abort_code{0};
    const int count_result = ecrt_master_sdo_upload(
      master, slave_position, expected.pdo_index, 0, &entry_count,
      sizeof(entry_count), &result_size, &abort_code);
    if (count_result != 0 || result_size != sizeof(entry_count) ||
      entry_count != expected.entries->size())
    {
      error = "unexpected fixed PDO entry count for object " +
        std::to_string(expected.pdo_index) + " at position " +
        std::to_string(slave_position) + ", abort=" + std::to_string(abort_code);
      return false;
    }

    for (std::size_t entry_position = 0; entry_position < expected.entries->size();
      ++entry_position)
    {
      std::array<std::uint8_t, sizeof(std::uint32_t)> data{};
      result_size = 0;
      abort_code = 0;
      const int entry_result = ecrt_master_sdo_upload(
        master, slave_position, expected.pdo_index,
        static_cast<std::uint8_t>(entry_position + 1U), data.data(), data.size(),
        &result_size, &abort_code);
      if (entry_result != 0 || result_size != data.size())
      {
        error = "failed to read fixed PDO entry " + std::to_string(entry_position + 1U) +
          " from object " + std::to_string(expected.pdo_index) + " at position " +
          std::to_string(slave_position) + ", abort=" + std::to_string(abort_code);
        return false;
      }
      const auto & wanted = expected.entries->at(entry_position);
      const std::uint32_t expected_mapping =
        (static_cast<std::uint32_t>(wanted.index) << 16U) |
        (static_cast<std::uint32_t>(wanted.subindex) << 8U) |
        wanted.bit_length;
      if (EC_READ_U32(data.data()) != expected_mapping)
      {
        error = "unexpected fixed PDO entry " + std::to_string(entry_position + 1U) +
          " in object " + std::to_string(expected.pdo_index) + " at position " +
          std::to_string(slave_position);
        return false;
      }
    }
  }
  return true;
}

class IghMaster final : public EthercatMaster
{
public:
  ~IghMaster() override
  {
    deactivate();
  }

  bool configure(
    const MasterConfiguration & master_config, const std::vector<AxisConfig> & axes,
    std::string & error) override
  {
    deactivate();
    master_config_ = master_config;
    axes_ = axes;
    feedback_.resize(axes.size());
    slaves_.resize(axes.size());

    master_ = ecrt_request_master(master_config_.master_index);
    if (master_ == nullptr) {
      error = "ecrt_request_master failed for master " +
        std::to_string(master_config_.master_index);
      return false;
    }
    domain_ = ecrt_master_create_domain(master_);
    if (domain_ == nullptr) {
      error = "ecrt_master_create_domain failed";
      deactivate();
      return false;
    }

    registrations_.clear();
    registrations_.reserve(axes.size() * 12U + 1U);
    for (std::size_t index = 0; index < axes.size(); ++index) {
      const auto & axis = axes[index];
      auto & slave = slaves_[index];
      position_to_index_[axis.slave_position] = index;

      ec_slave_info_t slave_info{};
      if (ecrt_master_get_slave(master_, axis.slave_position, &slave_info) != 0 ||
        slave_info.vendor_id != master_config_.vendor_id ||
        slave_info.product_code != master_config_.product_code ||
        slave_info.revision_number != master_config_.revision)
      {
        error = "unapproved or unavailable slave identity at position " +
          std::to_string(axis.slave_position);
        deactivate();
        return false;
      }
      if (!validateFixedPdoObjects(master_, axis.slave_position, error)) {
        deactivate();
        return false;
      }

      slave.config = ecrt_master_slave_config(
        master_, 0, axis.slave_position, master_config_.vendor_id,
        master_config_.product_code);
      if (slave.config == nullptr) {
        error = "ecrt_master_slave_config failed at position " +
          std::to_string(axis.slave_position);
        deactivate();
        return false;
      }
      // ZeroErr restores SM2/SM3 to 0x1600/0x1A00 after a power cycle. The
      // approved 0x1605/0x1A06 objects were read back in full above; configure
      // their assignment every activation instead of relying on drive RAM.
      if (ecrt_slave_config_pdos(slave.config, EC_END, kSyncs) != 0) {
        error = "PDO configuration failed at position " +
          std::to_string(axis.slave_position);
        deactivate();
        return false;
      }

      // The SM2 watchdog is enabled in kSyncs. Do not call
      // ecrt_slave_config_watchdog(): divider/interval values are commissioning evidence.
      ecrt_slave_config_dc(
        slave.config, master_config_.dc_assign_activate, master_config_.cycle_time_ns,
        master_config_.sync0_shift_ns, 0, 0);

      slave.brake_request = ecrt_slave_config_create_sdo_request(
        slave.config, kReleaseBrakeIndex, kReleaseBrakeSubindex, sizeof(std::uint32_t));
      if (slave.brake_request == nullptr) {
        error = "failed to create 0x4602 SDO request at position " +
          std::to_string(axis.slave_position);
        deactivate();
        return false;
      }
      ecrt_sdo_request_timeout(slave.brake_request, 1000);
      registerPdoEntries(axis, slave.offsets);
    }

    const auto reference = position_to_index_.find(
      master_config_.dc_reference_slave_position);
    if (reference == position_to_index_.end()) {
      error = "DC reference slave position is not present in the approved topology";
      deactivate();
      return false;
    }
    if (ecrt_master_select_reference_clock(
        master_, slaves_[reference->second].config) != 0)
    {
      error = "failed to select DC reference slave at position " +
        std::to_string(master_config_.dc_reference_slave_position);
      deactivate();
      return false;
    }

    registrations_.push_back(ec_pdo_entry_reg_t{});
    if (ecrt_domain_reg_pdo_entry_list(domain_, registrations_.data()) != 0) {
      error = "ecrt_domain_reg_pdo_entry_list failed";
      deactivate();
      return false;
    }
    configured_ = true;
    error.clear();
    return true;
  }

  bool activate(std::string & error) override
  {
    if (!configured_ || master_ == nullptr || domain_ == nullptr) {
      error = "master is not configured";
      return false;
    }
    for (const auto & axis : axes_) {
      ec_slave_info_t slave_info{};
      if (ecrt_master_get_slave(master_, axis.slave_position, &slave_info) != 0) {
        error = "slave identity is unavailable at position " +
          std::to_string(axis.slave_position);
        return false;
      }
      if (slave_info.vendor_id != master_config_.vendor_id ||
        slave_info.product_code != master_config_.product_code ||
        slave_info.revision_number != master_config_.revision)
      {
        error = "unapproved vendor/product/revision at position " +
          std::to_string(axis.slave_position);
        return false;
      }
    }
    if (ecrt_master_activate(master_) != 0) {
      error = "ecrt_master_activate failed";
      return false;
    }
    domain_data_ = ecrt_domain_data(domain_);
    if (domain_data_ == nullptr) {
      error = "ecrt_domain_data returned null";
      ecrt_master_deactivate(master_);
      return false;
    }
    active_ = true;
    dc_monitor_queued_ = false;
    dc_monitor_cycle_count_ = 0U;
    dc_sync_valid_ = false;
    dc_max_sync_difference_ns_ = std::numeric_limits<std::uint32_t>::max();
    error.clear();
    return true;
  }

  void deactivate() override
  {
    if (master_ != nullptr) {
      if (active_) {
        ecrt_master_deactivate(master_);
      }
      ecrt_release_master(master_);
    }
    master_ = nullptr;
    domain_ = nullptr;
    domain_data_ = nullptr;
    configured_ = false;
    active_ = false;
    dc_monitor_queued_ = false;
    dc_monitor_cycle_count_ = 0U;
    dc_sync_valid_ = false;
    dc_max_sync_difference_ns_ = std::numeric_limits<std::uint32_t>::max();
    registrations_.clear();
    slaves_.clear();
    axes_.clear();
    feedback_.clear();
    position_to_index_.clear();
  }

  bool read(
    std::vector<AxisFeedback> & feedback, BusState & bus_state,
    std::string & error) override
  {
    if (!active_ || domain_data_ == nullptr) {
      error = "master is not active";
      return false;
    }

    // read() is the stable start of the ros2_control cycle. Timestamp here so
    // variable controller execution time does not shift the DC phase.
    ecrt_master_application_time(master_, monotonicTimeNanoseconds());
    ecrt_master_receive(master_);
    ecrt_domain_process(domain_);

    if (dc_monitor_queued_) {
      const auto difference = ecrt_master_sync_monitor_process(master_);
      dc_monitor_queued_ = false;
      if (difference != std::numeric_limits<std::uint32_t>::max()) {
        dc_max_sync_difference_ns_ = difference;
        dc_sync_valid_ = true;
      }
    }

    ec_master_state_t master_state{};
    ec_domain_state_t domain_state{};
    ecrt_master_state(master_, &master_state);
    ecrt_domain_state(domain_, &domain_state);
    bus_state.link_up = master_state.link_up != 0U;
    bus_state.responding_slave_count = master_state.slaves_responding;
    bus_state.all_slaves_responding =
      master_state.slaves_responding == master_config_.expected_slave_count;
    bus_state.working_counter = domain_state.working_counter;
    bus_state.domain_working_counter_complete = domain_state.wc_state == EC_WC_COMPLETE;
    bus_state.dc_sync_valid = dc_sync_valid_;
    bus_state.dc_max_sync_difference_ns = dc_max_sync_difference_ns_;
    bus_state.al_states = master_state.al_states;

    for (std::size_t index = 0; index < axes_.size(); ++index) {
      const auto & offsets = slaves_[index].offsets;
      auto & value = feedback_[index];
      value.error_code = EC_READ_U16(domain_data_ + offsets.error_code);
      value.status_word = EC_READ_U16(domain_data_ + offsets.status_word);
      value.actual_position = EC_READ_S32(domain_data_ + offsets.actual_position);
      value.actual_velocity = EC_READ_S32(domain_data_ + offsets.actual_velocity);
      value.actual_torque = EC_READ_S16(domain_data_ + offsets.actual_torque);
      value.operation_mode_display = EC_READ_S8(
        domain_data_ + offsets.operation_mode_display);
    }
    feedback = feedback_;
    error.clear();
    return true;
  }

  bool write(const std::vector<AxisCommand> & commands, std::string & error) override
  {
    if (!active_ || domain_data_ == nullptr) {
      error = "master is not active";
      return false;
    }
    if (commands.size() != axes_.size()) {
      error = "command count does not match configured axis count";
      return false;
    }

    for (std::size_t index = 0; index < commands.size(); ++index) {
      const auto & command = commands[index];
      const auto & offsets = slaves_[index].offsets;
      EC_WRITE_S32(domain_data_ + offsets.target_position, command.target_position);
      EC_WRITE_S32(domain_data_ + offsets.target_velocity, command.target_velocity);
      EC_WRITE_S16(domain_data_ + offsets.target_torque, command.target_torque);
      EC_WRITE_U16(domain_data_ + offsets.maximum_torque, command.maximum_torque);
      EC_WRITE_U16(domain_data_ + offsets.control_word, command.control_word);
      EC_WRITE_S8(domain_data_ + offsets.operation_mode, command.operation_mode);
    }

    ecrt_master_sync_reference_clock(master_);
    ecrt_master_sync_slave_clocks(master_);
    if (!dc_monitor_queued_) {
      ++dc_monitor_cycle_count_;
      if (dc_monitor_cycle_count_ >= kDcMonitorPeriodCycles) {
        dc_monitor_cycle_count_ = 0U;
        if (ecrt_master_sync_monitor_queue(master_) == 0) {
          dc_monitor_queued_ = true;
        }
      }
    }
    ecrt_domain_queue(domain_);
    ecrt_master_send(master_);
    error.clear();
    return true;
  }

  bool requestBrake(
    std::uint16_t slave_position, bool release, std::string & error) override
  {
    const auto found = position_to_index_.find(slave_position);
    if (found == position_to_index_.end()) {
      error = "unknown slave position " + std::to_string(slave_position);
      return false;
    }
    auto * request = slaves_[found->second].brake_request;
    if (request == nullptr) {
      error = "0x4602 request is unavailable";
      return false;
    }
    if (ecrt_sdo_request_state(request) == EC_REQUEST_BUSY) {
      error = "a previous 0x4602 request is still busy";
      return false;
    }
    EC_WRITE_U32(ecrt_sdo_request_data(request), release ? 1U : 0U);
    ecrt_sdo_request_write(request);
    error.clear();
    return true;
  }

  RequestState brakeRequestState(std::uint16_t slave_position) const override
  {
    const auto found = position_to_index_.find(slave_position);
    if (found == position_to_index_.end()) {
      return RequestState::kError;
    }
    auto * request = slaves_[found->second].brake_request;
    return request == nullptr ? RequestState::kError :
      convertRequestState(ecrt_sdo_request_state(request));
  }

private:
  void registerEntry(
    const AxisConfig & axis, std::uint16_t object_index, std::uint8_t subindex,
    unsigned int * offset)
  {
    ec_pdo_entry_reg_t registration{};
    registration.alias = 0;
    registration.position = axis.slave_position;
    registration.vendor_id = master_config_.vendor_id;
    registration.product_code = master_config_.product_code;
    registration.index = object_index;
    registration.subindex = subindex;
    registration.offset = offset;
    registration.bit_position = nullptr;
    registrations_.push_back(registration);
  }

  void registerPdoEntries(const AxisConfig & axis, PdoOffsets & offsets)
  {
    registerEntry(axis, 0x607A, 0x00, &offsets.target_position);
    registerEntry(axis, 0x60FF, 0x00, &offsets.target_velocity);
    registerEntry(axis, 0x6071, 0x00, &offsets.target_torque);
    registerEntry(axis, 0x6072, 0x00, &offsets.maximum_torque);
    registerEntry(axis, 0x6040, 0x00, &offsets.control_word);
    registerEntry(axis, 0x6060, 0x00, &offsets.operation_mode);
    registerEntry(axis, 0x603F, 0x00, &offsets.error_code);
    registerEntry(axis, 0x6041, 0x00, &offsets.status_word);
    registerEntry(axis, 0x6064, 0x00, &offsets.actual_position);
    registerEntry(axis, 0x606C, 0x00, &offsets.actual_velocity);
    registerEntry(axis, 0x6077, 0x00, &offsets.actual_torque);
    registerEntry(axis, 0x6061, 0x00, &offsets.operation_mode_display);
  }

  MasterConfiguration master_config_;
  ec_master_t * master_{nullptr};
  ec_domain_t * domain_{nullptr};
  std::uint8_t * domain_data_{nullptr};
  bool configured_{false};
  bool active_{false};
  bool dc_monitor_queued_{false};
  std::uint32_t dc_monitor_cycle_count_{0};
  bool dc_sync_valid_{false};
  std::uint32_t dc_max_sync_difference_ns_{std::numeric_limits<std::uint32_t>::max()};
  std::vector<AxisConfig> axes_;
  std::vector<AxisFeedback> feedback_;
  std::vector<SlaveRuntime> slaves_;
  std::vector<ec_pdo_entry_reg_t> registrations_;
  std::map<std::uint16_t, std::size_t> position_to_index_;
};

}  // namespace

std::unique_ptr<EthercatMaster> makeEthercatMaster()
{
  return std::make_unique<IghMaster>();
}

}  // namespace sevenova_ethercat_hardware
