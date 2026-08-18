#ifndef SEVENOVA_ETHERCAT_HARDWARE__ETHERCAT_MASTER_HPP_
#define SEVENOVA_ETHERCAT_HARDWARE__ETHERCAT_MASTER_HPP_

#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "sevenova_ethercat_hardware/axis.hpp"

namespace sevenova_ethercat_hardware
{

constexpr std::uint32_t kZeroErrVendorId = 0x5A65726FU;
constexpr std::uint32_t kZeroErrProductCode = 0x00029252U;
constexpr std::uint32_t kZeroErrRevision = 0x00000001U;
constexpr std::uint32_t kControlCycleNanoseconds = 20000000U;
constexpr std::uint16_t kDcAssignActivate = 0x0300U;
constexpr std::uint16_t kDcReferenceSlavePosition = 0U;

struct MasterConfiguration
{
  std::uint32_t master_index{0};
  std::uint32_t vendor_id{kZeroErrVendorId};
  std::uint32_t product_code{kZeroErrProductCode};
  std::uint32_t revision{kZeroErrRevision};
  std::uint32_t cycle_time_ns{kControlCycleNanoseconds};
  std::int32_t sync0_shift_ns{0};
  std::uint16_t dc_assign_activate{kDcAssignActivate};
  std::uint16_t dc_reference_slave_position{kDcReferenceSlavePosition};
  std::size_t expected_slave_count{8};
};

struct BusState
{
  bool link_up{false};
  bool all_slaves_responding{false};
  bool domain_working_counter_complete{false};
  bool dc_sync_valid{false};
  std::uint32_t responding_slave_count{0};
  std::uint32_t working_counter{0};
  std::uint32_t dc_max_sync_difference_ns{std::numeric_limits<std::uint32_t>::max()};
  std::uint8_t al_states{0};
};

enum class RequestState
{
  kIdle,
  kBusy,
  kSuccess,
  kError,
};

class EthercatMaster
{
public:
  virtual ~EthercatMaster() = default;

  virtual bool configure(
    const MasterConfiguration & master_config, const std::vector<AxisConfig> & axes,
    std::string & error) = 0;
  virtual bool activate(std::string & error) = 0;
  virtual void deactivate() = 0;
  virtual bool read(
    std::vector<AxisFeedback> & feedback, BusState & bus_state, std::string & error) = 0;
  virtual bool write(const std::vector<AxisCommand> & commands, std::string & error) = 0;

  // 0x4602 is SDO-only. Requests are asynchronous and must be polled while EtherCAT is active.
  virtual bool requestBrake(
    std::uint16_t slave_position, bool release, std::string & error) = 0;
  virtual RequestState brakeRequestState(std::uint16_t slave_position) const = 0;
};

std::unique_ptr<EthercatMaster> makeEthercatMaster();

}  // namespace sevenova_ethercat_hardware

#endif  // SEVENOVA_ETHERCAT_HARDWARE__ETHERCAT_MASTER_HPP_
