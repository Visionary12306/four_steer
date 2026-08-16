#include "sevenova_ethercat_hardware/ethercat_master.hpp"

#include <memory>
#include <string>
#include <vector>

namespace sevenova_ethercat_hardware
{
namespace
{

class UnavailableMaster final : public EthercatMaster
{
public:
  bool configure(
    const MasterConfiguration &, const std::vector<AxisConfig> &, std::string & error) override
  {
    error =
      "IgH EtherCAT development files were not found at build time; install ecrt.h and "
      "libethercat, then rebuild sevenova_ethercat_hardware";
    return false;
  }

  bool activate(std::string & error) override
  {
    error = "IgH EtherCAT backend is unavailable";
    return false;
  }

  void deactivate() override {}

  bool read(std::vector<AxisFeedback> &, BusState &, std::string & error) override
  {
    error = "IgH EtherCAT backend is unavailable";
    return false;
  }

  bool write(const std::vector<AxisCommand> &, std::string & error) override
  {
    error = "IgH EtherCAT backend is unavailable";
    return false;
  }

  bool requestBrake(std::uint16_t, bool, std::string & error) override
  {
    error = "IgH EtherCAT backend is unavailable";
    return false;
  }

  RequestState brakeRequestState(std::uint16_t) const override
  {
    return RequestState::kError;
  }
};

}  // namespace

std::unique_ptr<EthercatMaster> makeEthercatMaster()
{
  return std::make_unique<UnavailableMaster>();
}

}  // namespace sevenova_ethercat_hardware
