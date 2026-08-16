#include "sevenova_ethercat_hardware/cia402.hpp"

namespace sevenova_ethercat_hardware
{

Cia402State decodeCia402State(std::uint16_t status_word)
{
  switch (status_word & 0x004FU) {
    case 0x0000:
      return Cia402State::kNotReadyToSwitchOn;
    case 0x0040:
      return Cia402State::kSwitchOnDisabled;
    case 0x000F:
      return Cia402State::kFaultReactionActive;
    case 0x0008:
      return Cia402State::kFault;
    default:
      break;
  }

  switch (status_word & 0x006FU) {
    case 0x0021:
      return Cia402State::kReadyToSwitchOn;
    case 0x0023:
      return Cia402State::kSwitchedOn;
    case 0x0027:
      return Cia402State::kOperationEnabled;
    case 0x0007:
      return Cia402State::kQuickStopActive;
    default:
      return Cia402State::kUnknown;
  }
}

std::uint16_t nextEnableControlword(std::uint16_t status_word)
{
  switch (decodeCia402State(status_word)) {
    case Cia402State::kSwitchOnDisabled:
      return kControlwordShutdown;
    case Cia402State::kReadyToSwitchOn:
      return kControlwordSwitchOn;
    case Cia402State::kSwitchedOn:
    case Cia402State::kOperationEnabled:
      return kControlwordEnableOperation;
    default:
      return kControlwordDisableVoltage;
  }
}

bool isOperationEnabled(std::uint16_t status_word)
{
  return decodeCia402State(status_word) == Cia402State::kOperationEnabled;
}

bool isFaultState(std::uint16_t status_word)
{
  const auto state = decodeCia402State(status_word);
  return state == Cia402State::kFault || state == Cia402State::kFaultReactionActive;
}

}  // namespace sevenova_ethercat_hardware
