#ifndef SEVENOVA_ETHERCAT_HARDWARE__CIA402_HPP_
#define SEVENOVA_ETHERCAT_HARDWARE__CIA402_HPP_

#include <cstdint>

namespace sevenova_ethercat_hardware
{

enum class Cia402State
{
  kNotReadyToSwitchOn,
  kSwitchOnDisabled,
  kReadyToSwitchOn,
  kSwitchedOn,
  kOperationEnabled,
  kQuickStopActive,
  kFaultReactionActive,
  kFault,
  kUnknown,
};

constexpr std::uint16_t kControlwordDisableVoltage = 0x0000;
constexpr std::uint16_t kControlwordShutdown = 0x0006;
constexpr std::uint16_t kControlwordSwitchOn = 0x0007;
constexpr std::uint16_t kControlwordEnableOperation = 0x000F;

Cia402State decodeCia402State(std::uint16_t status_word);
std::uint16_t nextEnableControlword(std::uint16_t status_word);
bool isOperationEnabled(std::uint16_t status_word);
bool isFaultState(std::uint16_t status_word);

}  // namespace sevenova_ethercat_hardware

#endif  // SEVENOVA_ETHERCAT_HARDWARE__CIA402_HPP_
