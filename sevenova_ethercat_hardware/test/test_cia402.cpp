#include <gtest/gtest.h>

#include "sevenova_ethercat_hardware/cia402.hpp"

namespace sevenova_ethercat_hardware
{
namespace
{

TEST(Cia402State, DecodesStandardStates)
{
  EXPECT_EQ(decodeCia402State(0x0040), Cia402State::kSwitchOnDisabled);
  EXPECT_EQ(decodeCia402State(0x0021), Cia402State::kReadyToSwitchOn);
  EXPECT_EQ(decodeCia402State(0x0023), Cia402State::kSwitchedOn);
  EXPECT_EQ(decodeCia402State(0x0027), Cia402State::kOperationEnabled);
  EXPECT_EQ(decodeCia402State(0x0008), Cia402State::kFault);
}

TEST(Cia402Controlword, AdvancesOnlyNonFaultStates)
{
  EXPECT_EQ(nextEnableControlword(0x0040), kControlwordShutdown);
  EXPECT_EQ(nextEnableControlword(0x0021), kControlwordSwitchOn);
  EXPECT_EQ(nextEnableControlword(0x0023), kControlwordEnableOperation);
  EXPECT_EQ(nextEnableControlword(0x0027), kControlwordEnableOperation);
  EXPECT_EQ(nextEnableControlword(0x0008), kControlwordDisableVoltage);
}

TEST(Cia402Controlword, DoesNotAutomaticallyResetFaults)
{
  EXPECT_TRUE(isFaultState(0x0008));
  EXPECT_FALSE(isOperationEnabled(0x0008));
  EXPECT_EQ(nextEnableControlword(0x0008) & 0x0080, 0);
}

}  // namespace
}  // namespace sevenova_ethercat_hardware
