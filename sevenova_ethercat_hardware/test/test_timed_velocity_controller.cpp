#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "sevenova_ethercat_hardware/timed_velocity_controller.hpp"

namespace sevenova_ethercat_hardware
{

TEST(TimedVelocityController, AcceptsFreshFiniteFourAxisCommand)
{
  EXPECT_TRUE(velocityCommandIsUsable({1.0, -1.0, 0.5, 0.0}, 4U, 0.05, 0.20));
}

TEST(TimedVelocityController, RejectsStaleWrongSizedOrNonFiniteCommand)
{
  EXPECT_FALSE(velocityCommandIsUsable({1.0, -1.0, 0.5, 0.0}, 4U, 0.21, 0.20));
  EXPECT_FALSE(velocityCommandIsUsable({1.0, -1.0}, 4U, 0.05, 0.20));
  EXPECT_FALSE(velocityCommandIsUsable(
    {1.0, std::numeric_limits<double>::quiet_NaN(), 0.5, 0.0}, 4U, 0.05, 0.20));
}

}  // namespace sevenova_ethercat_hardware
