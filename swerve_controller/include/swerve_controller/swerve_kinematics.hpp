// Copyright 2026 visionaryhs
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include "swerve_controller/types.hpp"

namespace swerve_controller
{

class SwerveKinematics
{
public:
  SwerveKinematics(double wheel_base, double track_width);

  void setGeometry(double wheel_base, double track_width);
  ModuleStates toModuleStates(
    const ChassisVelocity & chassis_velocity, double max_wheel_speed) const;
  ChassisVelocity toChassisVelocity(const ModuleStates & module_states) const;

  const ModulePositions & positions() const noexcept {return positions_;}

private:
  ModulePositions positions_{};
};

}  // namespace swerve_controller
