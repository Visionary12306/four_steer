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

#include "swerve_controller/pid.hpp"
#include "swerve_controller/types.hpp"

namespace swerve_controller
{

class SwerveModule
{
public:
  SwerveModule(
    const ModuleConfig & config, const PidGains & drive_gains,
    const PidGains & turn_gains);

  void setTarget(const ModuleState & desired_state);
  void updateDriveFeedback(const MotorFeedback & feedback);
  void updateTurnFeedback(const MotorFeedback & feedback);
  void setSimulatedState(const ModuleState & state);

  double driveAlignmentScale() const;
  ModuleCommand calculateCommand(
    double dt_seconds, bool output_enabled, double drive_scale = 1.0);
  void resetControllers();

  const ModuleConfig & config() const noexcept {return config_;}
  const ModuleState & targetState() const noexcept {return target_state_;}
  const ModuleState & measuredState() const noexcept {return measured_state_;}
  bool hasDriveFeedback() const noexcept {return has_drive_feedback_;}
  bool hasTurnFeedback() const noexcept {return has_turn_feedback_;}

private:
  ModuleConfig config_;
  Pid drive_pid_;
  Pid turn_pid_;
  ModuleState target_state_{};
  ModuleState measured_state_{};
  bool target_initialized_{false};
  bool has_drive_feedback_{false};
  bool has_turn_feedback_{false};
};

}  // namespace swerve_controller
