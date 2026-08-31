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

namespace swerve_controller
{

struct PidGains
{
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double integral_limit{0.0};
  double output_limit{0.0};
};

class Pid
{
public:
  explicit Pid(const PidGains & gains = {});

  void setGains(const PidGains & gains);
  void reset();
  double update(double error, double dt_seconds);

  const PidGains & gains() const noexcept {return gains_;}

private:
  PidGains gains_;
  double integral_{0.0};
  double previous_error_{0.0};
  bool has_previous_error_{false};
};

}  // namespace swerve_controller
