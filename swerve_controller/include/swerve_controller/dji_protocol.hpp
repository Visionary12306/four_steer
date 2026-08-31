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

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "swerve_controller/types.hpp"

namespace swerve_controller
{

struct CanFrame
{
  std::uint32_t id{0};
  std::array<std::uint8_t, 8> data{};
  std::uint8_t dlc{8};
};

std::uint32_t feedbackCanId(MotorModel model, std::uint8_t motor_id);
std::uint32_t commandCanId(MotorModel model, std::uint8_t motor_id);
std::size_t commandSlot(std::uint8_t motor_id);

CanFrame makeCommandFrame(
  MotorModel model, std::uint32_t command_id,
  const std::array<std::int16_t, 4> & commands);

std::optional<MotorFeedback> decodeFeedback(
  MotorModel model, std::uint8_t motor_id, const CanFrame & frame);

class SocketCan
{
public:
  SocketCan() = default;
  explicit SocketCan(const std::string & interface_name);
  ~SocketCan();

  SocketCan(const SocketCan &) = delete;
  SocketCan & operator=(const SocketCan &) = delete;
  SocketCan(SocketCan && other) noexcept;
  SocketCan & operator=(SocketCan && other) noexcept;

  void open(const std::string & interface_name);
  void close() noexcept;
  bool isOpen() const noexcept;
  void send(const CanFrame & frame) const;
  std::optional<CanFrame> receive() const;

private:
  int socket_fd_{-1};
};

}  // namespace swerve_controller
