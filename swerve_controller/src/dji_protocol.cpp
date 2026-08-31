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

#include "swerve_controller/dji_protocol.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace swerve_controller
{
namespace
{

std::int16_t readSignedBigEndian(const std::uint8_t high, const std::uint8_t low)
{
  const auto value = static_cast<std::uint16_t>(
    (static_cast<std::uint16_t>(high) << 8U) | static_cast<std::uint16_t>(low));
  return static_cast<std::int16_t>(value);
}

void checkMotorId(const MotorModel model, const std::uint8_t motor_id)
{
  const std::uint8_t max_id = model == MotorModel::kC620 ? 8U : 7U;
  if (motor_id == 0U || motor_id > max_id) {
    throw std::out_of_range("DJI motor ID is outside the supported range");
  }
}

}  // namespace

std::uint32_t feedbackCanId(const MotorModel model, const std::uint8_t motor_id)
{
  checkMotorId(model, motor_id);
  return (model == MotorModel::kC620 ? 0x200U : 0x204U) + motor_id;
}

std::uint32_t commandCanId(const MotorModel model, const std::uint8_t motor_id)
{
  checkMotorId(model, motor_id);
  if (model == MotorModel::kC620) {
    return motor_id <= 4U ? 0x200U : 0x1FFU;
  }
  return motor_id <= 4U ? 0x1FFU : 0x2FFU;
}

std::size_t commandSlot(const std::uint8_t motor_id)
{
  if (motor_id == 0U || motor_id > 8U) {
    throw std::out_of_range("DJI motor ID is outside the supported range");
  }
  return static_cast<std::size_t>((motor_id - 1U) % 4U);
}

CanFrame makeCommandFrame(
  const MotorModel model, const std::uint32_t command_id,
  const std::array<std::int16_t, 4> & commands)
{
  const bool valid_id = model == MotorModel::kC620 ?
    (command_id == 0x200U || command_id == 0x1FFU) :
    (command_id == 0x1FFU || command_id == 0x2FFU);
  if (!valid_id) {
    throw std::invalid_argument("Command CAN ID does not match the motor model");
  }

  CanFrame frame;
  frame.id = command_id;
  for (std::size_t index = 0; index < commands.size(); ++index) {
    const auto value = static_cast<std::uint16_t>(commands[index]);
    frame.data[index * 2U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    frame.data[index * 2U + 1U] = static_cast<std::uint8_t>(value & 0xFFU);
  }
  return frame;
}

std::optional<MotorFeedback> decodeFeedback(
  const MotorModel model, const std::uint8_t motor_id, const CanFrame & frame)
{
  if (frame.id != feedbackCanId(model, motor_id) || frame.dlc != 8U) {
    return std::nullopt;
  }

  MotorFeedback feedback;
  feedback.encoder = static_cast<std::uint16_t>(
    (static_cast<std::uint16_t>(frame.data[0]) << 8U) | frame.data[1]);
  feedback.rpm = readSignedBigEndian(frame.data[2], frame.data[3]);
  feedback.torque = readSignedBigEndian(frame.data[4], frame.data[5]);
  feedback.temperature = frame.data[6];
  feedback.error = model == MotorModel::kC620 ? frame.data[7] : 0U;
  return feedback;
}

SocketCan::SocketCan(const std::string & interface_name)
{
  open(interface_name);
}

SocketCan::~SocketCan()
{
  close();
}

SocketCan::SocketCan(SocketCan && other) noexcept
: socket_fd_(std::exchange(other.socket_fd_, -1))
{
}

SocketCan & SocketCan::operator=(SocketCan && other) noexcept
{
  if (this != &other) {
    close();
    socket_fd_ = std::exchange(other.socket_fd_, -1);
  }
  return *this;
}

void SocketCan::open(const std::string & interface_name)
{
  close();
  if (interface_name.empty() || interface_name.size() >= IFNAMSIZ) {
    throw std::invalid_argument("Invalid SocketCAN interface name");
  }

  socket_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0) {
    throw std::system_error(errno, std::generic_category(), "Failed to create CAN socket");
  }

  struct ifreq request {};
  std::strncpy(request.ifr_name, interface_name.c_str(), IFNAMSIZ - 1U);
  if (::ioctl(socket_fd_, SIOCGIFINDEX, &request) < 0) {
    const int error = errno;
    close();
    throw std::system_error(error, std::generic_category(), "Failed to resolve CAN interface");
  }

  struct sockaddr_can address {};
  address.can_family = AF_CAN;
  address.can_ifindex = request.ifr_ifindex;
  if (::bind(
      socket_fd_, reinterpret_cast<const struct sockaddr *>(&address), sizeof(address)) < 0)
  {
    const int error = errno;
    close();
    throw std::system_error(error, std::generic_category(), "Failed to bind CAN socket");
  }

  const int flags = ::fcntl(socket_fd_, F_GETFL, 0);
  if (flags < 0 || ::fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
    const int error = errno;
    close();
    throw std::system_error(
            error, std::generic_category(),
            "Failed to make CAN socket non-blocking");
  }
}

void SocketCan::close() noexcept
{
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
}

bool SocketCan::isOpen() const noexcept
{
  return socket_fd_ >= 0;
}

void SocketCan::send(const CanFrame & frame) const
{
  if (!isOpen()) {
    throw std::logic_error("CAN socket is not open");
  }
  if (frame.id > CAN_SFF_MASK || frame.dlc > CAN_MAX_DLEN) {
    throw std::invalid_argument("Only standard 8-byte CAN frames are supported");
  }

  struct can_frame native_frame {};
  native_frame.can_id = frame.id;
  native_frame.can_dlc = frame.dlc;
  std::copy(frame.data.begin(), frame.data.end(), native_frame.data);

  const ssize_t written = ::write(socket_fd_, &native_frame, sizeof(native_frame));
  if (written != static_cast<ssize_t>(sizeof(native_frame))) {
    throw std::system_error(errno, std::generic_category(), "Failed to send CAN frame");
  }
}

std::optional<CanFrame> SocketCan::receive() const
{
  if (!isOpen()) {
    throw std::logic_error("CAN socket is not open");
  }

  struct can_frame native_frame {};
  const ssize_t received = ::read(socket_fd_, &native_frame, sizeof(native_frame));
  if (received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
    return std::nullopt;
  }
  if (received < 0) {
    throw std::system_error(errno, std::generic_category(), "Failed to receive CAN frame");
  }
  if (received != static_cast<ssize_t>(sizeof(native_frame)) ||
    (native_frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U)
  {
    return std::nullopt;
  }

  CanFrame frame;
  frame.id = native_frame.can_id & CAN_SFF_MASK;
  frame.dlc = native_frame.can_dlc;
  std::copy(std::begin(native_frame.data), std::end(native_frame.data), frame.data.begin());
  return frame;
}

}  // namespace swerve_controller
