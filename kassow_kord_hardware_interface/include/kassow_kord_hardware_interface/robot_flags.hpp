// Copyright (c) 2025 b»robotized
// All rights reserved.
//
// Proprietary License
//
// Unauthorized copying of this file, via any medium is strictly prohibited.
// The file is considered confidential
//
// Adapted for <Insert_Company_Name> that received unlimited, worldwide
// use and change right, except distributing this library separately
// of their product.

#ifndef KASSOW_KORD_HARDWARE_INTERFACE__ROBOT_FLAGS_HPP_
#define KASSOW_KORD_HARDWARE_INTERFACE__ROBOT_FLAGS_HPP_

#include <cstdint>
#include <optional>
#include <string>

namespace kassow_kord_hardware_interface
{
// The requests that the driver sends to clear a state of the robot.
enum class ClearRequest
{
  CLEAR_HALT,
  UNSUSPEND,
  CBUN_EVENT,
  CONTINUE_INIT
};

// A copy of the status values of the robot, taken in one cycle.
struct RobotFlags
{
  unsigned int motion = 0;
  unsigned int safety = 0;
  unsigned int button = 0;
  unsigned int hw = 0;
  uint32_t alarm = 0;

  // True if the robot accepts motion commands. The motion flags must be 0 or STANDBY.
  // All other flags and the alarm must be clear.
  bool commands_allowed() const;

  // The request that clears the current state. Empty if the API cannot clear it.
  // The robot can need more than one request. Send one, read the flags again, then call this again.
  std::optional<ClearRequest> clear_request() const;

  // All values as hexadecimal numbers, each followed by the names of its set bits.
  std::string to_string() const;
};

}  // namespace kassow_kord_hardware_interface

#endif  // KASSOW_KORD_HARDWARE_INTERFACE__ROBOT_FLAGS_HPP_
