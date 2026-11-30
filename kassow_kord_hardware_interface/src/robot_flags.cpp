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

#include "kassow_kord_hardware_interface/robot_flags.hpp"

#include <cstdio>

#include "kassow_kord_hardware_interface/kord_flags.hpp"

namespace kassow_kord_hardware_interface
{
namespace
{
// A stop that a person must release. The API cannot clear it.
constexpr unsigned int PHYSICAL_STOP_SAFETY_FLAGS =
  SAFETY_FLAG_ESTOP | SAFETY_FLAG_PSTOP | SAFETY_FLAG_SSTOP;
}  // namespace

bool RobotFlags::commands_allowed() const
{
  return (motion & ~static_cast<unsigned int>(MOTION_FLAG_STANDBY)) == 0 &&
         (safety & STOP_SAFETY_FLAGS) == 0 && (button & STOP_BUTTON_FLAGS) == 0 && hw == 0 &&
         alarm == 0;
}

std::optional<ClearRequest> RobotFlags::clear_request() const
{
  // A stop button or a safety stop needs a person.
  if ((safety & PHYSICAL_STOP_SAFETY_FLAGS) || (button & STOP_BUTTON_FLAGS))
  {
    return std::nullopt;
  }
  // Only a failed device discovery during the initialization has a request. Other HW flags need
  // a person. This includes HW flag 0x10, which needs a confirmation on the pendant or the robot.
  if (hw != 0)
  {
    if (hw == HW_STATUS_DISCOVERY_FAILED && (motion & MOTION_FLAG_INIT))
    {
      return ClearRequest::CONTINUE_INIT;
    }
    return std::nullopt;
  }
  if ((motion & MOTION_FLAG_HALT) || (safety & SAFETY_FLAG_USER_CONF_REQ))
  {
    return ClearRequest::CLEAR_HALT;
  }
  if (motion & MOTION_FLAG_SUSPENDED)
  {
    return ClearRequest::UNSUSPEND;
  }
  if (decode_alarm(alarm).category == CAT_CBUN_EVENT)
  {
    return ClearRequest::CBUN_EVENT;
  }
  return std::nullopt;
}

std::string RobotFlags::to_string() const
{
  const auto hex = [](unsigned int value)
  {
    char text[16];
    std::snprintf(text, sizeof(text), "0x%X", value);
    return std::string(text);
  };
  return "motion=" + hex(motion) + " [" + motion_flags_to_string(motion) +
         "] safety=" + hex(safety) + " [" + safety_flags_to_string(safety) +
         "] button=" + hex(button) + " [" + button_flags_to_string(button) + "] hw=" + hex(hw) +
         " [" + hw_flags_to_string(hw) + "] alarm=" + hex(alarm) + " [" + alarm_to_string(alarm) +
         "]";
}

}  // namespace kassow_kord_hardware_interface
