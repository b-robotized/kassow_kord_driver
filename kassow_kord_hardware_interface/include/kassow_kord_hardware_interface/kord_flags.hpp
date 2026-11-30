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

#ifndef KASSOW_KORD_HARDWARE_INTERFACE__KORD_FLAGS_HPP_
#define KASSOW_KORD_HARDWARE_INTERFACE__KORD_FLAGS_HPP_

#include <cstdint>
#include <string>

namespace kassow_kord_hardware_interface
{
// Copy of the kord-api 3.0.2 protocol enums. Keep the names and values the same.
enum EMotionFlags : unsigned int
{
  MOTION_FLAG_STANDBY = 1,
  MOTION_FLAG_TRACKING = 2,
  MOTION_FLAG_TERMINATED = 4,
  MOTION_FLAG_HALT = 8,
  MOTION_FLAG_SYNC = 16,
  MOTION_FLAG_SUSPENDED = 32,
  MOTION_FLAG_OFFLINE = 64,
  MOTION_FLAG_INIT = 128,
  MOTION_FLAG_REINIT = 256,
  MOTION_FLAG_BACKDRIVE = 512,
  MOTION_FLAG_PAUSED = 1024,
  MOTION_FLAG_MAINTENANCE = 2048,
  MOTION_FLAG_VELOCITYCTL = 4096,
  MOTION_FLAG_ARTOACTIVE = 8192
};

enum ESafetyFlags : unsigned int
{
  SAFETY_FLAG_UPDATE = 1,
  SAFETY_FLAG_ESTOP = 2,
  SAFETY_FLAG_PSTOP = 4,
  SAFETY_FLAG_SSTOP = 8,
  SAFETY_FLAG_USER_CONF_REQ = 16
};

enum EButtonFlags : unsigned int
{
  BUTTONS_FLAG_ESTOP = 0x01,
  BUTTONS_FLAG_PSTOP = 0x02,
  BUTTONS_FLAG_TOGGLE = 0x04,
  BUTTONS_FLAG_BACKDRIVE = 0x08,
  BUTTONS_FLAG_TEACH = 0x10
};

enum EHWFlags : unsigned int
{
  HW_STAT_LOW_VOLTAGE_AFTER_RELAY_DETECTED = 0x01,
  HW_STAT_INIT_BLOCKED = 0x02,
  HW_STAT_INIT_RUID_MISMATCH = 0x04,
  HW_STAT_HARD_FAULT = 0x08,
  // Not in kord-api. The IO board waits for a user command to start the initialization again.
  HW_STAT_INIT_WAITING_FOR_COMMAND = 0x10,
  HW_STATUS_DISCOVERY_FAILED = 0x0100,
  HW_STATUS_ERROR_BITS_SET = 0x0200,
  HW_STATUS_DEVICE_DISABLED = 0x0400,
  HW_STATUS_LOW_VOLTAGE = 0x0800,
  HW_STATUS_IOB_INIT_TIMEOUT = 0x1000,
  HW_STATUS_SYNC_INIT_TIMEOUT = 0x2000,
  HW_STATUS_IOB_ESTOP_STALL = 0x4000,
  HW_STATUS_IOB_PSTOP_STALL = 0x8000
};

enum ESystemAlarmCategory : unsigned int
{
  CAT_SAFETY_EVENT = 0x01,
  CAT_SOFT_STOP_EVENT = 0x02,
  CAT_HW_STAT = 0x03,
  CAT_CBUN_EVENT = 0x04
};

enum ESystemAlarmContext : unsigned int
{
  CNTXT_ESTOP = 0x01,
  CNTXT_PSTOP = 0x02,
  CNTXT_SSTOP = 0x04,
  CNTXT_SYSERR = 0x08
};

// Motion flags that are normal while the hardware is active.
// Any other motion flag deactivates it.
constexpr unsigned int ALLOWED_MOTION_FLAGS = MOTION_FLAG_STANDBY | MOTION_FLAG_TRACKING;
// Safety and button flags that deactivate the hardware. Any HW flag deactivates it.
constexpr unsigned int STOP_SAFETY_FLAGS =
  SAFETY_FLAG_ESTOP | SAFETY_FLAG_PSTOP | SAFETY_FLAG_SSTOP | SAFETY_FLAG_USER_CONF_REQ;
constexpr unsigned int STOP_BUTTON_FLAGS =
  BUTTONS_FLAG_ESTOP | BUTTONS_FLAG_PSTOP | BUTTONS_FLAG_BACKDRIVE | BUTTONS_FLAG_TEACH;

// Fields of the system alarm state. The kord-api getConditionID() reads the wrong bits.
struct AlarmState
{
  uint32_t category;   // Bits 0-3. A number, not a bit flag.
  uint32_t context;    // Bits 4-7. A set of bit flags.
  uint32_t condition;  // Bits 8-20.
  uint32_t severity;   // Bits 21-23. 0 recoverable, 1 latched, 2 critical.
};

constexpr AlarmState decode_alarm(uint32_t alarm)
{
  return {alarm & 0xFu, (alarm >> 4) & 0xFu, (alarm >> 8) & 0x1FFFu, (alarm >> 21) & 0x7u};
}

// The functions below return the names of the set bits. Each name is followed by a space.
std::string motion_flags_to_string(unsigned int flags);
std::string safety_flags_to_string(unsigned int flags);
std::string button_flags_to_string(unsigned int flags);
std::string hw_flags_to_string(unsigned int flags);
// Category, context, condition and severity as text.
std::string alarm_to_string(uint32_t alarm);

}  // namespace kassow_kord_hardware_interface

#endif  // KASSOW_KORD_HARDWARE_INTERFACE__KORD_FLAGS_HPP_
