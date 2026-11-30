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

#include "kassow_kord_hardware_interface/kord_flags.hpp"

#include <cstdio>
#include <iterator>

namespace kassow_kord_hardware_interface
{
namespace
{
struct FlagName
{
  unsigned int bit;
  const char * name;
};

constexpr FlagName MOTION_NAMES[] = {
  {MOTION_FLAG_STANDBY, "STANDBY"},
  {MOTION_FLAG_TRACKING, "TRACKING"},
  {MOTION_FLAG_TERMINATED, "TERMINATED"},
  {MOTION_FLAG_HALT, "HALT"},
  {MOTION_FLAG_SYNC, "SYNC"},
  {MOTION_FLAG_SUSPENDED, "SUSPENDED"},
  {MOTION_FLAG_OFFLINE, "OFFLINE"},
  {MOTION_FLAG_INIT, "INIT"},
  {MOTION_FLAG_REINIT, "REINIT"},
  {MOTION_FLAG_BACKDRIVE, "BACKDRIVE"},
  {MOTION_FLAG_PAUSED, "PAUSED"},
  {MOTION_FLAG_MAINTENANCE, "MAINTENANCE"},
  {MOTION_FLAG_VELOCITYCTL, "VELOCITYCTL"},
  {MOTION_FLAG_ARTOACTIVE, "ARTOACTIVE"}};

constexpr FlagName SAFETY_NAMES[] = {
  {SAFETY_FLAG_UPDATE, "UPDATE"},
  {SAFETY_FLAG_ESTOP, "ESTOP"},
  {SAFETY_FLAG_PSTOP, "PSTOP"},
  {SAFETY_FLAG_SSTOP, "SSTOP"},
  {SAFETY_FLAG_USER_CONF_REQ, "USER_CONF_REQ"}};

constexpr FlagName BUTTON_NAMES[] = {
  {BUTTONS_FLAG_ESTOP, "ESTOP"},
  {BUTTONS_FLAG_PSTOP, "PSTOP"},
  {BUTTONS_FLAG_TOGGLE, "TOGGLE"},
  {BUTTONS_FLAG_BACKDRIVE, "BACKDRIVE"},
  {BUTTONS_FLAG_TEACH, "TEACH"}};

constexpr FlagName HW_NAMES[] = {
  {HW_STAT_LOW_VOLTAGE_AFTER_RELAY_DETECTED, "STAT_LOW_VOLTAGE_AFTER_RELAY_DETECTED"},
  {HW_STAT_INIT_BLOCKED, "STAT_INIT_BLOCKED"},
  {HW_STAT_INIT_RUID_MISMATCH, "STAT_INIT_RUID_MISMATCH"},
  {HW_STAT_HARD_FAULT, "STAT_HARD_FAULT"},
  {HW_STAT_INIT_WAITING_FOR_COMMAND, "STAT_INIT_WAITING_FOR_COMMAND"},
  {HW_STATUS_DISCOVERY_FAILED, "STATUS_DISCOVERY_FAILED"},
  {HW_STATUS_ERROR_BITS_SET, "STATUS_ERROR_BITS_SET"},
  {HW_STATUS_DEVICE_DISABLED, "STATUS_DEVICE_DISABLED"},
  {HW_STATUS_LOW_VOLTAGE, "STATUS_LOW_VOLTAGE"},
  {HW_STATUS_IOB_INIT_TIMEOUT, "STATUS_IOB_INIT_TIMEOUT"},
  {HW_STATUS_SYNC_INIT_TIMEOUT, "STATUS_SYNC_INIT_TIMEOUT"},
  {HW_STATUS_IOB_ESTOP_STALL, "STATUS_IOB_ESTOP_STALL"},
  {HW_STATUS_IOB_PSTOP_STALL, "STATUS_IOB_PSTOP_STALL"}};

constexpr FlagName CONTEXT_NAMES[] = {
  {CNTXT_ESTOP, "ESTOP"}, {CNTXT_PSTOP, "PSTOP"}, {CNTXT_SSTOP, "SSTOP"}, {CNTXT_SYSERR, "SYSERR"}};

constexpr const char * CATEGORY_NAMES[] = {
  "NONE", "SAFETY_EVENT", "SOFT_STOP_EVENT", "HW_STAT", "CBUN_EVENT"};

constexpr const char * SEVERITY_NAMES[] = {"RECOVERABLE", "LATCHED", "CRITICAL"};

struct ConditionName
{
  uint32_t category;
  uint32_t condition;
  const char * name;
};

// From handle_alarms.rst, with 3004 from the KORD support. Some IDs repeat in the docs for
// different categories, so the lookup uses both values.
constexpr ConditionName CONDITION_NAMES[] = {
  {CAT_SAFETY_EVENT, 1001, "EXTERNAL_ESTOP_ACTIVATED"},
  {CAT_SAFETY_EVENT, 1002, "IOB_NOT_RESPONDING"},
  {CAT_SAFETY_EVENT, 1003, "JBS_NOT_RESPONDING"},
  {CAT_SAFETY_EVENT, 1004, "JREF_X_SENSOR_POSITION_SPAN"},
  {CAT_SAFETY_EVENT, 1005, "JREF_POSITION_DELTA_SPAN"},
  {CAT_SAFETY_EVENT, 1006, "JRATED_SPEED_EXCEEDED"},
  {CAT_SAFETY_EVENT, 1007, "JRATED_TORQUE_EXCEEDED"},
  {CAT_SAFETY_EVENT, 1008, "JHOLD_TORQUE_EXCEEDED"},
  {CAT_SAFETY_EVENT, 1009, "JBRATED_TEMP_EXCEEDED"},
  {CAT_SAFETY_EVENT, 1010, "JTORQUE_DEVIATION_EXCEEDED"},
  {CAT_SAFETY_EVENT, 1011, "MODEL_X_TRJ_REFJ_SSPAN_EXC"},
  {CAT_SAFETY_EVENT, 1012, "MODEL_X_TRJ_REFW_SSPAN_EXC"},
  {CAT_SAFETY_EVENT, 1013, "FRAME_SPEED_LIMIT_EXC"},
  {CAT_SAFETY_EVENT, 2001, "EXTERNAL_PSTOP_ACTIVATED"},
  {CAT_SOFT_STOP_EVENT, 2001, "MODEL_INVALID_STATE"},
  {CAT_SOFT_STOP_EVENT, 2002, "MODEL_JVELOCITY_LIMITS_EXC"},
  {CAT_SOFT_STOP_EVENT, 2003, "MODEL_JTORQUE_LIMITS_EXC"},
  {CAT_SOFT_STOP_EVENT, 2004, "MODEL_JSDTORQUE_LIMITS_EXC"},
  {CAT_SOFT_STOP_EVENT, 2005, "MODEL_JPOS_LIMITS_VIOLATION_EST"},
  // The docs list 3001 as a soft stop. It is also reported as a CBun event.
  {CAT_SOFT_STOP_EVENT, 3001, "CBUN_KORD_BAD_CONN_QUALITY"},
  {CAT_CBUN_EVENT, 3001, "CBUN_KORD_BAD_CONN_QUALITY"},
  {CAT_CBUN_EVENT, 3002, "INFEASIBLE_MOVE_COMMAND"},
  {CAT_CBUN_EVENT, 3003, "CBUN_KORD_COMM_ERROR"},
  {CAT_CBUN_EVENT, 3004, "MOVE_IN_INVALID_MOTION_STATE"}};

template <size_t N>
std::string flag_names(unsigned int flags, const FlagName (&table)[N])
{
  std::string names;
  for (const auto & [bit, name] : table)
  {
    if (flags & bit)
    {
      names += std::string(name) + " ";
      flags &= ~bit;
    }
  }
  // Bits that kord-api does not document.
  if (flags != 0)
  {
    char unknown[24];
    std::snprintf(unknown, sizeof(unknown), "UNKNOWN 0x%X ", flags);
    names += unknown;
  }
  return names;
}
}  // namespace

std::string motion_flags_to_string(unsigned int flags)
{
  return flags == 0 ? "NONE" : flag_names(flags, MOTION_NAMES);
}

std::string safety_flags_to_string(unsigned int flags) { return flag_names(flags, SAFETY_NAMES); }

std::string button_flags_to_string(unsigned int flags) { return flag_names(flags, BUTTON_NAMES); }

std::string hw_flags_to_string(unsigned int flags) { return flag_names(flags, HW_NAMES); }

std::string alarm_to_string(uint32_t alarm)
{
  if (alarm == 0)
  {
    return "NONE";
  }
  const AlarmState state = decode_alarm(alarm);
  std::string text = state.category < std::size(CATEGORY_NAMES) ? CATEGORY_NAMES[state.category]
                                                                : "UNKNOWN_CATEGORY";
  text += " " + flag_names(state.context, CONTEXT_NAMES);

  const char * condition = nullptr;
  for (const auto & entry : CONDITION_NAMES)
  {
    if (entry.category == state.category && entry.condition == state.condition)
    {
      condition = entry.name;
      break;
    }
  }
  char id[16];
  std::snprintf(id, sizeof(id), "(%u) ", state.condition);
  text += std::string(condition ? condition : "UNKNOWN_CONDITION") + id;
  text += state.severity < std::size(SEVERITY_NAMES) ? SEVERITY_NAMES[state.severity] : "UNKNOWN";
  return text;
}

}  // namespace kassow_kord_hardware_interface
