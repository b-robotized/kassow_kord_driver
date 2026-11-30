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

#include <gmock/gmock.h>

#include "kassow_kord_hardware_interface/kord_flags.hpp"

using namespace kassow_kord_hardware_interface;  // NOLINT(build/namespaces)

TEST(KordFlags, decode_alarm)
{
  const AlarmState estop = decode_alarm(0x3E911);
  EXPECT_EQ(estop.category, CAT_SAFETY_EVENT);
  EXPECT_EQ(estop.context, CNTXT_ESTOP);
  EXPECT_EQ(estop.condition, 1001u);
  EXPECT_EQ(estop.severity, 0u);

  const AlarmState pstop = decode_alarm(0x3F221);
  EXPECT_EQ(pstop.context, CNTXT_PSTOP);
  EXPECT_EQ(pstop.condition, 1010u);

  const AlarmState cbun = decode_alarm(0xBBC04);
  EXPECT_EQ(cbun.category, CAT_CBUN_EVENT);
  EXPECT_EQ(cbun.condition, 3004u);

  // Severity is in bits 21-23.
  EXPECT_EQ(decode_alarm(0x2u << 21).severity, 2u);
}

TEST(KordFlags, alarm_to_string)
{
  using ::testing::HasSubstr;
  EXPECT_EQ(alarm_to_string(0), "NONE");
  EXPECT_THAT(alarm_to_string(0x3E911), HasSubstr("EXTERNAL_ESTOP_ACTIVATED(1001)"));
  EXPECT_THAT(alarm_to_string(0x3F221), HasSubstr("JTORQUE_DEVIATION_EXCEEDED(1010)"));
  EXPECT_THAT(alarm_to_string(0xBBC04), HasSubstr("MOVE_IN_INVALID_MOTION_STATE(3004)"));
  // The same ID has a different name in each category.
  EXPECT_THAT(alarm_to_string((2001u << 8) | 0x21), HasSubstr("EXTERNAL_PSTOP_ACTIVATED"));
  EXPECT_THAT(
    alarm_to_string((2001u << 8) | CAT_SOFT_STOP_EVENT), HasSubstr("MODEL_INVALID_STATE"));
}

TEST(KordFlags, flag_names)
{
  EXPECT_EQ(motion_flags_to_string(0), "NONE");
  EXPECT_EQ(motion_flags_to_string(MOTION_FLAG_STANDBY), "STANDBY ");
  EXPECT_EQ(hw_flags_to_string(HW_STAT_INIT_WAITING_FOR_COMMAND), "STAT_INIT_WAITING_FOR_COMMAND ");
  EXPECT_EQ(safety_flags_to_string(1u << 10), "UNKNOWN 0x400 ");
}
