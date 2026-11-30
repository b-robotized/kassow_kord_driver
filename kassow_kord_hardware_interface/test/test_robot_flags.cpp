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
#include "kassow_kord_hardware_interface/robot_flags.hpp"

using namespace kassow_kord_hardware_interface;  // NOLINT(build/namespaces)

// The flag values below come from E-stop tests on a real robot.

TEST(RobotFlags, running_when_everything_is_clear)
{
  EXPECT_TRUE(RobotFlags{}.commands_allowed());  // motion 0 during directJControl
  EXPECT_FALSE(RobotFlags{}.clear_request());

  RobotFlags standby;
  standby.motion = MOTION_FLAG_STANDBY;
  standby.safety = SAFETY_FLAG_UPDATE;  // set in normal operation
  EXPECT_TRUE(standby.commands_allowed());
}

TEST(RobotFlags, tracking_and_other_motion_flags_stop)
{
  for (const unsigned int motion :
       {MOTION_FLAG_TRACKING, MOTION_FLAG_PAUSED, MOTION_FLAG_BACKDRIVE, MOTION_FLAG_OFFLINE})
  {
    RobotFlags flags;
    flags.motion = motion;
    EXPECT_FALSE(flags.commands_allowed()) << motion;
  }
}

TEST(RobotFlags, estop_pressed_needs_a_person)
{
  RobotFlags flags;
  flags.motion = MOTION_FLAG_HALT;
  flags.safety = SAFETY_FLAG_UPDATE | SAFETY_FLAG_ESTOP;
  flags.button = BUTTONS_FLAG_ESTOP;
  flags.alarm = 0x3E911;
  EXPECT_FALSE(flags.commands_allowed());
  EXPECT_FALSE(flags.clear_request());
}

TEST(RobotFlags, waiting_for_confirmation_after_estop_release_needs_a_person)
{
  RobotFlags flags;
  flags.motion = MOTION_FLAG_INIT;
  flags.safety = SAFETY_FLAG_UPDATE;
  flags.hw = HW_STAT_INIT_WAITING_FOR_COMMAND;
  flags.alarm = 0x3E901;
  EXPECT_FALSE(flags.commands_allowed());
  EXPECT_FALSE(flags.clear_request());

  // After the confirmation the robot initializes. The API cannot speed this up.
  flags.hw = 0;
  EXPECT_FALSE(flags.commands_allowed());
  EXPECT_FALSE(flags.clear_request());
}

TEST(RobotFlags, cbun_event_after_initialization)
{
  RobotFlags flags;
  flags.motion = MOTION_FLAG_STANDBY;
  flags.safety = SAFETY_FLAG_UPDATE;
  flags.alarm = 0xBBC04;  // 3004 MOVE_IN_INVALID_MOTION_STATE
  EXPECT_FALSE(flags.commands_allowed());
  EXPECT_EQ(flags.clear_request(), ClearRequest::CBUN_EVENT);
}

TEST(RobotFlags, pstop_alarm_needs_a_person_while_the_stop_flag_is_set)
{
  RobotFlags flags;
  flags.motion = MOTION_FLAG_HALT;
  flags.safety = SAFETY_FLAG_UPDATE | SAFETY_FLAG_PSTOP;
  flags.alarm = 0x3F221;  // 1010 JTORQUE_DEVIATION_EXCEEDED
  EXPECT_FALSE(flags.commands_allowed());
  EXPECT_FALSE(flags.clear_request());

  // The stop flag is gone, the halt remains.
  flags.safety = SAFETY_FLAG_UPDATE;
  EXPECT_EQ(flags.clear_request(), ClearRequest::CLEAR_HALT);
}

TEST(RobotFlags, halt_suspend_and_user_confirmation)
{
  RobotFlags halt;
  halt.motion = MOTION_FLAG_HALT;
  EXPECT_EQ(halt.clear_request(), ClearRequest::CLEAR_HALT);

  RobotFlags suspended;
  suspended.motion = MOTION_FLAG_SUSPENDED;
  EXPECT_EQ(suspended.clear_request(), ClearRequest::UNSUSPEND);

  RobotFlags confirmation;
  confirmation.motion = MOTION_FLAG_INIT;
  confirmation.safety = SAFETY_FLAG_UPDATE | SAFETY_FLAG_USER_CONF_REQ;
  EXPECT_FALSE(confirmation.commands_allowed());
  EXPECT_EQ(confirmation.clear_request(), ClearRequest::CLEAR_HALT);
}

TEST(RobotFlags, failed_device_discovery_during_initialization)
{
  RobotFlags flags;
  flags.motion = MOTION_FLAG_INIT;
  flags.hw = HW_STATUS_DISCOVERY_FAILED;
  EXPECT_FALSE(flags.commands_allowed());
  EXPECT_EQ(flags.clear_request(), ClearRequest::CONTINUE_INIT);

  // CONTINUE_INIT is only for the initialization.
  flags.motion = MOTION_FLAG_STANDBY;
  EXPECT_FALSE(flags.clear_request());

  // Other HW flags need a person, also together with a failed discovery.
  flags.motion = MOTION_FLAG_INIT;
  flags.hw = HW_STATUS_DISCOVERY_FAILED | HW_STATUS_ERROR_BITS_SET;
  EXPECT_FALSE(flags.clear_request());
  flags.hw = HW_STAT_HARD_FAULT;
  EXPECT_FALSE(flags.clear_request());
}

TEST(RobotFlags, other_alarm_categories_stop_without_request)
{
  RobotFlags flags;
  flags.alarm = (2001u << 8) | CAT_SOFT_STOP_EVENT;
  EXPECT_FALSE(flags.commands_allowed());
  EXPECT_FALSE(flags.clear_request());
}

TEST(RobotFlags, to_string)
{
  RobotFlags flags;
  flags.motion = MOTION_FLAG_HALT;
  flags.safety = SAFETY_FLAG_UPDATE | SAFETY_FLAG_ESTOP;
  flags.alarm = 0x3E911;
  EXPECT_THAT(
    flags.to_string(),
    ::testing::AllOf(
      ::testing::HasSubstr("motion=0x8 [HALT ]"),
      ::testing::HasSubstr("safety=0x3 [UPDATE ESTOP ]"),
      ::testing::HasSubstr("alarm=0x3E911 [SAFETY_EVENT ESTOP EXTERNAL_ESTOP_ACTIVATED(1001)")));
}
