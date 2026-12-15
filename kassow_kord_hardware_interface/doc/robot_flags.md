# Robot flags and command writing

This page describes how the hardware interface uses the status flags of the robot.
The flags decide if the driver writes motion commands.
The rules are in `RobotFlags` (`robot_flags.hpp`).
The names and the decoding are in `kord_flags.hpp`.

## Flags that the driver reads

The driver reads five values in each cycle.

| Value | Source | Meaning |
|---|---|---|
| Motion flags | `getMotionFlags()` | State of the motion controller. |
| Safety flags | `getRobotSafetyFlags()` | Stops that the safety system reports. |
| Button flags | `getButtonFlags()` | Buttons on the robot and the pendant. |
| HW flags | `getHWFlags()` | State of the IO board and the devices. |
| Alarm | `systemAlarmState()` | The most recent event of the controller. |

### Alarm layout

The alarm is one number. The kord-api function `getConditionID()` reads the wrong bits.
The driver decodes the alarm itself with `decode_alarm()`.

| Bits | Field | Values |
|---|---|---|
| 0-3 | Category | 1 safety event, 2 soft stop, 3 HW status, 4 CBun event |
| 4-7 | Context | 0x1 E-stop, 0x2 P-stop, 0x4 S-stop, 0x8 system error |
| 8-20 | Condition | A condition ID. See `handle_alarms.rst` in kord-api. |
| 21-23 | Severity | 0 recoverable, 1 latched, 2 critical |

The alarm shows one event only.
A safety event hides a CBun event until the controller clears the safety event.

## When the driver writes commands

The driver writes motion commands only when `RobotFlags::commands_allowed()` is true.
All of these conditions must be true:

- The motion flags are 0 or `STANDBY`. The robot reports 0 during `directJControl`.
- No E-stop, P-stop, S-stop or `USER_CONF_REQ` safety flag is set.
- No E-stop, P-stop, backdrive or teach button flag is set.
- The HW flags are 0.
- The alarm is 0.

If one condition is false, `write()` returns `DEACTIVATE`.
The driver stays deactivated until the next activation.

The robot reports a stop after a delay.
The driver can write some commands after the stop button is pressed.
The driver cannot prevent this.

## How the driver clears a state

`RobotFlags::clear_request()` gives the one request that clears the state.
The driver sends the request in `clean_alarms()`.
`clean_alarms()` runs at activation.

| State | Request |
|---|---|
| Motion flag `HALT` | `CLEAR_HALT` |
| Safety flag `USER_CONF_REQ` | `CLEAR_HALT` |
| Motion flag `SUSPENDED` | `UNSUSPEND` |
| Alarm category 4 (CBun event) | `CBUN_EVENT` |
| HW flag `0x100` (failed device discovery) during `INIT` | `CONTINUE_INIT` |

The driver sends a request only if the state matches.
The controller discards other requests and KORD reports `COMMAND_STATUS_LOST` after about 1 s.

These states have no request:

- An E-stop, P-stop or S-stop that is still active.
- A pressed stop button.
- HW flag `0x10`. A person must confirm on the pendant or on the robot button.
  This flag appears after the release of an E-stop or P-stop button.
- Any other HW flag.
- The motion flags `INIT`, `REINIT`, `OFFLINE` and `BACKDRIVE`.
- An alarm that is not a CBun event.

For these states, the activation fails and the log shows the flags.

### Sequence of `clean_alarms()`

1. Read the flags. Stop if the robot accepts commands or if no request applies.
2. Send the request and wait for the KORD answer.
   The answer says that KORD received the request.
   The answer does not say that the state changed.
3. Wait up to 2 s until the robot accepts commands or needs a different request.
4. Repeat, at most 4 times.

After `clean_alarms()`, `on_activate` reads the flags again.
If the robot does not accept commands, the activation fails.

## CBun event 3004

Condition 3004 is `MOVE_IN_INVALID_MOTION_STATE`.
The CBun rejects a motion command that arrives while a stop is active.
The event stays set and the CBun rejects all next commands.
The event appears after the controller clears the safety event, shortly before `STANDBY`.
The driver clears it with `CBUN_EVENT` at the next activation.

## Logging

The `logging_verbose` hardware parameter controls the info logs.
These logs show the flags on each change, the clear requests and the KORD answers.
Errors and warnings are always shown.
