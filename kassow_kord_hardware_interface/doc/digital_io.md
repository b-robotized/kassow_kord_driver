# Digital inputs and outputs

This page lists the digital ports of the robot and their bits.
KORD reports the inputs and the outputs as two 64-bit values.
The `bit_index` of a port in `kassow_kord.ros2_control.xacro` is its bit in one of these values.

The bits are the ones of kord-api 3.1.0 (`kord/io/IO.h` in kord-protocol).
Other versions can use different bits. Version 4.0.0 has a different order.
Compare the bits when you update kord-api.

## Outputs

The driver reads the outputs with `getDigitalOutput()`.
The same bits are used to set them.

| Bits | Ports | Interfaces | Available |
|---|---|---|---|
| 0-3 | `RELAY_1` - `RELAY_4` | command, state | always |
| 4-11 | `DO_1` - `DO_8` | command, state | always |
| 12-15 | `TB_1` - `TB_4` | command, state | always |
| 16-19 | Safe outputs SDO 1-4 | none | not in the driver |
| 20-21 | Tool power supplies 1-2 | none | not in the driver |
| 22-23 | Not used | | |
| 24-27 | `TB_5` - `TB_8` | command, state | always |
| 28-31 | Not used | | |
| 32-39 | `DO_9` - `DO_16` | command, state | `edge_io_board` |
| 40-43 | Safe outputs SDO 5-8 | none | not in the driver |
| 44-63 | Not used | | |

## Inputs

The driver reads the inputs with `getDigitalInput()`.

| Bits | Ports | Interfaces | Available |
|---|---|---|---|
| 0-15 | `DI_1` - `DI_16` | state | always |
| 16-19 | `SDI_1` - `SDI_4` (safe inputs) | state | always |
| 20-31 | `SDI_5` - `SDI_16` (safe inputs) | state | `edge_io_board` |
| 32-47 | `DI_17` - `DI_32` | state | `edge_io_board` |
| 48-63 | Not used | | |

## Edge IO board

The ports of the Edge IO board are off by default. To use them:

1. Start the launch file with `edge_io_board:=true`.
2. Uncomment the Edge ports of `kassow_gpio_controller` in `kassow_kord_controllers.yaml`.

Do both steps. The controller does not activate if the file lists a port that is not in the robot description.

The Edge IO board has no relays.
`DO_1` - `DO_16` and `DI_1` - `DI_16` are the same pins.
The robot sets an output only if its pin is configured as an output.

## Robot requirements

- KORD CBun 3.1.0 or later. Older versions report `TB_1` - `TB_4` on bits 16-19, so the driver shows wrong states for these outputs.
- `TB_5` - `TB_8` also need a tool board with 8 outputs. Without it they read 0 and a command has no effect.

On a tool board with 8 outputs, `TB_5` and `TB_6` are the ports of the tool power supplies 1 and 2.
A command to these outputs can switch off the tool.
