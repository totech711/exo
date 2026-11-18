# Arm servo bus

`servo_bus.c` implements the direct Hiwonder/LewanSoul bus move command using
XMCLib UART writes. It does not initialize peripherals. Call it after
`cybsp_init()` has initialized the selected UART through generated configuration.

```c
bool servo_move(XMC_USIC_CH_t *uart, uint8_t servo_id,
                uint16_t position, uint16_t duration_ms);
bool servo_set_torque(XMC_USIC_CH_t *uart, uint8_t servo_id, bool enabled);
```

- IDs: 0–253. Broadcasts are deliberately excluded from this first test.
- Position: raw protocol units, 0–1000 (approximately 0–240 degrees on compatible
  servos), not PWM pulse widths. Mechanical limits can be narrower.
- Duration: milliseconds, 0–30000. The arm demo requires at least 1 ms.
- Return: `false` for invalid arguments, otherwise `true` after all bytes have
  been submitted to the UART. This is not an acknowledgement from the servo or
  confirmation that movement has finished. The last bytes may still be shifting.
- Transmission blocks for buffer/FIFO space and requires an initialized, running
  UART. Do not share this UART with logging or concurrent packet writers.

The packet is `55 55 ID 07 01 POS_L POS_H TIME_L TIME_H CHECKSUM`.
The checksum is the low byte of the bitwise complement of the sum from ID
through TIME_H. The library handles both FIFO and non-FIFO UART configurations.
The torque command is `55 55 ID 04 1F ENABLE CHECKSUM`, with ENABLE equal to
1 for torque on and 0 for torque off. The arm test enables torque for the selected
ID once, waits 10 ms, then starts its movement sequence. It implements no reads,
ID assignment, or half-duplex turnaround. The servo needs its external power supply.

The bus interface must be electrically compatible with the XMC board, with a
shared ground and an appropriate servo power supply. Servo feedback uses the
same signal wire; receiving replies later requires an interface that releases
the line. This TX-only test sends torque and move commands, which require no replies.

Protocol: [Hiwonder bus servo documentation](https://wiki.hiwonder.com/projects/ROS-Robot-Control-Board/en/latest/docs/3_RosRobot_Controller_Program_Analysis.html#hiwonder-bus-servo-communication-protocol).
The unmodified Python implementation, wrapper, README, MIT license, exact
revision and file hashes are in [reference/](reference/SOURCE.md). Python is only
a reference and is excluded from firmware source discovery via `.cyignore`.

# Selecting the demo

For a fresh clone, follow [automatic workspace setup](../context/commands.md).
Select **Exo: Launch (JLink)** in the generated local workspace to build and debug
using this computer's detected tools.

`main.c` remains the only entry point. It calls `cybsp_init()` once, then either
calls `hand_run()` from `modules/hand.c` (default) or `arm_run()` from `modules/arm.c`.
Select the demo using the `DEMO` build setting; no source edits are needed.

```sh
make build DEMO=hand
```

To build and flash the hand demo with the board connected:

```sh
make program DEMO=hand
```

Set `HAND_DURATION_MS ?= 2000` in `Makefile` to choose the hand's transition
duration in milliseconds (20–60000). Each transition to rock, paper or scissors
uses that duration, with no added hold. All five fingers interpolate together
using 20 ms delay steps; the final step is shortened if necessary. PWM remains
50 Hz. Timing includes small software overhead and PWM update latency; physical
servos may lag behind their requested targets. This replaces `step_size` in
`modules/hand.c`. Save and rebuild through VS Code, or use:

```sh
make program DEMO=hand HAND_DURATION_MS=2000
```

For the arm, configure **USIC1 channel 0 as UART**, with **P2.14 ALT2
(`U1C0.DOUT0`)** as TX, **115200 baud, 8 data bits, no parity, 1 stop bit**, and no
hardware flow control. `CAN.N4_TXD` is a different alternate function and will
not transmit UART packets. See the [Infineon pin table](https://documentation.infineon.com/xmc4000/docs/qlo1764774603249).
Generate and synchronize `design.modus`; the configuration currently in this
checkout only sets up the debug UART, not this arm channel. No manual UART or
GPIO initialization is added by this code.

The arm defaults to `XMC_UART1_CH0`, servo ID6, and a 2000 ms movement duration.
Supply two verified targets as `ARM_POSITION_A` and `ARM_POSITION_B` when building.
There are no default positions: an arm build without both values fails with an
explanation. For example, **only if 500 and 510 are verified for your assembly**:

```sh
make build DEMO=arm ARM_POSITION_A=500 ARM_POSITION_B=510
```

To build and flash the arm demo, use `make program` with the same settings:

```sh
make program DEMO=arm ARM_POSITION_A=500 ARM_POSITION_B=510
```

Replace the example positions with verified values before programming. Run these
commands from the project folder in a terminal with ModusToolbox tools available.
In VS Code, a build or debug task that invokes `make` must receive the same `DEMO`
and arm settings, or it will use the default hand demo. You can also change
`DEMO ?= hand` and add `ARM_POSITION_A` / `ARM_POSITION_B` defaults in the Makefile
if you want ordinary build/program tasks to use your chosen test without arguments.

These example values are 2.4 degrees apart. They are not verified for this arm,
and the first move from the current pose to A could be much larger. Verify that
first path as well as both endpoints. A and B are two angular targets for the
same servo, not X and Y coordinates. The midpoint is `(A + B) / 2`, rounded down
to an integer protocol unit. With the default `ARM_DURATION_MS=2000`, the test is:

| Target | Travel time | Hold after travel |
| --- | --- | --- |
| A, once at startup | 2 seconds | 1 second |
| Midpoint | 2 seconds | 1 second |
| B | 2 seconds | 1 second |
| Midpoint | 2 seconds | 1 second |
| A | 2 seconds | 1 second |
| B | 1 second | 1 second |
| A | 1 second | 2 seconds |

It then repeats from the midpoint. The last two moves use half the configured
travel duration, rounded up to at least 1 ms. All targets stay within the A/B
interval, including when A is greater than B. The servo performs smooth travel
internally; the delays allow each move to finish and create observable holds.
No wider angle range is chosen automatically.

Cartesian X/Y/Z describes the gripper's location in space. Reaching a Cartesian
target requires coordinating multiple joint angles using the arm's link lengths,
joint axes, offsets and limits (inverse kinematics). This first test addresses
only `ARM_SERVO_ID`; it does not implement Cartesian control. For that, use the
inverse kinematics demo below.

# Inverse kinematics demo

`DEMO=ik` moves servos 6 (base), 5 (shoulder) and 4 (elbow) to an X/Y/Z target
typed into a serial terminal. It uses the same arm UART as `DEMO=arm`. At startup
it moves the wrist (servo 3) to `ARM_WRIST_UNITS_STRAIGHT` and holds it there;
servos 6, 5 and 4 stay where they are until the first target.

```sh
make program DEMO=ik
```

Open the board's USB serial port at 115200 baud, 8N1 (for example
`screen /dev/tty.usbmodem* 115200`). The terminal accepts:

| Input | Meaning |
| --- | --- |
| `x y z` | Target in mm. Origin is the shoulder pivot, +x forward, +z up |
| `p r theta phi` | Target in polar form: mm, azimuth deg, elevation deg |
| `?` | Help, reach and joint angle ranges |

Each target is converted to polar coordinates (`kin_cartesian_to_polar()`).
The base follows the azimuth theta, and the shoulder and elbow are solved from r
and the elevation phi using the two link lengths. Elbow-up is tried first, then
elbow-down. Targets outside the reach or a servo's 0–1000 range are rejected
without moving. Each move takes `ARM_IK_MOVE_MS` (1000 ms by default).

`modules/arm_config.h` holds the link lengths, servo IDs and calibration. The
lengths are placeholders: measure servo 5's axis to servo 4's axis
(`ARM_UPPER_ARM_MM`) and servo 4's axis to the tool point with the wrist
straight (`ARM_FOREARM_MM`). Then calibrate each joint:

1. Find the servo positions where the base faces forward, the upper arm points
   straight up, and the forearm is in line with the upper arm. Set
   `ARM_BASE_UNITS_FORWARD`, `ARM_SHOULDER_UNITS_VERTICAL` and
   `ARM_ELBOW_UNITS_STRAIGHT` to them.
2. Enter a target such as `100 0 100`. If a joint moves the wrong way, flip its
   `_DIR` between `1` and `-1`.
3. Narrow `_UNITS_MIN` / `_UNITS_MAX` for any joint that would hit the frame or
   the table before reaching 0 or 1000.

Optional build settings: `ARM_SERVO_ID`, `ARM_DURATION_MS`, and `ARM_UART` (an
XMCLib channel or generated hardware alias). Keep the same settings on build,
program and debug invocations that may rebuild the firmware. `DEMO=hand` selects
the hand again; switching modes changes compiler defines. Generated board
initialization still initializes every peripheral enabled in Device Configurator,
including the hand PWM timers in the current configuration.

TX alone cannot discover IDs or verify position. ID6 is the team's reported
connection point; the upstream wrapper's mapping of 1–6 to gripper, wrist,
outer elbow, inner elbow, shoulder and base remains unverified for this arm.
First verify one ID physically before coordinating multiple servos.

# Troubleshooting

If the arm does not move, first confirm that execution reaches `arm_run()` after
continuing past the debugger's stop at `main`. Then verify that the generated
configuration starts USIC1 channel 0 in UART mode and routes its TX to P2.14
ALT2. The debug UART on P1.4/P1.5 does not configure that arm channel.

With a logic analyzer at P2.14, decoding at 115200 baud, 8N1, an ID6 test using
A=500, B=510 and duration=2000 starts by sending:

```text
55 55 06 04 1F 01 D5          torque enable, once
55 55 06 07 01 F4 01 D0 07 25 target A
55 55 06 07 01 F9 01 D0 07 20 midpoint
55 55 06 07 01 FE 01 D0 07 1B target B
```

If those bytes are present at the servo signal connector but there is still no
movement, check the servo's external supply, common ground, bus interface,
actual ID, model/protocol, and position-control mode. A successful software write
does not confirm receipt. The small example A/B difference is only 2.4 degrees.

Changing the commanded position incrementally still produces absolute targets.
Moving relative to the measured current position requires readback, which this
TX-only implementation does not provide. The move-duration field already lets
the servo interpolate between targets.

# Host checks

```sh
python3 tests/run_tests.py
```

These checks use a host C compiler and UART stubs. They verify known packet
bytes, field bounds, rejection without transmission, FIFO backpressure, and
two movement cycles, including holds, faster travel, reversed endpoints and
integer midpoint rounding. They do not exercise
real hardware. Hand checks additionally cover transition duration, intermediate
pulse widths, endpoints, gesture order and CCU4 shadow transfers, including a
duration not divisible by 20 ms. Kinematics checks cover the X/Y/Z to polar
conversion, the straight-up reference pose, an inverse/forward round trip across
the workspace, reach and servo-range rejections, the elbow-down fallback and the
reported angle ranges. Test sources are excluded from firmware discovery.
