# Arm servo bus

`servo_bus.c` implements the direct Hiwonder/LewanSoul bus move command using
XMCLib UART writes. It does not initialize peripherals. Call it after
`cybsp_init()` has initialized the selected UART through generated configuration.

```c
bool servo_move(XMC_USIC_CH_t *uart, uint8_t servo_id,
                uint16_t position, uint16_t duration_ms);
bool servo_move_wait(XMC_USIC_CH_t *uart, uint8_t servo_id,
                     uint16_t position, uint16_t duration_ms);
bool servo_start_queued(XMC_USIC_CH_t *uart);
bool servo_set_torque(XMC_USIC_CH_t *uart, uint8_t servo_id, bool enabled);
```

- Individual move/torque IDs: 0–253. `servo_start_queued()` broadcasts only the
  group start command to ID 254; it starts all pending moves on this bus.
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

Queued moves use command 7 instead of 1; the checksum is recomputed. After all
targets are queued, `servo_start_queued()` sends `55 55 FE 03 0B F3` (command 11).
These commands match the bundled LewanSoul Python reference. Hardware must
support MOVE_TIME_WAIT_WRITE and MOVE_START for coordinated IK motion.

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

`DEMO=ik` moves servos 6 (base), 5 (shoulder) and 4 (elbow) to a Cartesian or polar target
typed into a serial terminal, while servo 3 compensates for forearm pitch to
keep the hand level in either a forward- or backward-facing orientation. Servo
2 uses roll 0° or 180°, respectively, to keep the palm down at the destination.
It uses the same arm UART as `DEMO=arm`. Startup enables
torque on servos 2–6 without sending a position target. The initial
pose is not measured; leveling can only be established at the first valid target.

The target is the center of **servo 3's wrist axis**. The origin has XY at
servo 6's rotation center and Z at servo 5's rotation-center height; the model
assumes the shoulder lies on the base axis. Replacing servo 1's gripper with the robotic hand does not change
this target point. Palm/fingertip offsets are separate from this position model.
The leveling model uses the team's measured pitch and palm-roll conventions.

```sh
make program DEMO=ik
```

Set `IK_INPUT_MODE ?= polar` in `Makefile` to start with plain `r theta phi` triples,
or leave it at `cartesian` (the default) for plain `x y z` triples. You can also
override it when building/programming:

```sh
make program DEMO=ik IK_INPUT_MODE=polar
```

In polar mode, `150 0 30` means a wrist axis 150 mm from the shoulder, at zero
azimuth and 30 degrees above horizontal. `r` is the full 3D distance from the
shoulder; theta is measured from +x toward +y, and phi above the horizontal
plane. Both input angles are degrees. Enter `c` or `p` on its own to switch
between Cartesian and polar input immediately, without moving any servos.
Uppercase `C`/`P` also works. The terminal confirms the new mode, and `?` shows
the current mode. Runtime selection lasts until reset; the Makefile setting
chooses the startup mode and requires rebuilding/flashing when changed.

Open the board's USB serial port at 115200 baud, 8N1 (for example
`screen /dev/tty.usbmodem* 115200`). The terminal accepts:

| Input | Meaning |
| --- | --- |
| `c` / `p` | Switch to Cartesian / polar input without moving |
| `x y z` | In Cartesian mode: target in mm. Origin is the shoulder pivot, +x forward, +z up |
| `r theta phi` | In polar mode: radius mm, azimuth deg, elevation deg |
| `p r theta phi` | Explicit polar target in either mode; does not change the current mode |
| `id position` | Direct servo move in either mode: integer ID 1–6, integer units 0–1000, subject to configured limits |
| `?` | Help, reach and joint angle ranges |

Cartesian targets are converted to polar coordinates (`kin_cartesian_to_polar()`).
The base follows the azimuth theta, and the shoulder and elbow are solved from r
and the elevation phi using the two link lengths. Elbow-up is tried first, then
elbow-down. If neither fits the joint limits, both are tried with the base turned
180 degrees and the arm reaching backward to the same target. Targets outside
the reach or all candidate servo ranges are rejected
without moving. Wrist travel is also checked for each IK candidate. A target
that cannot keep the hand level in either orientation is rejected.

Forward hand pitch uses `wrist_angle = -(shoulder_angle + elbow_angle)` with
roll 0° (raw input 0). Backward hand pitch uses
`wrist_angle = 180° - (shoulder_angle + elbow_angle)` with roll 180° (raw input
767 using the measured calibration). Forward/backward are relative to the
base's forward direction, not fixed world +X/−X.
Elbow and wrist angles are relative to their preceding links, with positive
meaning tips up. Both wrist and roll limits are checked before moving.

The solver tries every base/elbow candidate with the last completed IK hand
orientation before trying the opposite orientation. It does not force a flip
at phi=90°. Startup prefers forward; mode changes and rejected targets preserve
the preference. A direct move of servo 2, 3, 4 or 5 invalidates the last leveled
pose, so the next IK command starts with a forward preference again. The
terminal prints the chosen orientation and reports when it switches.
For example, `p 185 0 140` can use a wrist angle of approximately +59° and
roll 180°, where forward hand pitch would require an out-of-range wrist angle.

Set `ARM_SPEED_DEG_S` in `Makefile` to choose the maximum commanded joint
speed for IK and two-number direct-servo commands. It accepts whole numbers
from 10 to 240 degrees/second; the user's current setting is 60. Lower values
move more slowly. For example:

```sh
make program DEMO=ik ARM_SPEED_DEG_S=20
```

For each servo, raw travel is multiplied by the largest absolute calibration
slope crossed on that move. Dividing this angular budget by speed and rounding
up gives its required duration. The largest required duration is shared by
servos 2–6, which are queued and started together (minimum 1 ms). This bounds
modeled angular speed even when a servo linearly interpolates raw units across
different calibration slopes. Other joints can move more slowly so all arrive
together. It is not constant Cartesian wrist speed. The terminal prints the
calculated move time.

Because the bus is TX-only, the first move of each servo budgets its full
permitted raw range instead of assuming it starts at 500. The largest startup
angular budget is 300° for servo 4 (its steepest segment is 0.3°/unit), so the
first IK move takes 5 seconds at the current 60°/s setting. Actual motion can
be slower. After waiting for a
command to finish, firmware remembers its target position. Direct commands and
IK share that position history, and changing c/p modes preserves it. A reset
discards history. The 10 degrees/second minimum ensures the calibrated startup budget fits the
protocol's 30000 ms maximum; invalid settings fail compilation rather than
silently shortening a move. These are commanded speed estimates, not measured
feedback: stalling, external repositioning or power loss can invalidate them.
The separate `DEMO=arm` test still uses its `ARM_DURATION_MS` setting.

The terminal waits the calculated duration before processing another command.
Endpoint pitch/roll is calibrated. Different piecewise calibration slopes can
still introduce small pitch deviations during raw-unit interpolation.
Switching between forward and backward also tilts/rotates the hand during the
transition; only its destination is constrained to be horizontal and palm-down.
The switch uses the same calibrated speed limit and synchronized start.
The initial move, a move after manual calibration, and real servo tracking errors
can still produce tilt. Wrist XYZ follows a curved path during joint interpolation;
constant-height endpoints do not enforce constant height throughout travel.
This is not table collision detection: wrist height, hand dimensions and roll
still determine clearance.

For calibration, `3 500` commands servo 3 to raw position 500 and `3 550`
commands 550 (12.5 measured degrees apart). These two-number commands bypass IK and
automatic leveling and move only the selected servo. IDs 3–6 use their configured
`_UNITS_MIN/MAX`; IDs 1–2 currently allow 0–1000. Fractional IDs/positions,
out-of-range values and nonfinite input are rejected before sending a command.

`modules/arm_config.h` holds the link lengths, servo IDs and limits.
`ARM_FOREARM_MM` is 95 mm, the team's confirmed servo 4-to-3 axis distance.
`ARM_UPPER_ARM_MM` is the confirmed 100 mm servo 5-to-4 axis distance.
With these values and current elbow limits, the radial
reach is approximately 90.15–195 mm, further constrained by joint limits and
leveling. `modules/arm_calibration.c` interpolates the team's measured position/
angle pairs, preserving every reference point. Servo 5 is restricted to 140–840,
servo 3 to 0–945. The elbow's aligned position is 483, not 500. Servo 5 and 4
angles decrease as raw units increase. Servo 1 alone retains nominal speed
calibration because it has not been measured. See [all measurements, coordinate
definitions and best-fit lines](../context/servo-calibration.md). To refine
calibration, update the measured tables and revalidate wrist XYZ at several
targets; changing the reference-label macros alone does not change the tables.

Optional build settings: `ARM_SERVO_ID`, `ARM_DURATION_MS`, and `ARM_UART` (an
XMCLib channel or generated hardware alias). Keep the same settings on build,
program and debug invocations that may rebuild the firmware. `DEMO=hand` selects
the hand again; switching modes changes compiler defines. Generated board
initialization still initializes every peripheral enabled in Device Configurator,
including the hand PWM timers in the current configuration.

TX alone cannot discover IDs or verify actual position. The team's measured
mapping is 2=roll, 3=wrist pitch, 4=elbow, 5=shoulder, 6=base; servo 1 is the
gripper that will eventually be replaced with the robotic hand.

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
reported angle ranges, wrist pitch cancellation and wrist-limit rejection.
IK terminal tests cover both input modes, direct commands, invalid inputs and
queue/start ordering, speed-dependent travel times, conservative startup moves,
shared manual/IK position history, and millisecond rounding at multiple speeds;
packet tests cover queued moves and broadcast start.
Test sources are excluded from firmware discovery.
