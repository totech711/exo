# Arm servo bus

`servo_bus.c` implements the direct Hiwonder/LewanSoul bus move command using
XMCLib UART writes. It does not initialize peripherals. Call it after
`cybsp_init()` has initialized the selected UART through generated configuration.

```c
bool servo_move(XMC_USIC_CH_t *uart, uint8_t servo_id,
                uint16_t position, uint16_t duration_ms);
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
It implements no reads, ID assignment, torque enable, or half-duplex turnaround.
The servo must already be powered and torque-enabled for movement.

The bus interface must be electrically compatible with the XMC board, with a
shared ground and an appropriate servo power supply. Servo feedback uses the
same signal wire; receiving replies later requires an interface that releases
the line. This TX-only test sends only the move command, which requires no reply.

Protocol: [Hiwonder bus servo documentation](https://wiki.hiwonder.com/projects/ROS-Robot-Control-Board/en/latest/docs/3_RosRobot_Controller_Program_Analysis.html#hiwonder-bus-servo-communication-protocol).
The unmodified Python implementation, wrapper, README, MIT license, exact
revision and file hashes are in [reference/](reference/SOURCE.md). Python is only
a reference and is excluded from firmware source discovery via `.cyignore`.

# Selecting the demo

`main.c` remains the only entry point. It calls `cybsp_init()` once, then either
calls `hand_run()` from `hand.c` (default) or `arm_run()` from `arm.c`.
Select the demo using the `DEMO` build setting; no source edits are needed.

```sh
make build DEMO=hand
```

To build and flash the hand demo with the board connected:

```sh
make program DEMO=hand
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
first path as well as both endpoints. The demo moves to A, waits for the travel
duration plus 500 ms, moves to B, and repeats. The servo performs the smooth
movement internally; the delay only spaces commands apart.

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

# Host checks

```sh
python3 tests/run_tests.py
```

These checks use a host C compiler and UART stubs. They verify known packet
bytes, field bounds, rejection without transmission, FIFO backpressure, and
alternating arm targets with the requested travel time. They do not exercise
real hardware. Test sources are excluded from firmware discovery.
