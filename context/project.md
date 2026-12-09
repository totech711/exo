# Remote Robot Gripper

EECS 373: Proposal for Final Project

**Team EXO:**

Yui Matsumoto, Ka Hei Ng, Tsubasa Okada, Jessica Xiao, Jonathan Zhu

## Section 1: High Level Description

Our project is a robotic arm and hand system that mirrors a user's arm and finger movements in real-time. The system translates camera and physical inputs from a user wearing a custom sensor glove into physical actuation on a remote robotic system. Flex sensors on the glove detect the user’s finger movements, while two Pixy cameras (and/or IMUs) track the spatial coordinates of the user's arm in 3D. An XMC4700 microcontroller receives this data via XBee wireless communication, utilizing inverse kinematics to map the arm tracking to servo motors on the robotic arm, and mapping the flex sensor data to servos actuating the robotic fingers. Below diagram shows the proposed robotic arm, hand, and sensor glove system:

![Proposed robotic arm, hand, and sensor glove system](assets/project-system-overview.png)

The arm servos adjust the overall positioning of the robotic hand, while the hand servos actuate the finger joints to replicate the user's grip. The system relies on flex sensors on the glove, and possibly pressure sensors on the robotic fingertips to detect contact with an object. When the user moves their fingers, the system enters the Tracking state to continuously mirror the motion. If pressure sensors are utilized and detect object contact, the system enters a Force-Limit state to intelligently cap the servo actuation, making sure that the object isn't crushed, but this could be a stretch goal. A release from the user maps directly to the servos reducing actuation so the hand opens.

Expo demo: A visitor wears the sensor glove and stands in view of the tracking camera. The visitor moves their arm through the air and bends their fingers around a virtual object. The remote robotic arm simultaneously mirrors the visitor's arm position, while the robotic hand closes its fingers to physically grasp a lightweight object. The fingertip force sensors dynamically limit the grip force. The visitor then opens their hand, and the robotic hand mimics the release, setting the object down safely.

The major functions of the project are as follows:

1. Read user inputs: Parse wireless XBee telemetry to acquire flex sensor readings for fingers bending and receive spatial XYZ coordinates of the hand/arm from the Pixy cam tracking system.
2. Compute kinematics and control actuation: Process inverse kinematics to map spatial coordinates to joint angles, and drive the arm and hand servos to adjust their positionings.
3. Manage operating states: Implement an Idle, Tracking, and Force-Limit state machine to coordinate wireless data input, sensor limits, and motor behavior.

## Section 2: Component Diagram

![Component diagram](assets/project-component-diagram.png)

## Section 3: Component List

| Component | Status | Name and Datasheet | Description | Communication | Price | Quantity |
| --- | --- | --- | --- | --- | --- | --- |
| [Robotic hand][proposal-link-1] | In lab | [LFD-01 servo (x5)][proposal-link-2] | Linkages actuated by 5 servos (1 per finger), each servo wired separately. Standard servos use 50 Hz PWM. | GPIO/PWM @ 50 Hz | 0 | 1 |
| [Robotic arm][proposal-link-3] | In lab | [LX-15D servo (x4?)][proposal-link-4]<br>[LX-225 servo (x1)][proposal-link-5]<br>[HTS-16L servo (x1)][proposal-link-6] | Actuated by servos, all daisy-chained together. Need documentation on this specific system, but usually a serial bus with IDs for each sensor | GPIO/PWM – serial bus line @ 50 Hz | 0 | 1 |
| [Flex sensor][proposal-link-7] | In lab | [Long Flex sensor][proposal-link-8] | Detecting bending of the figures, resistance increases when bending is detected. The reading is calculated and fed into the control for motors. | ADC | 0 | 5 (one per finger) |
| [Pressure Sensor (optional)][proposal-link-9] | In lab (not yet claimed) | [Round Force-Sensitive Resistor (FSR) - 0.3 ~ 10 Newton Force - Alpha MF01A-N-221-A01][proposal-link-10] | Detect pressure on the palm for motor control. Also potentially look at how hard hand is gripping object. | GPIO | 0 | 1 |
| [Amplifier op-amp][proposal-link-11] | In lab (not yet claimed) | [MCP6021/1R/2/3/4][proposal-link-11] | Flex sensor feeds in signal into the amplifier, 10 MHz, so XMC4700 can read easier. Flex sensor may read fine without amplifier too. | n/a (flex sensor → amplifier → XMC GPIO) | 0 | 1 |
| [Pixy Camera][proposal-link-12] | In lab | [pixy cam documentation][proposal-link-13] | 2 cameras for recognition of hand/arm position/rotation in 3D. Track a colored dot and inverse kinematics to translate to servo outputs. SPI should be the fastest option. | SPI mode 0 (could also be UART or I2C) | 0 | 2 |
| [Xbee module][proposal-link-14] | In lab (not yet claimed) | [XBee WiFi Hookup Guide - SparkFun Learn][proposal-link-15] | Wireless UART connection to the board for remote control. Connects glove input to robotic arm/hand output. | UART (wireless) | 0 | 1 |
| [Battery][proposal-link-16] | In stock | TalentCell Rechargeable 3000mAh DC 12V/5V USB D YB1203000-USB-UK | 12V battery source to power the motors, XMC4700, and sensors (XMC4700 can step 5V down to 3.3V by itself for the sensors). | n/a | 0 | 1 |
| [Buck converter to 5V][proposal-link-17] | NEED TO BUY | MPM3610 5V Buck Converter Breakout - 21V In 5V Out at 1.2A | Rated input voltage up to 21V, output 5V with current up to 1.2A. Will be used to power XMC4700. Sensors will be powered off the XMC4700 using the built in voltage step-down to 3.3V. | n/a | $7 | 1 |
| [Buck converter to 7V][proposal-link-18] | NEED TO BUY | [LM2596 DC-DC Buck Converter Adjustable (this exact one won’t work bc current rating too low)][proposal-link-19] | Motors run at 7.4V, if all 3 stall at once, max power draw >42W. Need a buck converter that can handle 6A, or some failsafe so the motors never stall at once. | n/a | $10 | 1 |
| [LED][proposal-link-20] | In lab (?) | Not in stock spreadsheet; assuming we have some? | Displays what status the system is currently in. Preferably thru-hole. | GPIO | 0 | 1 |

### [Power Budget][proposal-link-21]

#### Transmitter/Sensor Subsystem (Glove)

| Component | Typical voltage (V) | Typical current draw (I) | Max current draw (I) | Typical power (W) | Max power (W) |
| --- | --- | --- | --- | --- | --- |
| Flex sensors | 3.3 | 0.0001 | 0.0002 | 0.5000 | 1.0000 |
| Pressure sensor | 3.3 | 0.0001 | 0.0003 | 0.0003 | 0.0010 |
| Amplifier | 3.3 | 0.0005 | 0.0010 | 0.0017 | 0.0033 |
| Pixy camera | 5 | 0.1400 | 0.1400 | 0.7000 | 0.7000 |
| [Xbee module][proposal-link-22] | 3.3 | 0.0330 | 0.0450 | 0.1089 | 0.1485 |
| Voltage buck (12 to 5V) |  |  |  | 0.0000 | 0.0000 |
| [LED][proposal-link-20] | 3.3 | 0.0200 | 0.0300 | 0.0660 | 0.0990 |
| ADC | 3.3 | 0.0001 | 0.0003 | 0.0004 | 0.0008 |
| XMC4700 | 3.3 | 0.1500 | 0.2500 | 0.4950 | 0.8250 |
| TOTAL |  | 0.3438 | 0.4668 | 1.8723 | 2.7776 |

#### Receiver/Actuator Subsystem (Robotic Arm/Hand)

| Component | Typical voltage (V) | Typical current draw (I) | Max current draw (I) | Typical power (W) | Max power (W) |
| --- | --- | --- | --- | --- | --- |
| Voltage buck (12 to 7.5V) |  |  |  | 0.0 | 0.0 |
| [Hand servos (x5)][proposal-link-2] | 5 | 0.4 | 5.5 | 2.0 | 27.5 |
| [Arm LX-15D servo (x4)][proposal-link-4] | 7.5 | 0.4 | 12.0 | 3.0 | 90.0 |
| [Arm LX-225 servo (x1)][proposal-link-5] | 7.5 | 0.1 | 4.0 | 0.8 | 30.0 |
| [Arm HTS-16L servo (x1)][proposal-link-6] | 7.5 | 0.0 | 1.0 | 0.0 | 7.5 |
| TOTAL |  | 0.9 | 22.5 | 5.8 | 155.0 |

#### Summary

|  | Typical power (W) | Peak power (W) |
| --- | --- | --- |
| Transmitter 5V rail total (W) | 1.69 | 2.35 |
| Transmitter 3.3V rail total (W) | 0.68 | 1.25 |
| Receiver 12V rail total (W) | 5.79 | 155.00 |

*NOTE: for servos, max current draw is calculated based on stall current. Thus, the peak power values reflect the absolute worst case when every servo on both the robotic hand and arm are stalled.

## Section 4: Firmware Functional Outline

### 4.1. Architecture:

We will most likely have two separate XMC4700 microcontrollers: one on the glove side that reads and transmits the sensor information, and one on the robot side that receives the data and drives the arm and hand. Each architecture will be a super loop with ISRs, driven by two timers.

On the user side, a SysTick (1 ms) handles timekeeping, and a CCU4 “Send Timer” (20 ms) sets a flag responsible for data tasks. When the flag is set, the loop reads the sensors and position coordinates from the Pixy camera, creates packets of data, and sends those messages to the robotic side via Xbee wireless module.

For the robotics counterpart, an ISR stores incoming bytes into a buffer, then the main loop constructs and validates packets, checking for corrupted data (late or missing bytes). Alongside a SysTick, A CCU4 “Control Timer” (20 ms) sets a flag to run inverse kinematics and update the servos according to received data from the packet.

The CCU4 timers all run at 20 ms because the arm and hand servos use 50 Hz PWM. Having these timers separate allows us to tune the rate of the main control system independently of SysTick tasks.

#### Glove Side (transmitter):

```c
int main(void) {
    system_init();  // clocks, GPIO, SysTick, UART, ADC, timers, IRQs
    while (1) {
        if (flag_send) { flag_send = 0; read_sensors(); send_packet(); }
    }
}
```

#### Robotic Side (receiver):

```c
int main(void) {
    system_init();  // clocks, GPIO, SysTick, UART, SPI, timers, IRQs
    while (1) {
        if (fault_flag) { handle_fault(); }
        if (packet_ready) { packet_ready = 0; process_packet(); }
        if (flag_control) { flag_control = 0; read_pixy();
            update_arm(); update_hand(); }
        fsm_step();
    }
}
```

### 4.2. Firmware Task List

#### Glove Side

| Task | Trigger | Inputs | Outputs | Blocking | Description |
| --- | --- | --- | --- | --- | --- |
| read_sensors() | flag_send | ADC flex sensor readings (5 channels) | flex_raw[5] | N/A | Reads in the 5 flex sensor data from ADC, figures out which fingers are bending |
| send_packet() | flag_send | flex_raw[5] | output_packet | Under 2 ms at 115200 baud rate | Condenses the flex sensors’ and Pixy values into a packet, sends over UART via XBee module to robotic side’s MCU |

#### Robotic Side

| Task | Trigger | Inputs | Outputs | Blocking? | Description |
| --- | --- | --- | --- | --- | --- |
| fsm_step() | Every pass of the loop | marker_visible, fault_flag | current_state | N/A | Runs the state machine |
| handle_fault() | fault_flag | fault_flag | Servo commands | N/A | Disables servo control and keeps system in Fault until reset |
| process_packet() | packet_ready | output_packet | flex_input[5] | N/A | Checks byte packet received, extracts flex and marker data from valid packets to be handled by respective tasks |
| read_pixy() | flag_control | Pixy data over SPI | marker_position, marker_visible | Under 1 ms for SPI transfer | Checks if a marker is detected, reads in position coordinates of tracked marker from Pixy camera |
| update_arm() | flag_control | marker_position, marker_visible, current_state | Arm servo commands | Estimate about 5 ms for writing move command over UART | If marker is visible in the camera, runs inverse kinematics and updates robotic arm’s position based on marker’s coordinates |
| update_hand() | flag_control | flex_input[5], current_state | PWM pulse widths for 5 servos on hand | N/A | Uses flex sensor information to update each finger’s servo |

### 4.3. ISR list

| ISR | Source | Priority | What it does | Shared variables |
| --- | --- | --- | --- | --- |
| Motor Fault | Motor Drive fault input. | Very High | Shut down the motor by disabling the motor input | motor position, fault_flag |
| Control Timer | CCU4 sample rate (ask about this) | High | Samples the input from the sensors, and control motors accordingly. | ms_ticks |
| Encoder Interrupt | Encoder Interface | Medium | Sample encoder reading, adjust position. | encoder count, motor position, ms_ticks |
| SysTick ISR | SysTick, 1 ms | Low | Increments ms_ticks and schedule lower priority tasks | ms_ticks, flag_status |

### 4.4. Application State (for a state machine):

1. IDLE (State): Motors are not active.
   1. (Transition: IDLE -> Grip): Flex sensor picks up on bending finger.

2. Grip (State): Motors pull to assist fingers and stop pulling when the desired position is reached.
   1. (Transition: Grip -> Hold): Desired position reached

3. Hold (State): Maintain enough tension in the cables to maintain position
   1. (Transition: Hold -> Grip): flex sensors pick up on a flex in the same or different fingers
   2. (Transition: Hold -> Release): User gives a release request

4. Release (State): Reduce tension in the motors until hand is back in open state

5. Fault (State): Disable motor input
   1. (Transition: Anything -> Fault): Motor drive fault input

## Section 5: Open Questions and Unknowns

## Two-board Mac debugging — November 30, 2026

The robotic arm uses J-Link probe **591215250** (since December 6, 2026; before that **591215224**). The second board, connected
for the Pixy cameras, uses **591214369**. Camera firmware from `pixy-7sigs`
commit `1de46b37cd290a952aa902cecb18ba604ff87a49` is imported under `camera/`
as a separate application; the root application remains the arm firmware.
Root `.cyignore` excludes the camera project so each builds its own BSP and ELF.

On the Mac, open `exo.dual.local.code-workspace` and select **Exo: Arm + Camera**
to build, flash and debug both with one F5. The camera board sends arm targets
from the wrist band (all seven colors by default: S1–S7 are red, orange, yellow,
green, cyan, blue and violet) over XBee and the arm follows with `DEMO=track`.
Pressing **c** in the camera terminal calibrates the cameras (December 1, 2026):
the arm visits 18 points, the user matches each with the band, and the board
learns each camera's view, so the cameras can be placed and turned freely.
See [board IDs, serial ports, setup, controls and XBee wiring](dual-board-debug.md).

## Hand tracking markers — December 5, 2026

The team chose seven colored balls, one per Pixy color signature. Five go evenly
around a wrist band: they give the hand position (working) and forearm roll for
servo 2. Two go at the middle finger's knuckle, where it meets the hand, one on
the back of the hand and one on the palm side: they give hand pitch for servo 3.
Roll and pitch are implemented (December 5, 2026), not yet run on the boards:
**c** calibrates them after the camera points and **o** alone. This replaces the
November 30 plan of four wrist balls
and two knuckle patches. See
[marker colors, computation and fallbacks](hand-tracking-markers.md).

## Additional Project Notes: Robotic Hand PWM Calibration

Calibration values provided by the team on November 13, 2026 (added after the proposal).

All five robotic hand servos use **50 Hz PWM**, giving a **20 ms period**. The pulse widths below specify how long the signal stays **high** during each period; the signal stays low for the remainder.

| Finger | Servo ID | Most open: high pulse width | Most closed: high pulse width |
| --- | --- | --- | --- |
| Thumb | 1 | 1.1 ms (1100 µs) | 2.4 ms (2400 µs) |
| Index | 2 | 2.1 ms (2100 µs) | 0.6 ms (600 µs) |
| Middle | 3 | 2.1 ms (2100 µs) | 0.6 ms (600 µs) |
| Ring | 4 | 2.1 ms (2100 µs) | 0.6 ms (600 µs) |
| Pinky | 5 | 2.1 ms (2100 µs) | 0.6 ms (600 µs) |

Increasing the pulse width closes the thumb. Decreasing the pulse width closes the index, middle, ring, and pinky fingers.

### Timer Assignments

| Finger | Servo ID | PWM pin | Timer module | Slice |
| --- | --- | --- | --- | --- |
| Thumb | 1 | P3.13 | CCU42 | 1 |
| Pointer (index) | 2 | P3.12 | CCU42 | 2 |
| Middle | 3 | P3.11 | CCU42 | 3 |
| Ring | 4 | P3.10 | CCU41 | 0 |
| Little (pinky) | 5 | P3.9 | CCU41 | 1 |

### Hand Movement Duration

Set the time for each gesture transition in `Makefile`:

```make
DEMO ?= hand
HAND_DURATION_MS ?= 2000
```

`2000` means approximately 2 seconds to reach each next gesture: rock, paper,
then scissors. The initial transition starts from the open/paper pose. Smaller
durations request faster movement; larger durations request slower movement.
The accepted range is 20–60000 ms. There is no added hold between gestures.

`modules/hand.c` interpolates every finger's pulse width from the previous gesture to
the next using the same elapsed-time fraction. It calls `XMC_Delay()` in 20 ms
steps, with a shorter final delay when needed, then updates the five compare
values and requests shadow transfers. This replaces the CPU-loop-dependent
`step_size`. Fingers that need to move reach their commanded endpoints together;
fingers already at their target hold that position.

The PWM frequency stays at 50 Hz. The configured duration describes the commanded
trajectory; real timing includes loop/interrupt overhead and PWM shadow-transfer
latency of up to a PWM period. The servos' physical response also depends on load
and their maximum speed. No new peripheral initialization is required.

Save the Makefile and use **Exo: Launch (JLink)** to rebuild and flash, or run
`make program DEMO=hand HAND_DURATION_MS=2000` from the configured tools shell.

### Robotic Arm Wiring and Control

- The robotic arm UART TX pin is **P2.14 (port 2, pin 14)**, replacing the earlier P3.8 and tentative P1.4 assignments.
- Use **P2.14 ALT2 / U1C0.DOUT0**, driven by **USIC1 channel 0 (`XMC_UART1_CH0`)** in UART mode. `CAN.N4_TXD` is a separate alternate function, not UART. This mapping is listed in the [Infineon pin table](https://documentation.infineon.com/xmc4000/docs/qlo1764774603249).
- The wire connects directly to the servo identified by the team as **ID6**, which is daisy-chained to the other five arm servos. All **six arm servos share the control connection**. The connector's signal pin and electrical interface still need verification.
- The team reports that UART configuration is already done in ModusToolbox. Arm firmware should rely on `cybsp_init()` and the generated configuration, without adding manual UART or GPIO initialization.
- The entry servo is identified as ID6; the remaining servo IDs and their joint assignments are not yet confirmed. The hand's ID labels above are separate from the arm's bus addresses. For a compatible servo bus, commands address each servo by ID regardless of which servo is first in the chain.
- The arm resembles the [Hiwonder xArm 1S](https://www.hiwonder.com/products/xarm-1s?variant=32436121894999); the exact model and protocol compatibility remain unconfirmed.
- Candidate references: [lewansoul-servo-bus README](https://github.com/austin-bowen/lewansoul-servo-bus/blob/master/README.md), [Python bus protocol implementation](https://github.com/austin-bowen/lewansoul-servo-bus/blob/master/src/python/lewansoul_servo_bus.py), and [xArm joint wrapper](https://github.com/austin-bowen/lewansoul-servo-bus/blob/master/src/python/xarm.py).
- For the referenced Hiwonder/LewanSoul direct servo bus, configure **115200 baud, 8 data bits, no parity, 1 stop bit, no hardware flow control (8N1)**. This recommendation assumes compatible servo models; exact hardware compatibility remains unconfirmed. See the [Hiwonder bus servo protocol](https://wiki.hiwonder.com/projects/ROS-Robot-Control-Board/en/latest/docs/3_RosRobot_Controller_Program_Analysis.html#hiwonder-bus-servo-communication-protocol).
- That protocol uses a **shared half-duplex signal wire**, carrying commands and servo replies. Readback requires a compatible interface that releases the line for replies.
- The previously inspected local generated configuration assigned **P1.4 to debug UART RX** and **P1.5 to debug UART TX**. Synchronize the team's **P2.14 UART TX** configuration in `design.modus` before building the arm test; do not add manual peripheral configuration to the application.
- The first C arm test is implemented in `modules/arm.c`, with packet construction and UART transmission in `library/servo_bus.c`. The hand test is in `modules/hand.c`. Select either with `DEMO=arm` or `DEMO=hand` (default); `main.c` only initializes the board and calls the selected test. See [build and wiring instructions](../library/README.md).
- The arm test defaults to ID6 and a 2000 ms move duration. It requires explicit `ARM_POSITION_A` and `ARM_POSITION_B` build values because no test positions are verified yet. Position values are raw 0–1000 protocol units, not milliseconds or degrees; 500 and 510 differ by about 2.4 degrees on compatible servos. The initial path from the current position to the first target must also be verified.
- Upstream Python files are preserved under `library/reference/` with the MIT license and pinned source revision. They are excluded from the firmware build.
- The team reports that the arm moved after configuring the UART correctly on Windows. The earlier lack of movement was resolved by that configuration change.
- The arm test now enables torque for the selected ID, moves to A once, then repeats midpoint → B → midpoint → A → B → A. The last two moves use half the configured duration; holds are 1 second, with a 2-second hold at the end of each cycle. A and B are angular targets for one servo, not Cartesian X/Y coordinates. Coordinated X/Y/Z control will require the arm geometry and joint calibration.

### Robotic Arm Geometry

- On November 18, 2026, the team confirmed a **95 mm axis-to-axis distance from
  servo 4 to servo 3**, correcting the earlier 950 mm measurement entry.
- The team confirmed that X/Y/Z targets **servo 3's wrist axis**, relative to
  an origin with XY at servo 6's rotation center and Z at servo 5's rotation
  center height (the model assumes those axes intersect). `ARM_FOREARM_MM` is **95 mm**, from
  servo 4's axis to servo 3's axis. The servo 5-to-4 distance
  (`ARM_UPPER_ARM_MM`) is confirmed as **100 mm center-to-center**.
- Servo 1's gripper will eventually be replaced with the robotic hand. The
  wrist-axis target remains the same; offsets to the palm or fingertips are
  outside this position model. Servo 3 now compensates forearm pitch using
  `wrist = -(shoulder + elbow)` for forward hand pitch, or
  `wrist = 180° - (shoulder + elbow)` for backward hand pitch. Its rotation
  does not change the modeled wrist-axis position. Servo 2 uses roll 0°
  (input 0) or 180° (input 767), respectively, keeping the palm down at the
  destination. The last completed IK orientation is preferred while reachable;
  crossing phi=90° does not force a flip. Direct commands to servos 2–5 reset
  the preference to forward. All five servos 2–6 use a synchronized start and
  the configured speed limit, including orientation changes. The hand can tilt
  while switching; this does not implement table collision checking.
- The team observed different settled wrist heights for different Y targets at
  Z=0. The confirmed 100/95 mm model predicts the same height; shoulder/elbow
  calibration has now been updated from the team's measured data; physical
  endpoint validation is still needed.
  The terminal accepts direct `servoID position` commands (IDs 1–6) for this
  calibration, bypassing automatic leveling.
- `ARM_SPEED_DEG_S` in `Makefile` sets the IK/direct-command joint-speed limit
  (currently 60 degrees/second in the user's Makefile, whole numbers 10–240).
  Each move uses the steepest crossed calibration slope to bound angular speed
  under raw-unit interpolation. Startup budgets the full permitted range;
  subsequent moves use completed commanded targets. This is an angular speed
  limit, not constant Cartesian speed or acceleration control.
- Full raw measurements, coordinate and joint definitions, least-squares
  slopes/intercepts/R², and the servo 2 R² discrepancy are recorded in
  [Measured arm servo calibration](servo-calibration.md). Firmware uses
  piecewise interpolation so the defined reference positions remain exact.
  Servo 5 is limited to 140–840 and servo 3 to 0–945, including direct commands.

### Robotic Arm Move Packet

`servo_bus_build_move()` in `library/servo_bus.c` constructs a 10-byte packet
using the [Hiwonder bus servo protocol](https://wiki.hiwonder.com/projects/ROS-Robot-Control-Board/en/latest/docs/3_RosRobot_Controller_Program_Analysis.html#hiwonder-bus-servo-communication-protocol).
For servo **ID6**, position **500**, and duration **2000 ms**, the packet is:

```text
55 55 06 07 01 F4 01 D0 07 25
```

All packet values below are hexadecimal.

| Array index | Example value | Meaning |
| --- | --- | --- |
| `packet[0]` | `55` | First header byte |
| `packet[1]` | `55` | Second header byte; together `55 55` marks the packet start |
| `packet[2]` | `06` | Destination servo ID: 6 |
| `packet[3]` | `07` | Length: 7 bytes, counting from this length byte through the checksum |
| `packet[4]` | `01` | Move command: go to a target position within the specified duration |
| `packet[5]` | `F4` | Position's low byte |
| `packet[6]` | `01` | Position's high byte |
| `packet[7]` | `D0` | Duration's low byte |
| `packet[8]` | `07` | Duration's high byte |
| `packet[9]` | `25` | Checksum |

Position and duration each occupy two bytes because their values can exceed
255. Both are sent **little-endian**, meaning the low byte comes first:

```text
Position: 500  = 0x01F4 -> send F4 01
Duration: 2000 = 0x07D0 -> send D0 07
```

In C, `(uint8_t)position` keeps the lowest 8 bits, while
`(uint8_t)(position >> 8)` extracts the upper 8 bits. Duration is split the same
way. The receiver reconstructs either value as `low_byte + 256 * high_byte`.

The checksum adds bytes **2 through 8** (ID, length, command and parameters),
inverts the bits, and keeps the lowest byte. The two header bytes are excluded:

```text
Sum      = 0x06 + 0x07 + 0x01 + 0xF4 + 0x01 + 0xD0 + 0x07 = 0x01DA
Low byte = 0xDA
Invert   = 0x25
```

The code expresses this as `(uint8_t)~checksum`, equivalent to
`(~sum) & 0xFF`. The servo can recompute the checksum to detect some transmission
errors; this does not acknowledge successful movement.

**The checksum is a full data byte, not a parity bit.** The UART uses **8N1**:
8 data bits, no parity, and 1 stop bit. Each packet byte, including the checksum,
is transmitted in its own UART frame with a start bit, 8 data bits and a stop
bit. UART parity, if enabled, would add one checking bit to each frame. This
protocol's checksum instead checks several packet fields together. Neither
method guarantees detection of every possible error.

[proposal-link-1]: https://www.amazon.com/dp/B0D4Z7J63K?lv=shuf&channelId=500&plpRedirect=mhFallback
[proposal-link-2]: https://www.hiwonder.com/products/lfd-01m?variant=39328236896343&srsltid=AYCX9vKzqMi8NJe_oY6XVkaz1nyWvJ_UgB-h-VmrRSknB2jpAA81VxCV
[proposal-link-3]: https://www.amazon.com/dp/B0793PFGCY?lv=shuf&channelId=500&plpRedirect=mhFallback
[proposal-link-4]: https://www.hiwonder.com/products/lx-15d?_pos=1&_sid=3624278fd&_ss=r
[proposal-link-5]: https://www.hiwonder.com/products/lx-225?srsltid=AYCX9vKRnT2sXdEM2QkjdyYsbWMSdD4CPMByKavY5nOIbeEvmWn-Lt0O
[proposal-link-6]: https://www.hiwonder.com/products/hts-16l?_pos=2&_sid=f493e09ab&_ss=r&variant=40482385526871
[proposal-link-7]: https://www.adafruit.com/product/182
[proposal-link-8]: https://cdn-shop.adafruit.com/datasheets/SpectraFlex.pdf
[proposal-link-9]: https://www.adafruit.com/product/166
[proposal-link-10]: https://cdn-shop.adafruit.com/product-files/166/166_MF01A-A01.pdf
[proposal-link-11]: http://ww1.microchip.com/downloads/en/devicedoc/20001685e.pdf
[proposal-link-12]: https://pixycam.com/
[proposal-link-13]: https://docs.pixycam.com/wiki/doku.php?id=wiki:v2:start
[proposal-link-14]: https://www.sparkfun.com/sparkfun-xbee-explorer-usb.html
[proposal-link-15]: https://learn.sparkfun.com/tutorials/xbee-wifi-hookup-guide
[proposal-link-16]: https://talentcell.com/lithium-ion-battery/12v/yb1203000-usb-uk.html
[proposal-link-17]: https://www.adafruit.com/product/4739?gad_source=1&gad_campaignid=23986111167&gbraid=0AAAAADx9JvSsNhmuRJYPpdypxI5JZCXEb&gclid=CjwKCAjw9PvWBhAxEiwAddzYyYeDp6vasYWVU6PCefamqpDDMgdaKx3Ou6MQWXXqyy4-YvC3VmzrtxoCkHIQAvD_BwE
[proposal-link-18]: https://www.amazon.com/dp/B0D7ZWVSFW?plpRedirect=mhFallback&ref=clp_cat_related_p_1
[proposal-link-19]: https://www.ti.com/lit/ds/symlink/lm2596.pdf?ts=1793024418787&ref_url=https%253A%252F%252Fwww.ti.com%252Fproduct%252FLM2596%253Futm_source%253Dgoogle%2526utm_medium%253Dcpc%2526utm_campaign%253Dapp-tech-inno-dynpf_pwrmgt-cpc-pf-google-ww_en_int%2526utm_content%253Dprodfolddynamic%2526gclsrc%253Daw.ds%2526gad_source%253D1%2526gad_campaignid%253D23894273688%2526gbraid%253D0AAAAAC068F0GHHIfrEJc-qUlNS4UXrUea%2526gclid%253DEAIaIQobChMIvrHtrPDXlwMVrXBHAR18vTBcEAAYAiAAEgLF0vD_BwE
[proposal-link-20]: https://media.digikey.com/pdf/Data%20Sheets/Optek%20PDFs/OVLFB3C7.pdf
[proposal-link-21]: https://docs.google.com/spreadsheets/d/1Hmdl4gBbnHBrk0URPv5H-cXEbKB8mZ0-6Cifavx9r0s/edit?gid=0#gid=0
[proposal-link-22]: https://docs.digi.com/resources/documentation/digidocs/pdfs/90002002.pdf

## Flex-to-hand calibration

On-board calibration (December 1, 2026): the glove board (`flexsensor/`,
`DEMO=glove`) sends finger targets over XBee to the hand board (root
`DEMO=fingers`). Pressing **c** in the glove terminal makes the hand close and open
through 14 poses; you copy each one with Enter. Each finger then gets a
divider-shaped curve. **Exo: Hand + Glove** builds and runs both boards. See
[glove-calibration.md](glove-calibration.md).

For human-mounted sensors, see [human-hand-calibration.md](human-hand-calibration.md).
Root `DEMO=calibration-hand` runs `modules/calibration_hand.c`; the PC script
`scripts/calibrate-hand.py` uses separate Enter presses to move the robot and
capture each human-matched ADC-to-pulse mapping. The flex board still uses
`DEMO=flex-cal`.

See [flex-calibration.md](flex-calibration.md) for automatic two-board calibration.
The robot uses root `DEMO=hand-cal`; the sensor board uses `DEMO=flex-cal` in
`flexsensor/Makefile`. `scripts/calibrate-flex.py` sweeps one finger through small
PWM steps and records fresh ADC-to-pulse pairs to CSV in both bending directions.
Each physical sensor needs its own recorded curve.
