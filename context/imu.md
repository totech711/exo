# Glove IMU (LSM303) for the hand's roll and pitch

An LSM303 on the back of the glove gives the hand's roll (servo 2) and pitch
(servo 3) from gravity. The camera board then only needs the hand's position, so
the wrist band's roll and tilt markers are no longer needed. Written December 9,
2026.

The **glove board** reads the IMU and puts the angles in the finger packets it
already sends every 50 ms. Its XBee **broadcasts** them, so both receivers get
the same packet:

- the **hand board** (`DEMO=fingers`) moves the fingers and ignores the angles;
- the **arm board** (`DEMO=track`, `ORIENT=glove`, the default) takes roll and
  pitch from them, and the position from the camera board as before.

```text
glove board --broadcast--> hand board (fingers)
     |                \-> arm board (roll, pitch)
camera board ----------> arm board (position)
```

**Reflash all three:** the glove (new packet), the hand (reads the longer packet;
older hand firmware rejects it) and the arm.

## Wiring (glove board)

| LSM303 breakout | Glove board (XMC4700 Relax Kit, `flexsensor/`) |
| --- | --- |
| SDA | P0.5 |
| SCL | P0.11 |
| VIN / VCC | 3.3 V |
| GND | GND |

The same two pins work on the arm board, for testing there (`DEMO=imu`, or
`DEMO=track ORIENT=imu`).

The I2C runs at 100 kHz in software: the CPU toggles the two pins itself. On the
XMC4700, P0.5 and P0.11 connect only to USIC1 channel 0, which is the arm
board's servo bus, so the I2C is done in software on every board. A reading takes
0.85 ms of CPU time every 10 ms. SDA and SCL need pull-ups to 3.3 V. The common
LSM303 breakouts have them; for a bare chip, add 4.7 kΩ from each line to 3.3 V.
On wires longer than about 50 cm, twist SDA and SCL each with a GND wire.

The firmware probes the chip on its own and prints which one it found:

| Chip | Address | WHO_AM_I |
| --- | --- | --- |
| LSM303DLHC | 0x19 | none |
| LSM303AGR | 0x19 | 0x33 |
| LSM303D | 0x1D or 0x1E | 0x49 |
| LSM303C | 0x1D | 0x41 |

Each one is set to 100 readings a second at ±2 g. The magnetometer is not used,
since the servo motors would disturb it, and which way the hand points
(heading) isn't needed anyway: the base turns with the hand's position.

## XBee setup (broadcast)

Set these in XCTU:

| XBee | CH and ID | DH / DL |
| --- | --- | --- |
| Glove | the same on all four | **0 / FFFF** (broadcast) |
| Camera | the same on all four | the arm XBee's SH / SL |
| Hand, arm | the same on all four | (they only receive) |

All four stay at 9600 baud. This needs the **802.15.4** firmware (XBee Series 1,
or an XBee 3 set to 802.15.4), where a broadcast is one radio frame. The Zigbee
firmware limits broadcasts to far fewer than 20 a second, so the arm and the hand
would miss most packets.

The arm board's XBee now delivers both streams: camera 18 bytes and glove 22
bytes every 50 ms, about 83% of what 9600 baud carries. If the arm terminal shows
fewer `packets/s` than before, raise every XBee (`BD`) and every board's XBee
UART to 19200 together.

## Run it

- **Glove board**: `DEMO=glove` in `flexsensor/` (the default) with `IMU ?= 1`
  (the default; `IMU=0` sends fingers only). Its status line ends with
  `| roll 12 pitch -3`, `| roll -- pitch 70` (fingers too steep for roll) or
  `| no IMU`.
- **Arm board**: `DEMO=track` with `ORIENT ?= glove` in the root `Makefile`.
  It prints `glove packets with roll and pitch received` when they start, and
  says when they stop. Every status line ends with what the glove sends:
  `| glove roll 12 pitch -3`, `| glove roll -- pitch 70`,
  `| glove: no IMU reading` (packets come, but the glove has no reading) or
  `| no glove packets`. For example
  `not following; holding the position (camera A: no ball, camera B: no ball) | glove roll 12 pitch -3`.

  While the arm holds its position, the hand still turns and tilts with the
  glove. That covers the band out of view or out of the tracking range, **s**
  pressed in the camera terminal, and no camera packets. The arm stays where it
  stopped, not where it was going; only servos 2 and 3 move. Its report then
  reads `holding at 117 30 43 mm, roll 30 pitch -15, turning the hand` (or
  `hand there`). Before the cameras have seen the band once, the arm has no
  position yet, so nothing moves. With `ORIENT=camera`, roll and pitch come from
  the band, so the whole arm holds as before.
  The other settings:
  - `ORIENT=camera`: the camera board's wrist band markers, as before.
  - `ORIENT=imu`: an LSM303 wired to the arm board itself.
- **Arm at home, no cameras**: `DEMO=imu` (the root `Makefile`'s default). The
  arm goes home, then servo 2 turns and servo 3 tilts its hand with the glove.
  This is the quickest way to test the IMU:
  - `ORIENT=glove` (the default): roll and pitch from the glove board's packets
    over XBee. Every 500 ms the arm terminal prints
    `glove roll 12 pitch -3, 20 packets/s; arm there`. If no glove packet comes
    in 3 s, it says why it thinks so (no bytes at all, or bytes but no glove
    packet), and again every 5 s.
  - `ORIENT=imu`: the LSM303 wired to the arm board, no XBee. Every 500 ms it
    prints the roll, the pitch and the reading's size in g (about 1.00 when
    still).

  To flash only the arm with it, open `exo.arm-glove.local.code-workspace` and
  choose **Exo: Launch (JLink)**: it uses the arm's probe and the `Makefile`'s
  `DEMO`. (**Exo: Arm + Glove** always builds the arm with `DEMO=track`.)

## Signs

As seen from behind your forearm, looking toward the fingertips:

- **Roll +** = your hand turns clockwise (the thumb side of a right hand goes up),
  the arm's servo 2 up. Counterclockwise is −. Palm down is 0.
- **Pitch +** = fingers up. Level is 0.

If the IMU is calibrated (the glove terminal reads roll + for your clockwise turn)
but the arm's hand still turns the opposite way, set `IMU_ROLL_SIGN ?= -1` in the
root `Makefile` and reflash only the arm.

If the fingers point within 20° of straight up or down, the roll can't be told
from gravity. The glove then leaves the roll out of the packet, and the arm holds
its last roll until the fingers come back.

## Calibrate the mounting (keys in the glove terminal)

Press **z**, then hold four poses, pressing **Enter** at each (like the
camera's calibration). Hold still for 0.3 s after each Enter:

1. **Palm down and level.** Roll and pitch read 0 here.
2. **Fingers tilted up** about 45° (bend the wrist up, without turning the hand).
3. **Fingers tilted down** about 45°.
4. **Fingers level, the hand turned** about 45° so the thumb side goes up (for a
   right hand: the left side, clockwise as you look along your forearm).

Gravity is the same 1 g in every pose, so once the chip's axes are known the
angles are exact: no scale to fit, and the 45° need not be exact (each tilted
pose only has to be at least 15° from level). The poses show which way the
hand's axes point in the chip: the fingers' direction from poses 2 and 3, the
hand's left from pose 4, averaged. So the chip can be mounted any way, and the
printed labels do not matter.

Each pose is checked as it is held. The glove refuses one that tilted under 15°,
went the wrong way (fingers up again in pose 3, the other side up in pose 4, or
a tilt instead of a turn), or moved during the 0.3 s; hold it again and press
Enter. If the three directions differ by over 25° (the hand turned while
tilting, say), it says which pose is furthest off. **b** goes back a pose, **z**
starts again, **s** stops and keeps the mounting in use. The glove's status
lines pause while you calibrate.

At the end the glove prints each pose's tilt, how well they agree, and which of
the chip's labels the fingers point along, for example `The fingers point along
the chip's -x label (18 degrees off it)`.

Without a calibration file the firmware assumes the chip lies flat, top out,
with its **+x label toward the wrist** and **+y to your right** (as mounted since
December 9, 2026): `TILT_FINGERS_X` -1 and `TILT_FINGERS_Y` 0 in
[library/hand_tilt.h](../library/hand_tilt.h). The calibration says if the chip
sits otherwise.

Before December 9, 2026, z alone calibrated (palm flat) and took the fingers'
direction from the chip's +x label. With this chip's +x toward the wrist that
got the direction backwards, so roll and pitch both read reversed.
`calibration/imu/2026-12-09_09-21-02.h` has that fault, and
`2026-12-09_12-28-27.h` relied on the labels too; calibrate again with the four
poses.

(**c** in the glove terminal is the finger calibration, so the IMU uses **z**.)

After the last pose the glove prints a `#define IMU_MOUNT { ... }` line.
The [glove terminal](../scripts/glove-terminal.py) saves it as a new file in
[calibration/imu/](../calibration/imu/README.md), named by the time, exactly as
it saves the finger calibrations in `calibration/glove/`:

- each F5 builds the glove with the most recent file in each folder;
- when the glove restarts while the terminal runs, the terminal sends the most
  recent of each if the glove was built with an older one;
- the glove also keeps each new calibration (and each one the terminal sends)
  in its own flash, and uses it at every start, without the laptop, until a
  firmware with another built-in file is flashed
  ([glove calibration](glove-calibration.md#saved-calibrations));
- to go back to an older file, calibrate again (z): deleting the newer files
  changes only what the next build has built in, and the glove keeps using the
  calibration it stored.

Press **i** at any time to show the chip, the mounting and the angles.

The same keys work in the arm terminal for `DEMO=imu`, where you paste the
printed line into [modules/imu_mount.h](../modules/imu_mount.h) yourself. The
glove's other keys (c, Enter, 1–5, b, a, u, s, #) are unchanged; while the IMU
calibrates, Enter, b and s are the IMU's.

## Order of work

1. **Exo: Hand + Glove** (F5): calibrate the fingers (**c**, Enter at each
   pose, Enter) and the IMU (**z**, Enter at each of four poses) in the glove
   terminal.
2. **Exo: Arm + Glove** (F5): flashes the arm (`DEMO=track`, roll and pitch from
   the glove) and the glove again, built with the most recent finger and IMU
   calibrations. The camera board, flashed earlier with **Exo: Arm + Camera**,
   only needs power.

Each launch needs its two boards plugged in; set it up once with
`python3 scripts/setup-dual-debug.py --pair glove` and `--pair arm-glove`.

If the hand moves during a capture (more than 4°), the board asks you to repeat
it. If the t pose is turned by mistake, every reading is off by up to about that
much (5° turned: pitch up to 5° off, roll up to 9° off), so keep it straight.

## Packet

[library/finger_packet.h](../library/finger_packet.h), 22 bytes:

```text
A5 5A | 46 | seq | 0F | valid | thumb index middle ring pinky (u16 LE, 0..1000) | roll pitch (i16 LE) | checksum u16
```

- Bits 0–4 of `valid` mark the fingers.
- Bit 5 (`FINGER_PKT_ROLL`) marks the roll and bit 6 (`FINGER_PKT_PITCH`) the
  pitch, in tenths of a degree (roll ±1800, pitch ±900). Each angle is 0 when
  its bit is clear.
- The receivers still accept the 18-byte packets of older glove firmware, which
  carry no angles.

## Limits

An LSM303 has no gyro, so it can't tell gravity from the hand speeding up or
slowing down.

- **Readings far from 1 g are ignored.** At 25% off they don't count at all;
  closer than that they count less. This catches jerks and taps.
- **Sideways moves get through.** A sideways push barely changes the reading's
  size, so the gating can't catch it. Only the 150 ms smoothing helps, about
  halving it. A brisk 10 cm move in 0.5 s reads about 8° off, briefly (14° without
  smoothing).
- **Turns lag** by about 150 ms (63% there after 150 ms, within 1° after a second),
  plus up to 50 ms for the next packet.

Slow, deliberate motions work best. Tune with `TILT_FILTER_MS` and
`TILT_MAX_ACCEL` ([library/hand_tilt.h](../library/hand_tilt.h)): longer is
steadier but lags more.

If the chip stops answering for 5 readings in a row, the glove leaves roll and
pitch out of its packets, and the arm holds the last ones. The glove looks for
the chip again every 2 s. If the glove's packets stop for 1 s, the arm also
holds and says so. A miswired chip doesn't hang the board: a line that stays low
fails the transfer within about 0.2 ms. A chip left holding SDA low (the board
reset in the middle of a read) gets up to 9 clocks to let go before the next
transfer.

## Files

| File | What |
| --- | --- |
| [library/lsm303.c](../library/lsm303.c) | Finds and reads the chip; no hardware code |
| [library/hand_tilt.c](../library/hand_tilt.c) | Mounting, smoothing, roll and pitch; no hardware code |
| [library/hand_imu.c](../library/hand_imu.c) | The IMU on any board: polling, keys z/t/i, messages |
| [library/i2c_master.c](../library/i2c_master.c) | Software I2C master on any two pins, with time limits |
| [library/finger_packet.c](../library/finger_packet.c) | The glove's packet, with roll and pitch |
| [flexsensor/source/glove.c](../flexsensor/source/glove.c) | The glove loop: reads the IMU, adds the angles to each packet |
| [modules/xbee.c](../modules/xbee.c) | Arm receiver: camera and glove packets from one XBee |
| [modules/track.c](../modules/track.c) | Arm tracking; `ORIENT` picks where roll and pitch come from |
| [modules/imu.c](../modules/imu.c) | The IMU wired to the arm board: `DEMO=imu`, `ORIENT=imu` |
| [tests/test_imu.c](../tests/test_imu.c) | Each chip on a simulated bus, angles for any mounting, calibration, filter |
| [tests/test_hand_imu.c](../tests/test_hand_imu.c) | Finding the chip late or again, the four-pose calibration of a crooked chip, its refusals, b and s |
| [tests/test_i2c_master.c](../tests/test_i2c_master.c) | The software I2C against a simulated LSM303 at the pin level |

`tests/test_glove_loop.c` (built with `GLOVE_IMU`), `tests/test_xbee_rx.c` and
`tests/test_track.c` (built with `APP_ORIENT_GLOVE`) cover the angles from the
glove's packets to the arm's steps.
