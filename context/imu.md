# Glove IMU (LSM303) for the hand's roll and pitch

An LSM303 on the back of the glove gives the hand's roll (servo 2) and pitch
(servo 3) from gravity. The camera board then only needs the hand's position, so
the wrist band's roll and tilt markers are no longer needed. Written December 9,
2026. For now the IMU is wired to the **arm board**; later it moves to the glove
board (see the end).

## Wiring

| LSM303 breakout | Arm board (XMC4700 Relax Kit) |
| --- | --- |
| SDA | P0.5 |
| SCL | P0.11 |
| VIN / VCC | 3.3 V |
| GND | GND |

The I2C runs at 100 kHz in software: the CPU toggles the two pins itself. On the
XMC4700, P0.5 and P0.11 connect only to USIC1 channel 0, and that channel is the
arm board's servo bus (on P2.14), so the hardware I2C can't be used on these
pins. A reading takes 0.85 ms of CPU time every 10 ms. SDA and SCL need pull-ups to 3.3 V.
The common LSM303 breakouts have them; for a bare chip, add 4.7 kΩ from each line
to 3.3 V. On wires longer than about 50 cm, twist SDA and SCL each with a GND wire.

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

## Run it

- `DEMO=imu`: the arm goes home, then servo 2 turns and servo 3 tilts its hand
  with the glove. No cameras or XBee. Every 500 ms the arm terminal prints the
  roll, the pitch and the reading's size in g (about 1.00 when still).
- `DEMO=track IMU=1`: normal tracking. The position still comes from the camera
  board, but roll and pitch come from the IMU, and the packet's roll and pitch
  are ignored.

Set these in `Makefile` (`DEMO ?= imu`, or `DEMO ?= track` with `IMU ?= 1`), or
pass them to `make`.

## Signs

As seen from behind your forearm, looking toward the fingertips:

- **Roll +** = your hand turns clockwise (the thumb side of a right hand goes up),
  the arm's servo 2 up. Counterclockwise is −. Palm down is 0.
- **Pitch +** = fingers up. Level is 0.

If the fingers point within 20° of straight up or down, the roll can't be told
from gravity, so the arm holds its last roll until the fingers come back.

## Calibrate the mounting (keys in the arm terminal)

Out of the box, the firmware assumes the chip lies flat on the back of the hand,
with its printed **x arrow toward the fingers** and its top facing out. Mounted
any other way, calibrate it in two poses:

1. Hold the palm down and level, then press **z**. Hold still for 0.3 s. Roll
   and pitch now read 0 there.
2. Tilt the fingers up about 45° without turning the hand, then press **u**.
   This sets which way the fingers point. It must be at least 15° from level.

The terminal prints a line like `#define IMU_MOUNT { ... }`. Paste it into
[modules/imu_mount.h](../modules/imu_mount.h) to keep it after a reset. Press
**i** at any time to show the chip, the mounting and the angles.

If the hand moves during a capture (more than 4°), the board asks you to repeat
it. If the u pose is turned by mistake, every reading is off by up to about that
much (5° turned: pitch up to 5° off, roll up to 9° off), so keep it straight.

## Limits

An LSM303 has no gyro, so it can't tell gravity from the hand speeding up or
slowing down.

- **Readings far from 1 g are ignored.** At 25% off they don't count at all;
  closer than that they count less. This catches jerks and taps.
- **Sideways moves get through.** A sideways push barely changes the reading's
  size, so the gating can't catch it. Only the 150 ms smoothing helps, about
  halving it. A brisk 10 cm move in 0.5 s reads about 8° off, briefly (14° without
  smoothing).
- **Turns lag** by about 150 ms (63% there after 150 ms, within 1° after a second).

Slow, deliberate motions work best. Tune with `TILT_FILTER_MS` and
`TILT_MAX_ACCEL` ([library/hand_tilt.h](../library/hand_tilt.h)): longer is
steadier but lags more.

If the chip stops answering for 5 readings in a row, the arm holds its last roll
and pitch. The board then looks for the chip again every 2 s. A miswired chip
doesn't hang the board: a line that stays low fails the transfer within about
0.2 ms. A chip left holding SDA low (the board reset in the middle of a read)
gets up to 9 clocks to let go before the next transfer.

## Files

| File | What |
| --- | --- |
| [library/lsm303.c](../library/lsm303.c) | Finds and reads the chip; no hardware code |
| [library/hand_tilt.c](../library/hand_tilt.c) | Mounting, smoothing, roll and pitch; no hardware code |
| [library/i2c_master.c](../library/i2c_master.c) | Software I2C master on any two pins, with time limits |
| [modules/imu.c](../modules/imu.c) | The arm board's IMU: keys, status, `DEMO=imu` |
| [tests/test_imu.c](../tests/test_imu.c) | Host tests: each chip on a simulated bus, angles for any mounting, calibration, filter |
| [tests/test_i2c_master.c](../tests/test_i2c_master.c) | Host test: the software I2C against a simulated LSM303 at the pin level |

## Moving it to the glove board later

1. Add `../library/lsm303.c`, `../library/hand_tilt.c` and
   `../library/i2c_master.c` to that board's `SOURCES`. If its SDA and SCL are not
   P0.5 and P0.11, set `I2C_MASTER_SDA_PORT`/`_PIN` and `I2C_MASTER_SCL_PORT`/`_PIN`
   ([library/i2c_master.c](../library/i2c_master.c) has the defaults).
2. Do there what [modules/imu.c](../modules/imu.c) does: `i2c_master_init`,
   `lsm303_init` with `i2c_master_write`/`i2c_master_read`, then every 10 ms
   `lsm303_read`, `tilt_filter_update` and `tilt_angles`.
3. Send the angles in the packet: `roll_ddeg` and `pitch_ddeg` in tenths of a
   degree, with `TRACK_POS_ROLL` and `TRACK_POS_PITCH` set when valid (the roll only while the fingers are not too steep)
   ([library/track_packet.h](../library/track_packet.h)). Build the arm with
   `IMU=0`, so it uses the packet's angles again.
