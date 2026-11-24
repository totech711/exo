# Calibrate with the sensor on your human hand

This mode uses `modules/calibration_hand.c` on the robot board. Tape the flex
sensor to your **human finger**, move it to visually match the robot finger,
and confirm each match with Enter. The PC reads the flex board and saves each
confirmed ADC-to-PWM pair to CSV.

## Firmware selection

In the root `Makefile`, select:

```make
DEMO ?= calibration-hand
HAND_CAL_FINGER ?= 2
HAND_CAL_STEP_US ?= 50
HAND_CAL_BOTH_DIRECTIONS ?= 1
```

Finger IDs are 1 thumb, 2 index, 3 middle, 4 ring, 5 pinky. The firmware moves
only the selected finger. The step setting accepts 1..100 microseconds.
Set `HAND_CAL_BOTH_DIRECTIONS` to `0` to record only the closing sweep.

On the flex board, keep the same firmware as automatic calibration. In
`flexsensor/Makefile`:

```make
DEMO ?= flex-cal
FLEX_SENSOR_ID ?= 2
```

Both finger labels must match. The existing flex input is P14.0, ADC group 0,
channel 0. Changing the label does not change the ADC input.

Build/program each board separately. From the root in a terminal with make
available (ModusShell on Windows):

```sh
make program DEMO=calibration-hand HAND_CAL_FINGER=2 HAND_CAL_STEP_US=50
make -C flexsensor program DEMO=flex-cal FLEX_SENSOR_ID=2
```

Alternatively, change the root Makefile and use the existing VS Code Run/Debug
task for the robot board. The flex board is a separate project. Continue both
boards without breakpoints before starting calibration. See
[workspace setup](vscode-setup.md) for local tool paths if make cannot find them.

## Start the guided terminal

Connect both debug UART serial ports to the same PC. Close other serial
terminals using them. No board-to-board connection is needed. This mode uses
the PC terminal running the script, not VS Code's Debug Console and not a
standalone serial terminal: the script reads both boards and writes the CSV.

Install the dependency if not already installed, then run from the repo root:

```sh
python -m pip install pyserial
python -m serial.tools.list_ports -v
python scripts/calibrate-hand.py --hand-port COM5 --flex-port COM6 --finger 2 --output context/index-human.csv
```

Replace COM5/COM6 with your ports. On Mac use `python3` and the listed
`/dev/cu...` device names:

```sh
python3 scripts/calibrate-hand.py --hand-port /dev/cu.usbmodemHAND --flex-port /dev/cu.usbmodemFLEX --finger 2 --output context/index-human.csv
```

Both UARTs use 115200 baud, 8N1, no flow control. The script checks the robot
mode and both finger labels before issuing movement commands.

## Enter sequence

1. **Press Enter to move the robot** to the first position (open). On later
   points this advances by the configured pulse step.
2. **Match your human finger** to the robot's bend. Take as long as needed;
   the robot stays still while you match it.
3. **Press Enter to fix the mapping.** Keep your finger still while the script
   requests three fresh sample blocks, averages them and saves the CSV row.
   The default is 48 ADC samples in total.
4. The robot stays at this position after saving. **Press Enter again to move
   to the next point**, then repeat the match-and-save step.

The firmware waits for the PC's saved-point acknowledgement before allowing
the next move. Pressing Enter with CRLF line endings counts as one action.
Neither waiting nor saving automatically advances the robot.

The first commanded position is the open endpoint; it is not a ramp from an
unknown starting position. Generated board initialization can also set PWM
outputs before the script starts, as in the other hand modes.

By default, the robot closes and then reopens along the same pulse values.
For index at 50 µs steps, this is 31 positions per direction, 62 mappings total.
The turnaround position is recorded twice so closing and opening observations
remain separate. Set `HAND_CAL_BOTH_DIRECTIONS=0` for a shorter run.

Type **q and Enter**, or press **Ctrl+C**, to stop. Completed CSV rows remain
saved; the robot holds its last commanded pulse. Restarting the script starts
a new session from the open endpoint; it does not resume an unfinished CSV.
Use a new filename each time; existing files are never overwritten.

## Mapping data

Each row records `adc_mean → pulse_us`, the finger/sensor ID, closing/opening
direction, ADC min/max, sample count and sequence numbers. Human calibration
also records a zero-based `point`, `method=human_match`, and `match_wait_s`
(time spent matching the pose). `settle_s` is blank because you decide when the
pose is ready. The CSV is saved on the PC, not to MCU flash.

There is no assumed linear conversion or measured joint angle. Each pair
represents the match you confirmed. Keep the sensor placement and divider
circuit consistent with later use, and record each physical sensor separately.
These measurements can later be used for piecewise interpolation in control
code; this mode does not automatically install that lookup table.

The previous automatic robot-mounted-sensor mode remains available as
`DEMO=hand-cal` with `scripts/calibrate-flex.py`. See
[automatic calibration](flex-calibration.md) for wiring, pulse endpoints and
ADC configuration details.
