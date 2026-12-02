# Calibrate with the sensor on your human hand

For all five fingers at once, calibrated on the boards with Enter and followed over
XBee, use [glove calibration](glove-calibration.md). This page covers single-sensor
CSV measurements.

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

### Using the VS Code Run/Debug button

The workspace now includes **Exo: Human hand calibration (PC)**. To add it to
an existing Windows checkout, run from the repository folder, then open the
generated `exo.local.code-workspace`:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\setup-windows.ps1 -SkipLibraries
```

On Mac, run `python3 scripts/setup-mac.py --skip-libraries`.
Setup backs up the old local workspace. Install Microsoft's **Python** and
**Python Debugger** VS Code extensions, use **Python: Select Interpreter** to
choose your Python 3 installation, and install `pyserial` in that interpreter
if it is not already installed. See [VS Code's Python debugging documentation](https://code.visualstudio.com/docs/python/debugging).
Using a new Python terminal for the selected environment, run:

```sh
python -m pip install pyserial
```

1. Program and run the two boards with the firmware selections above. For the
   robot, **Exo: Launch (JLink)** builds the root Makefile selection; F5 starts
   debugging and pauses at `main`, and F5 again continues the MCU. Leave both
   MCUs running without breakpoints.
2. In **Run and Debug**, choose **Exo: Human hand calibration (PC)** from the
   dropdown and click the green triangle or press F5.
3. Enter the two serial ports, matching finger ID and a new CSV filename when
   prompted. This launch starts the PC script; it does not flash either board.
4. Click inside the **Terminal** panel and press Enter there to follow the
   move/match/save prompts. The **Debug Console** does not accept these inputs.

After programming the boards, use the PC launch for each new calibration run.
Close other serial monitors using those ports first. If `serial` cannot be
imported, `pyserial` was not installed in the interpreter selected by VS Code.

### Using a shell command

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
