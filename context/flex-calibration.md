# Automatic flex sensor calibration

For all five fingers at once, calibrated on the boards with Enter and followed over
XBee, use [glove calibration](glove-calibration.md). This page covers single-sensor
CSV measurements.

For a sensor worn on your human finger with Enter-confirmed pose matching, use
[human-hand calibration](human-hand-calibration.md) instead.

Tape one flex sensor to the corresponding robot finger. The PC moves that finger
through many PWM values and records the sensor's ADC reading at each position.
Repeat for each physical sensor; do not reuse one sensor's curve for another.

The two XMC boards run different firmware. Both connect to the same PC through
their debug UART serial connections at **115200 baud, 8 data bits, no parity,
1 stop bit, no flow control**. The PC coordinates them; no new board-to-board
connection is needed. These are serial ports, not the VS Code Debug Console.
Both checked-in configurations use P1.5 for debug UART TX and P1.4 for RX.

## Select and program the firmware

On the robot board, select in the root `Makefile`:

```make
DEMO ?= hand-cal
HAND_CAL_FINGER ?= 2
```

On the flex board, select in `flexsensor/Makefile`:

```make
DEMO ?= flex-cal
FLEX_SENSOR_ID ?= 2
FLEX_ADC_GROUP ?= VADC_G0
FLEX_ADC_CHANNEL ?= 0
FLEX_ADC_RESULT ?= 0
FLEX_SAMPLES ?= 16
FLEX_REPORT_MS ?= 100
```

`FLEX_SENSOR_ID` labels the physical sensor being calibrated; it does not change
the analog input. The current flex BSP configures **P14.0, group 0, channel 0,
result register 0**. You can connect each sensor to this same input in turn,
changing the label for each run. For another ADC input, configure its pin,
channel, result register and scan selection in ModusToolbox, and match the
Makefile values. These settings do not configure a new ADC channel themselves.

The flex configuration now enables startup calibration, scan arbitration and
channel 0 scanning, with right-aligned 12-bit results (0..4095).
Peripheral initialization is handled by `cybsp_init()`.

From the repository root, these commands override the Makefile defaults:

```sh
make program DEMO=hand-cal
make -C flexsensor getlibs
make -C flexsensor program DEMO=flex-cal FLEX_SENSOR_ID=2
```

Program the boards separately so the programmer targets the intended board.
Use **ModusShell on Windows** if `make` is not available in PowerShell. On Mac,
use the local tool settings described in `vscode-setup.md`; add the installed
`CY_TOOLS_PATHS=...` override to these make commands if needed.
Changing the root Makefile also selects the mode for the existing root VS Code
Run/Debug task. That task does not build the separate `flexsensor/` project.
After flashing, let both boards run freely without breakpoints.

The root Makefile's existing default remains unchanged until you select
`hand-cal`. Root `DEMO=hand` still runs rock-paper-scissors; flex `DEMO=flex`
runs the previous angle display, whose example curves are not calibration data
for your individual sensors.

## Run the automatic capture

Install Python 3 and the script's serial dependency, then list the ports:

```sh
python -m pip install pyserial
python -m serial.tools.list_ports -v
```

Use `python3` instead of `python` on Mac. Port enumeration is provided by
[pySerial](https://pyserial.readthedocs.io/en/latest/tools.html).

Close any serial terminal using either port before starting the script. Connect
both boards to the PC and power the servos normally. Keep the same sensor,
divider resistor, supply and attachment orientation for the whole calibration.

Windows example, from the repository root (replace COM ports):

```sh
python scripts/calibrate-flex.py --hand-port COM5 --flex-port COM6 --finger 2 --output context/index-flex.csv
```

Mac example (replace device names with the listed ports):

```sh
python3 scripts/calibrate-flex.py --hand-port /dev/cu.usbmodemHAND --flex-port /dev/cu.usbmodemFLEX --finger 2 --output context/index-flex.csv
```

The script verifies the hand calibration mode and matching sensor label before
moving. It commands the open endpoint first, then steps toward closed and back
open. That first move goes directly to the start pulse; position feedback is
not available. Subsequent steps are **25 µs**, with **1 second settling** per
point and **three fresh 16-sample blocks** per saved row by default. Other
fingers keep their existing PWM outputs; board startup can set their positions.

| Finger ID | Finger | PWM pin | Open pulse (µs) | Closed pulse (µs) |
|---|---|---|---|---|
| 1 | Thumb | P3.13 | 1100 | 2400 |
| 2 | Index | P3.12 | 2100 | 600 |
| 3 | Middle | P3.11 | 2100 | 600 |
| 4 | Ring | P3.10 | 2100 | 600 |
| 5 | Pinky | P3.9 | 2100 | 600 |

For a smaller initial range, more points, or more settling time:

```sh
python scripts/calibrate-flex.py --hand-port COM5 --flex-port COM6 --finger 2 --start-us 2000 --end-us 1700 --step-us 10 --settle-s 2 --repeats 5 --output context/index-flex-small.csv
```

For thumb, the open-to-closed pulse direction increases. For the other fingers
it decreases. Overrides must follow that direction and stay inside the listed
limits. `--direction closing` omits the return sweep. Use a new output filename
for each run; existing files are never overwritten.

**Ctrl+C stops further commands and preserves completed rows.** The servo holds
the last commanded pulse; stopping the script does not remove servo power.

## Recorded mapping

Each CSV row contains the finger/sensor ID, direction, commanded `pulse_us`,
`adc_mean`, minimum/maximum raw readings, last raw reading, sample count,
sequence numbers, settling setting and PC UTC recording time. The averaged
value combines rounded firmware block averages. Each requested block starts
after the PC's settling delay; background `RAW` output is excluded.

`adc_mean → pulse_us` is the measured mapping. No linear ADC-to-angle assumption
is used. Opening and closing curves are recorded separately because the same
bend may produce different readings depending on the direction of travel.
The end of one sweep and start of the next both include the turnaround point.

Inspect the curves for flat regions, noise and non-monotonic sections before
using them for control. Later control code can interpolate between adjacent
measured points in a chosen curve. Repeated ADC values at different pulses
cannot be inverted uniquely. This capture tool saves measurements; it does not
install a lookup table into the glove/robot control firmware automatically.

The calibration measures the sensor taped onto the robot. Moving it onto a
human finger can change the bend distribution and mounting offset, so verify
matching open, intermediate and closed poses after attaching it to the glove.

## Manual checks

In a serial terminal on the hand board, type `2 1500` and Enter to command index
finger at 1500 µs (1.5 ms). A single `1600` subsequently uses the selected finger.
`?` prints help. Commands outside the finger's known pulse range are rejected.

The flex board continuously prints:

```text
kind,sequence,sensor_id,raw,mean,min,max,samples
RAW,0,2,2031,2028,2024,2032,16
```

These numbers are illustrative, not measured calibration values. Sending one
lowercase `s` requests a new block printed as `SAMPLE,...`; the automatic script
uses this to distinguish fresh readings from buffered live output.

If capture stops with an ADC error, check that the flex project's updated
configuration was generated and flashed. If it times out, check COM assignments,
baud rate, debug UART RX as well as TX, and that neither MCU is halted.
