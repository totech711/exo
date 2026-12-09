# Glove calibration and finger following

The glove board reads five flex sensors and sends finger targets over XBee to the
hand board, which moves the five finger servos. Calibration runs on the boards:
the hand makes poses, you copy each one with your hand and press **Enter** in the
glove board's terminal. The glove board then fits one curve per finger, so
neither the sensors nor the hand's linkage need to be linear. One F5 builds,
flashes and starts both boards. Every calibration is saved as a file in
`calibration/glove/` (tracked by Git), and the glove starts following the main
one, the most recent, without Enter; see [saved calibrations](#saved-calibrations).

This replaces the PC-script flows for normal use. Those flows
([human-hand calibration](human-hand-calibration.md),
[automatic calibration](flex-calibration.md)) still work for one-sensor CSV
measurements.

## Boards and wiring

| | Hand board (root project) | Glove board (`flexsensor/`) |
| --- | --- | --- |
| Mode | `DEMO=fingers` | `DEMO=glove` (the default there) |
| J-Link | 591215224 (the hand board; the arm board is 591215250) | 591215290 (since December 9, 2026; was 591215248, before December 7 591215250) |
| Serial port | `/dev/cu.usbmodem0005912152241` | `/dev/cu.usbmodem0005912152901` |
| XBee | DOUT → **P5.1** (RX) | **P5.0** (TX) → DIN |

Both XBee UARTs are USIC2 channel 0 at 9600 baud, 8N1, the same as the camera
link. The glove's XBee broadcasts (DH 0, DL FFFF), so the arm board gets the same
packets for the hand's roll and pitch from the glove's IMU; see
[glove IMU](imu.md#xbee-setup-broadcast). For the hand alone, two XBees paired
with each other also work.

The sensors are on the glove board's ADC group 0, the same channels the
`exo_glove` branch used:

| Pin | P14.0 | P14.1 | P14.2 | P14.3 | P14.4 |
| --- | --- | --- | --- | --- | --- |
| Finger | thumb | index | middle | ring | pinky |

A finger with no sensor, or one that barely changes, is simply left
uncalibrated, and the hand holds that finger. You can start with one or two
sensors.

## Start both boards

Once, after `scripts/setup-mac.py`:

```bash
python3 scripts/setup-dual-debug.py --pair glove
```

This creates `exo.glove.local.code-workspace` and `flexsensor/.vscode/`. Both are
local files, ignored by Git. Open the workspace, choose **Exo: Hand + Glove** (first
in the Run and Debug list) and press **F5**. **Exo: Launch (JLink)** is the plain
single-board launch: it builds the root Makefile's default `DEMO` (`ik`) and does
not start the glove. Close any window that has the camera workspace
(`exo.dual.local.code-workspace`) open while on this branch. The hand board is built with `DEMO=fingers` and the glove board with
`DEMO=glove`, whatever the Makefile defaults say. The glove board starts once the
hand board's debugger is up, and both run past `main` on their own.

If VS Code says "'launch.json' does not exist for passed workspace folder", the
workspace is from an older setup run: rerun the setup command above, then close
and reopen the workspace (or run **Developer: Reload Window**). The glove folder
is now called `flexsensor`, and the paired launch finds it by its full path, as
Cortex-Debug documents. To start the boards without the paired launch:

1. Run **Exo: Hand board (JLink)**.
2. Once it is running, run **Exo: Glove board (JLink) (flexsensor)**.

The first time after switching from the camera-test branch, check the startup
messages below. If a board shows the wrong mode, stop debugging, delete `build/`
and `flexsensor/build/` (generated files only), and press F5 again.

Open both terminals, one tab each. The glove's is a small terminal that saves
each calibration (see **Keeping it** below); it needs only Python 3:

```bash
lsof -t /dev/cu.usbmodem0005912152901 | xargs kill; sleep 1; python3 scripts/glove-terminal.py
```

```bash
lsof -t /dev/cu.usbmodem0005912152241 | xargs kill; sleep 1; screen /dev/cu.usbmodem0005912152241 115200
```

Each command first quits any program still using that port, such as an old
screen session, then opens it. The glove terminal works like screen: keys go to
the board, Ctrl+C or Ctrl+] quits. If the board's USB disappears, it waits for
it to come back. `screen /dev/cu.usbmodem0005912152901 115200` still works,
without the saving and loading.

The glove terminal starts with "Glove: 5 flex sensors…" and the hand terminal
with "Hand follows the glove…". Every key below goes to the **glove** terminal.
The hand starts with all fingers open, and holds whenever packets stop for 250 ms.

## Calibrate

0. First check the sensors. In the glove terminal's `sensors` line the five
   numbers are the raw readings (0–4095) of P14.0 to P14.4: thumb, index,
   middle, ring and pinky when wired as in the table above. Bend one finger at a time:
   only its number should change, by a few hundred counts or more, and settle
   when you hold still. A number that stays put is a disconnected or broken
   sensor. `[index read 0: loose wire?]` at the end of the line means that
   sensor touched 0 or 4095 since the last line, which a working divider never
   does. Fix the wiring before calibrating: a wire that comes or goes during the
   14 poses spoils that finger's calibration.
1. Press **c**. The hand closes all five fingers together in 7 even steps of servo
   travel, then opens them the same way: 14 poses.
2. At each pose, wait for the hand to stop, bend your fingers to match, hold still
   and press **Enter**. Ten readings are averaged (half a second), then the hand
   moves on.
3. After the last pose, the glove board fits each finger and prints the result.

**One finger.** Press **1** to **5** (1 thumb, 2 index, 3 middle, 4 ring,
5 pinky) instead of **c** to calibrate only that finger. The hand moves only that
finger through the 14 poses and holds the others, and you bend only that finger
to match. The other fingers' curves stay as they are. Use it after fixing one
sensor's wiring, instead of redoing all five.

| Key | |
| --- | --- |
| **Enter** | Save this pose; outside calibration, start following |
| **b** | Go back one pose |
| **a** | Use the calibration even though a pose is being redone |
| **s** | Stop; the previous calibration (or none) stays in use |
| **c** | Calibrate all five fingers |
| **1**–**5** | Calibrate one finger: 1 thumb, 2 index, 3 middle, 4 ring, 5 pinky |
| **u** | Drop the calibration until reset |

Visiting each pose while closing and again while opening averages out the
sensors' hysteresis (3–5%).

**Checking the result.** For each finger the glove board shows how far its curve
is from the poses you matched, for example:

```text
  thumb  kept its previous calibration: its reading changed only 16 counts, staying near 1078 (sensor missing or loose?)
  index  kept its previous calibration: its sensor read 0 or 4095 at poses 1 2 3 4 5 6 7 8 9 10 11 (loose wire?)
  ring   not calibrated: its readings do not fit a curve. They were:
         closing 3070 2950 2610 2804 2650 2380 2702
         opening 2520 2760 2430 2890 2700 3010 3060
  middle typical error 8%, at most 17% of its travel (reading 2291 open, 928 closed)
To calibrate one finger again, fix its sensor and press its number: 1 thumb, 2 index, 3 middle, 4 ring, 5 pinky.
```

**A lead that comes and goes.** While a pose is saved, any of the ten samples
during which a sensor touched 0 or 4095 is left out, so a brief dip does no
harm. If that leaves fewer than half of them, the pose cannot be used for that
finger, and the board says so at once: "Saved, but the index sensor read 0 or
4095 (loose wire?), so this pose cannot be used for it… Fix it and press b to
redo the pose." A finger with any such pose gets no new curve, however well the
rest would fit. A flickering lead mixes zeros into every reading, and those
mixed readings can still fit a curve that is wrong.

**Previous curves.** A finger whose sensor read nothing keeps the curve it had
before this calibration: from an earlier calibration since reset, a loaded
file, or the one the board started with. "Nothing" means its reading barely changed (the
thumb above), or a pose could not be used (the index above). Without an earlier
curve the finger is not calibrated. A finger whose sensor did read but whose
readings do not fit, like the ring finger here, did not match the hand, and its
old curve is dropped; its reading at every pose is shown. After a reset (every
F5) only the startup file's curves are there to keep.

If a sensor moves while a pose is being saved, the board names it: "Saved, but
the index sensor varied by 1700 counts: the finger moved or a wire is loose.
Press b to redo it."

The board redoes a pose automatically in two cases:

- A finger there is over 20% of its travel off its curve, and over 3 times the
  typical pose. This happens if, for example, you forgot to bend at that pose.
- One finger fits no curve, but leaving out that pose fixes it.

Press **a** to keep the calibration anyway. A finger whose curve misses by more
than 15% overall is left uncalibrated. Above about 10% typical error, calibrate
again and match the hand more carefully.

**Keeping it.** The calibration is used as soon as it finishes. After every
calibration (all fingers, one finger, or accepted with **a**) the board prints
a `#define FLEX_CALIBRATION { … }` line with all five curves, and
`scripts/glove-terminal.py` saves it as a new file; see below. A failed
calibration prints no line and saves nothing. Calibrate again after moving a
sensor or changing a divider resistor.

## Saved calibrations

Calibrations are kept in `calibration/glove/`, one file each, tracked by Git
(commit them like code). The glove terminal names each by the time it was
saved, such as `2026-12-09_15-42-10.h`. Every calibration gets a new file, one
finger (**1**–**5**) included; none is replaced. (Since December 9, 2026; this
works the same as the arm's calibrations in `calibration/arm/`.)

**Startup.** Each F5 builds the glove firmware with the most recent file (with
no time-named file, the first `.h` by name, such as an older `main.h`). The board
prints `Built-in calibration: calibration/glove/<file>` and follows it a second
later, without Enter. If a newer calibration was saved since that F5, the glove
terminal sends it in that second, so every restart uses the most recent one
while the terminal runs (`--no-auto-load` turns that off). Any key but z and i
in that second cancels the wait: **s** stays stopped, **Enter** follows now.

**Kept on the glove** (since December 9, 2026). Whenever the glove starts using
a calibration during a run (one you make with **c**, **1**–**5** or **a**, a
drop with **u**, or one loaded from the glove terminal), it also writes it to
its own flash and prints `Kept on the glove`. Every later start uses it, with no
laptop: after unplugging, and after flashing a firmware with the same built-in
file. The board then prints `Calibration stored on the glove: calibrated on the
glove (built in: calibration/glove/<file>)` instead of the `Built-in` line, and
the glove terminal sends nothing. A firmware built with another file (one saved
since, say by calibrating with the terminal running) starts from that file
again, until the next calibration or load. The IMU calibration (**z**) is kept
the same way.

The flash used is the XMC4700's last sector (256 KB at `0x0C1C0000`, see
[glove_store.h](../flexsensor/include/glove_store.h)). Flashing the firmware
leaves it alone, since the J-Link erases only the sectors the program needs;
**Erase Device (JLink)** clears it. Each calibration takes one 256-byte page,
written in about 5 ms; after about 1,000 the sector is erased (the glove stops
for a few seconds and says so) and the latest calibrations written back.

To go back to an older calibration, press **l** in the glove terminal and pick
it: that is a load, so it is kept. Deleting (or moving away) the newer files
changes only what the next build has built in; a calibration kept on the glove
since the older file was built in stays in use. To build with another file for one run, set `FLEX_CALIBRATION_FILE` in
`flexsensor/Makefile` to its name (or `none` to start uncalibrated).

**Loading one while running.** In the glove terminal press **l**. It lists the
saved files, numbered, and marks the one the board starts with. Type a name
(`.h` optional) or its number and press Enter; Esc or an empty line cancels.
The terminal sends that calibration to the board, which uses it and starts
following: "Calibration loaded… Following". It lasts until the next reset,
when the most recent is loaded again. **l** stays in the terminal, so it never
reaches the board.

With screen instead of the glove terminal, nothing is saved or loaded: copy the
printed line into a new file in `calibration/glove/` yourself. Typing or pasting
a whole calibration line and Enter loads it the same way.

## Follow

With a calibration at startup the glove follows after a second; otherwise, or
after calibrating or **s**, press **Enter**. The glove sends each calibrated finger's closure (0 open to 1000
closed) every 50 ms, smoothed with an EMA. The hand moves each finger toward its
target at up to 200% of its travel per second. The glove status line shows the raw
readings and what is sent, for example `-> hand closed % T12 I30 M28 R-- P25`.
`--` means the finger is not sent and the hand holds it: it is not calibrated,
or its sensor read 0 or 4095 in that packet (a lead is off). The hand terminal
shows the same `--`.

A sensor stuck at an ordinary value, like the thumb at 1078 above, cannot be
told apart from a still finger. If that finger kept an old curve, the hand
follows the stuck reading, usually to fully open or fully closed. Fix the
wiring, or press **u** and calibrate again.

### A finger does not move

1. In the hand terminal, `--` for that finger means the glove did not calibrate
   it. A number that changes means the hand is moving it: check that servo's
   power and linkage.
2. In the glove terminal, find that finger in the calibration result. It says
   why, with the readings.
3. Check its sensor as in step 0 above, fix the wiring and press that finger's
   number (**1**–**5**) to calibrate it alone.

Hand firmware built before December 2, 2026 showed a held finger as a number
(0 after calibration, which ends open) instead of `--`.

## The curve

Each finger uses a divider-shaped curve from its ADC reading `x` to closure:

```text
u = (x - mid) / half          (the calibrated readings span u = -1..1)
closure = (a + b·u) / (1 + d·u)
```

A flex sensor's resistance changes roughly evenly with bend. The voltage divider
that turns resistance into a voltage curves the reading into exactly this shape,
with its pole where the reading would reach 0 or 4095. It is fitted by linear
least squares (`flexsensor/source/flex_fit.c`). The fit is rejected if the pole
falls inside the calibrated readings, and readings past the calibrated range are
not extended beyond halfway to the pole. So, unlike a quadratic, the curve
can never turn back on itself.

We simulated a sensor in a divider, a hand finger that bends unevenly with servo
travel, matching off by 3 or 8 degrees, and 4% hysteresis. Each of 300 runs used 7
poses each way. Errors are in % of the finger's travel:

| Model | Typical error | Turned back within the range |
| --- | --- | --- |
| Linear | 8–11% | never |
| Quadratic | 4–6% | in up to 293 of 300 runs |
| Cubic | 3.5–6% | in up to 59 of 300 |
| Piecewise through the poses | 3.6–6% | in up to 147 of 300 |
| **Divider-shaped** | **3.4–6%** | **never** |

Published flex sensor work mostly fits quadratic or cubic polynomials of voltage to
angle ([±5° over 0–90°](https://arxiv.org/pdf/2607.07968),
[cubic](https://arxiv.org/pdf/2607.15422)). One study found resistance roughly
linear in angle, with the divider causing the curve, and 3–5% hysteresis
([JBPE](https://www.jbpe.ssau.ru/index.php/JBPE/article/download/9429/3464)).
Sensors also vary from unit to unit
([SparkFun](https://www.sparkfun.com/tutorials/270)), so each one needs its own
calibration.

## Settings

Glove, in `flexsensor/Makefile`:

| Setting | Default | |
| --- | --- | --- |
| `FLEX_CAL_LEVELS` | 7 | poses per direction, 3–11 |
| `FLEX_CAL_SAMPLES` | 10 | readings averaged per pose |
| `FLEX_MIN_SPAN` | 100 | fewest ADC counts between open and closed for a finger to be calibrated |
| `FLEX_EMA_ALPHA` | 0.5 | smoothing; 1 = off |

Hand, in the root `Makefile`:

| Setting | Default | |
| --- | --- | --- |
| `FINGERS_SPEED_PCT_S` | 200 | most finger travel per second, % |
| `FINGERS_LINK_HOLD_MS` | 250 | hold this long after the last packet |

The hand's pulse limits are the same as in its other modes: thumb 1100 → 2400 µs,
other fingers 2100 → 600 µs.

## Packet

`library/finger_packet.h`, 22 bytes, the same framing as the camera's position
packet:

```text
A5 5A | 46 | seq | 0F | valid | thumb index middle ring pinky (u16 LE, 0..1000) | roll pitch (i16 LE) | checksum u16
```

Bit *i* of `valid` marks finger *i* as a target. The hand holds the others.
Bits 5 and 6 mark the IMU's roll and pitch, which only the arm board uses
([glove IMU](imu.md#packet)). Packets from glove firmware before December 9,
2026 are 18 bytes (length 0B, no angles) and are still accepted. The hand board
must be reflashed to read the 22-byte packets.

The arm board's XBee receive interrupt (`modules/xbee.c`) parses camera and
glove packets from the same bytes; `modules/finger_link.c` does the hand's.

## Verification, December 1–2, 2026

On the boards, December 2: the hand followed the glove at 20 packets per
second. Middle, ring and pinky calibrated with 7–8% typical error. The fingers
that did not calibrate had wiring faults: a sensor reading 0, one stuck at a
fixed value, and one that briefly read 4095. The diagnostics above were added
for these cases, and on the boards they named the index's dropouts. Keeping
old curves, leaving out samples with a lead off, not sending a finger whose
lead is off, and calibrating one finger are tested in simulation but not yet
run on the boards.

- `tests/test_glove.c`: the curve fit and every calibration step (back, not read,
  stop, redo, accept, drop, saved line), with simulated sensors that vary from unit
  to unit, a missing sensor and a broken one.
- `tests/test_glove_loop.c`: runs the glove board's real main loop. A simulated user
  copies the hand at all 14 poses, then holds two poses. The test checks the
  packets, the messages, following within 6%, and that the printed line gives back
  working curves. It also checks a sensor that connects before pose 12 (named in
  the status line, readings shown, the hand holds it), a sensor that moves while a
  pose is saved, and one stuck at a fixed value. Calibrating a second time with
  the thumb stuck and the index lead off keeps both fingers' first curves; the
  index is not sent while its lead is off, then follows again.
- `tests/test_glove.c` also checks that a finger whose readings do not fit loses
  its old curve, that a calibration where nothing fits keeps every old curve,
  that a lead off for 6 of every 10 reads keeps the old curve while 1 in 10 still
  calibrates, and that calibrating one finger moves and changes only that one
  (or keeps its curve when its sensor is missing).
- `tests/test_glove_loop.c` also calibrates the middle finger alone after a full
  calibration: only its valid bit is sent during the poses, only its result is
  printed, and all five follow afterwards.
- `tests/test_fingers.c`: runs the hand board's real loop with the UART's two-byte
  receive buffer, checking the speed limit, holding, turning back, and `--` for a
  finger the glove stops sending.
- `tests/test_finger_packet.c` and `tests/test_dual_debug_setup.py` cover the packet
  and the paired launch for both board pairs.
- `tests/test_glove_terminal.py` runs the glove terminal on a pseudo-terminal: keys
  reach the board (Enter as a carriage return), a calibration line arriving in
  pieces is saved, only complete lines are accepted, the file keeps one line, and
  the saved file loads in the glove's own startup code. On the boards, screen
  holding the glove port gives the "in use" message.
- The hand board (`fingers`, `rob`) and glove board (`glove`, `flex-cal`) firmware
  built from a clean copy with no warnings. Both generated configurations include
  the XBee UART on USIC2 channel 0.
