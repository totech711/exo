# Debug the arm and Pixy boards together on Mac

## Confirmed board assignments — November 30, 2026

The user confirmed that the previously connected probe is the robotic arm.
After the camera board was plugged in, J-Link enumeration reported both IDs:

| Role | J-Link probe serial | Mac serial terminal port | Firmware |
| --- | --- | --- | --- |
| Robotic arm | `591215250` | `/dev/cu.usbmodem0005912152501` | Repository root, `DEMO=track` (paired launch) or `DEMO=ik` |
| Pixy cameras | `591214369` | `/dev/cu.usbmodem0005912143691` | `camera/`, `PIXY_TEST=0` (tracking) or `1` (diagnostic) |

**December 6, 2026:** the arm circuitry moved to the board with probe
`591215250` (it was `591215224`). The debug launches were regenerated with
`python3 scripts/setup-dual-debug.py --arm-serial 591215250 --camera-serial 591214369`.

These are two XMC4700 boards, each connected to the Mac through its X101 debug
USB connector. The J-Link serial selects the board for programming/debugging;
the `/dev/cu.*` port is for the application's UART terminal. Check current
port names with `ls /dev/cu.usbmodem*` if the USB devices change.

The camera firmware was imported from `pixy-7sigs`, commit
`1de46b37cd290a952aa902cecb18ba604ff87a49`. Its source and board configuration
are now tracked under `camera/`; no branch switching is needed to run both.
See [camera notes](../camera/README.md) for the small import fixes.

## Run both with one debug button

1. Open `exo.dual.local.code-workspace` in VS Code using **File → Open Workspace
   from File…**, or `code ./exo.dual.local.code-workspace`.
2. Select **Exo: Arm + Camera** in the Run and Debug dropdown.
3. Press F5 or the green launch button.

The arm session builds, flashes and starts first. Once it has initialized, it
launches the camera session, which then builds, flashes and starts the camera
board. Both run past startup automatically. Existing user breakpoints still
stop execution.
The camera board tracks the colored wrist band and sends arm targets to the arm
board over XBee; the arm (`DEMO=track`) follows it live. See
[camera-to-arm tracking](#camera-to-arm-tracking-over-xbee) below. For the
interactive IK terminal instead, use **Exo: Launch (JLink)** (Makefile default
`DEMO=ik`).

Select the arm or camera session in **CALL STACK** to inspect variables, pause,
step, or continue that board. A breakpoint on one board does not pause the
other. Stopping the arm session also stops the camera session; stopping only
the camera session leaves the arm running. Debugger stop is not a motor
torque-off command. Independent **Exo: Arm board (JLink)** and
**Exo: Camera board (JLink)** launches are also available. The original
**Exo: Launch (JLink)** entry in this workspace is bound to the arm probe and
still stops at `main`.

Open two terminal tabs at 115200 baud for the application I/O. Each command
first quits any program still using that port (for example an old `screen`
session), then opens it:

```sh
lsof -t /dev/cu.usbmodem0005912152501 | xargs kill; sleep 1; screen /dev/cu.usbmodem0005912152501 115200
```

```sh
lsof -t /dev/cu.usbmodem0005912143691 | xargs kill; sleep 1; python3 scripts/camera-terminal.py
```

The camera board's terminal is a small program that works like screen (Ctrl+C
quits), saves every calibration as a new file in `calibration/arm/`, and loads a
saved one with **l**; see [Saved calibrations](#saved-calibrations) below.
`screen /dev/cu.usbmodem0005912143691 115200` still works, without saving or
loading.

In the paired launch the first terminal shows each arm move; the second shows
what each camera sees and the position sent, about twice a second. The arm
prints when something changes, and repeats its status after 5 s with nothing
new: while holding, for example `not following; holding (camera A: no ball,
camera B: no ball)`; when still at its target, the `target … there` line with
the packet rate. So a terminal opened after the startup messages shows
something within 5 s (`TRACK_STATUS_REPEAT_MS` in `modules/track.c`). With
`DEMO=ik` the first terminal accepts IK coordinates instead.
Quit each `screen` session with Ctrl-A, K, Y (Ctrl-A, D only detaches it and
keeps the port busy; reattach with `screen -r`). Only one serial-terminal
program should own each port. Release any older debug session using either
probe before starting the paired launch.

## Camera-to-arm tracking over XBee

[Hand tracking](hand-tracking-markers.md): hand position (INFO1), and with the
camera calibration, the hand's roll (servo 2) and pitch (servo 3). See
**Hand orientation** below. Since December 9, 2026 the arm takes roll and pitch
from the glove's IMU by default (`ORIENT ?= glove`); build it with
`ORIENT=camera` to use the wrist band ([glove IMU](imu.md)).

**Wiring.** Each board has an XBee on USIC2 channel 0 at 9600 baud, 8N1:
camera board TX on **P5.0**, arm board RX on **P5.1** (P5.0 is its TX, unused).
Both XBee modules must be configured as a pair at 9600 baud, as for the earlier
flex-sensor link. This configuration comes from the `exo_pixy` (camera) and
`exo_arm` (robot) branches.

**Camera board** (`PIXY_TEST=0`, the default in `camera/Makefile`) follows the
**wrist band**, using any of its listed colors (`TRACK_COLORS`, all seven by default).
Every 50 ms, timed by a SysTick clock (`camera/source/cam_clock.c`), the board
sends a 14-byte arm target packet (`library/track_packet.h`): about 20 a second,
which the arm terminal shows as `packets/s`.

- **Every new image is used.** Between packets, the board keeps checking both
  cameras, about every 2 ms. "Busy" only means there is no new image yet. At 60
  images a second, that is about three per camera per packet.
- **Combining images.** Each camera finds the band center separately in each image,
  because the hand moves between them. Its reading is the middle value on each
  axis, so one image of something else does not move it when at least three show
  the band. Images without the band are skipped.
- **No new images.** A camera's last reading is reused for up to 150 ms
  (`TRACK_STALE_MS`). After that it counts as not seeing the band. It is short so
  an old position from one camera is not combined with new ones from the other for
  long.

Both cameras together give the band's 3D position. The control is absolute.
**Calibrated** (press **c**, see [Calibrating the cameras](#calibrating-the-cameras)):

```text
arm target = the arm position matching the band, limited to the range, then EMA
```

Calibration works with the cameras placed and turned any way that both see the
hand area. **Not calibrated**, the cameras must be set up as below, and:

```text
arm target = home + scale * (band center - origin), limited to the range, then EMA
```

- Each camera gives the direction to the band and the other gives its depth, so
  position does not depend on how far the band is from a camera. This assumes both
  cameras are level, at the same height and at 90° to each other, with their center
  lines crossing at the middle of the hand area.
- Hand axes: +x forward toward camera A, +y to the user's left, +z up. They match
  the arm's axes when the arm faces the same way as the user. If the arm faces the
  user, use negative X and Y scales to keep the same directions in the room.
- **Both cameras must see a listed color.** Otherwise the arm holds (calibrated,
  it goes on with one camera for a moment first; see **One camera for a
  moment** below). The camera
  terminal says why:

  | Camera text | Meaning |
  | --- | --- |
  | `A S1 S3 (160,104) 27/30` | Colors used, band center, and 27 of 30 new images since the last line showed the band |
  | `A no color 0/30` | The camera works, but its newest images do not show the band |
  | `A CANNOT READ CAMERA 0/0` | No new images and reads are failing: check wires, ground, power and the SS pin |
  | `A NO NEW IMAGES 0/0` | The camera answers, but has no new images |
  | `[3 read errors, last: checksum]` | Failed reads since the last line, added to any of the above |

  A few read errors do not stop tracking. Frequent ones mean an SPI or wiring
  problem. **Keep SPI mode 3.** The team confirmed the cameras use "SPI with SS".
  For the Pixy2 protocol we use, the published camera firmware (`spi2.cpp`) uses
  mode 3 with or without SS. Mode 0 is only in the driver for Pixy 1.0
  compatibility. Pixy's porting guide also says mode 3, and to drive SS low for
  each byte, as we do. (Pixy's Arduino library with SS uses mode 1, and the guide's
  clock details do not match mode 3.) Our board uses mode 3 at about 1 MHz. Check
  the wiring and try a lower speed first.
- **Height is the average of both cameras.** By default, a mismatch does not stop
  the arm. The camera terminal shows `CHECK` when the height difference has changed
  by over 40 mm since the origin. One camera may then be following something else,
  which can make x or y wrong too, and averaging does not fix that. To hold
  instead, set `TRACK_MAX_Z_GAP_MM` (for example, 80) in `camera/Makefile`.
- Nothing is sent as valid until the origin is set. In the **camera terminal**,
  **Enter** sets the origin and **s** stops following. The origin is the average
  of the next 10 good readings (`TRACK_ORIGIN_SAMPLES`, at least half a second):
  ones with new images in which both cameras see the band. Missed readings are skipped. On each axis, the lowest and
  highest quarter (2 of 10) are left out of the average. Variation never rejects
  the origin, but the terminal shows how much the readings varied. If that is large
  with a still band, the arm target will be noisy too, so fix the color or lighting
  first. It gives up after 100 readings plus twice `TRACK_ORIGIN_SAMPLES`.
  **After it is set, the arm moves to home.** Reset clears the origin.

### Calibrating the cameras

Calibration replaces the camera layout rules, `TRACK_SCALE` and the origin. It
learns each camera's view from positions the user matches. The cameras can then be
turned (even 90° or upside down), tilted, at different heights, and at any angle
to each other, as long as both see the whole hand area.

1. Press **c** in the camera terminal. The arm visits 9 positions twice, 18 points
   in all: home (117, 0, 43), then the corners of a box around it (x 97–137,
   y −70–70, z 10–76 mm). It moves at the normal tracking speed.
2. At each point, wait for the arm to stop. Put the band where your hand matches
   the arm's wrist, hold it still and press **Enter**. Ten readings are averaged
   (about half a second), and the arm goes on to the next point.
3. After the last point, the board fits a camera model to each camera: a 3 × 4
   projection matrix fitted by least squares (DLT, `camera/source/track_calibrate.c`).
   That model covers each camera's position, direction, rotation and lens, and the
   size and direction of your hand area. Afterwards the board combines both cameras'
   pixels into an arm position directly.

**Point order.** The terminal names each point as it comes up. Points 10–18
repeat points 1–9 in the same order (`TRACK_CAL_ROUNDS` = 2). Positions are the
wrist axis in arm mm (x forward, y left, z up):

| Points | Name | x, y, z (mm) |
| --- | --- | --- |
| 1 and 10 | home (middle) | 117, 0, 43 |
| 2 and 11 | forward, left, up | 137, 70, 76 |
| 3 and 12 | forward, right, up | 137, −70, 76 |
| 4 and 13 | back, right, up | 97, −70, 76 |
| 5 and 14 | back, left, up | 97, 70, 76 |
| 6 and 15 | back, left, down | 97, 70, 10 |
| 7 and 16 | back, right, down | 97, −70, 10 |
| 8 and 17 | forward, right, down | 137, −70, 10 |
| 9 and 18 | forward, left, down | 137, 70, 10 |

Home is the middle of the tracking range on every axis (`library/track_range.h`).
The corners are home ± 20 mm in x, ± 70 mm in y and ± 33 mm in z
(`TRACK_CAL_DX_MM`, `TRACK_CAL_DY_MM`, `TRACK_CAL_DZ_MM` in
`camera/include/hand_track.h`). The order comes from the `spot` table in
`camera/source/hand_track.c`.

| Key | During calibration |
| --- | --- |
| **Enter** | Save this point (both cameras must see the band) |
| **b** | Go back one point |
| **a** | Use the calibration even though a point is being redone |
| **s** | Stop; the previous calibration (or none) stays in use |
| **c** | Start again (also starts it the first time) |
| **p** | Start again, the points only (keeps the orientation calibration) |
| **o** | Calibrate only the hand orientation (needs the camera calibration) |
| **u** | Outside calibration: drop the calibration, and the orientation, until reset |
| **l** | In `camera-terminal.py`: load a saved calibration (stops a calibration in progress) |

**Matching the arm.** The terminal names each point with the arm's directions:
forward = reaching out (+x), left = the arm's left (+y), up = +z. What matters is
matching the arm **the same way every time**. The scale and direction are learned,
so the hand area can be bigger than the arm's, and you can mirror the arm if you
face it. A hand area 1.5 to 2 times the arm's helps, because placement errors are
then small compared with the moves. Keep the band turned the same way, since each
camera sees its own side of it.

**Checking the result.** The board reports how far each point is from the position
calculated from its pixels: "The points are 6 mm (typical) and at most 14 mm…".
That shows how consistently the arm was matched. Above 15 mm, calibrate again. If
one point is over 20 mm off and over 3 times the typical point, the arm goes back
there to redo it, for example after forgetting to move the band. Press **a** to
use the calibration anyway.

In simulation, cameras turned by 90° or −35°, tilted, at 80° to each other and
with lens distortion fitted as well as two level cameras at 90°. **The error comes
from how consistently the user matches the arm**:

| Placement error (each axis, hand mm) | 9 points | 18 points (default) | 27 points |
| ---: | ---: | ---: | ---: |
| 5 mm (hand area 1.4–1.8×) | 4.9 mm | 3.5 mm | 3.0 mm |
| 10 mm (hand area 1.5×) | 8.9 mm | 6.2 mm | 5.7 mm |
| 20 mm (hand area 1.5×) | 21 mm | 13 mm | 12 mm |

These are RMS arm errors over the whole tracking range. Visiting the 9 positions
twice works about as well as 27 different ones. It also lets one forgotten move be
found: with 18 points the bad point was found in 99% of simulated cases, and with
9 points in 75%. Set the number of rounds with `TRACK_CAL_ROUNDS` (1 to 3) in
`camera/Makefile`.

### Saved calibrations

The calibration is used as soon as it finishes. After every run that changed it
(**c**, **p** or **o**: finished, accepted with **a**, or a **c** stopped
during the poses, which keeps its new camera calibration), the board prints the whole calibration in use: the
`#define TRACK_CALIBRATION { … }` line (camera models), the
`#define TRACK_ORIENT_CALIBRATION { … }` line once the orientation is calibrated,
then `#define TRACK_CALIBRATION_END`. `scripts/camera-terminal.py` saves each as
a new file in `calibration/arm/` and says "Saved the calibration (…) as …":

- Each is named by the time it was saved, such as `2026-12-07_15-42-10.h`
  (`_2` is added if two land in the same second). No file is ever replaced.
- A run stopped with **s** before anything changed saves nothing.

**Startup.** `camera/Makefile` builds the camera firmware with the most recent
file: the last of the time-named files by name (`TRACK_CALIBRATION_FILE`, read
through `camera/include/track_calibration.h`). Without any, it uses the first
`.h` file by name, such as one you named yourself. At every start the board
prints which one ("Built-in calibration: calibration/arm/2026-12-07_15-42-10.h",
or "none"). It then follows about a second later (`TRACK_START_WAIT_MS`),
without Enter: "Calibration calibration/arm/2026-12-07_15-42-10.h: following in
1 s". Any key in that second cancels it (**s** stays stopped, **Enter** follows
at once). With no file it starts uncalibrated ("Not calibrated:
calibration/arm/ had no calibration when this was built").

**The most recent calibration at every restart.** The board has no storage of
its own: a restart goes back to the calibration it was built with. So when the
camera terminal sees the "Built-in calibration:" line and a newer file has been
saved since that build, it sends that file during the second the board waits
("The board started with …, so the most recent saved calibration was sent: …").
The arm then follows it, without ever moving to the old one. If the terminal was
not running when the board started, press **l**. `--no-auto-load` keeps the
built-in one. To go back to an older file, delete (or move away) the newer ones.
To build with a particular one, `make TRACK_CALIBRATION_FILE=2026-12-07_15-42-10.h`,
or `none` for no calibration (with `--no-auto-load`, or the terminal sends the
most recent).

**Loading while running.** Press **l** in the camera terminal. It lists the
files, marking which ones hold the orientation and which one builds start
with. Type a name (`.h` optional) or its number and press **Enter**. The terminal
sends the file's lines to the board, which uses them and follows at once
("Camera calibration loaded. Following…", then "Orientation loaded…"). A file
with no orientation line drops the orientation in use. Loading saves no new file.

With screen, nothing is saved: copy the `#define` lines into a new file in
`calibration/arm/` yourself. **u** drops the calibration only until reset.
**Calibrate again after moving or turning a camera.**

### Hand orientation (servo 2 roll, servo 3 pitch)

With knuckle balls set (`TRACK_KNUCKLE_TOP`, `TRACK_KNUCKLE_BOTTOM` in
`camera/Makefile`; S7 violet on top and S3 yellow below), **c** goes on after the 18 points: the
camera calibration is saved and in use, then the arm goes home and shows 9 hand
poses. **o** runs only the poses, keeping the camera calibration. At each pose,
hold the band where your hand matches home, turn and tilt your hand like the
arm's, hold still and press **Enter**. **s** during the poses keeps the camera
calibration and the previous orientation calibration.

| Pose | The arm's hand | Calibrates |
| --- | --- | --- |
| 1 | palm down, level | both |
| 2, 3, 4 | turned 30°, 60°, 80° counterclockwise | roll (servo 2) |
| 5 | turned 45° clockwise | roll (servo 2) |
| 6, 7, 8, 9 | fingers up 40°, up 20°, down 20°, down 40° | pitch (servo 3) |

Counterclockwise and clockwise are as you see the arm's hand from where you
calibrate: counterclockwise is servo 2 going down. Until December 9, 2026 poses 2
to 4 turned 45°, 90° and 135° clockwise (servo 2 up) and pose 5 counterclockwise;
we turn counterclockwise first, so they were flipped. Servo 2 goes only 85° down
from palm down (`ARM_HAND_FORWARD_ROLL_DEG`), so pose 4 stops at 80°. Turn the way
the arm's hand turns, or the mirror of it if you face the arm; the calibration
learns which, and following then turns the arm the same way. Turning the other way
from the arm's turn (counterclockwise while it turns clockwise) learns the mirror,
so following turns the arm opposite to your hand. It also learns where each band ball sits around the
wrist, so the color order on the band does not matter. The result shows each
part's typical error and which balls it uses: "Roll (servo 2): typical error 3
degrees, from wrist balls S1 S2 S4". A part that does not fit keeps its previous
calibration, and its line says why and what is in use, for example "Roll (servo 2):
did not fit: the poses do not line up: typical error 25 degrees, and at most 20
fits. … The previous roll calibration is still in use, so the arm turns as before
this run. Press o to try again." The header then says "(pitch only)" or "(roll
only)". If neither fits, nothing changes, and both lines say why. The reasons:

- **no ball located at two of the poses**: no wrist ball (roll) or knuckle ball
  (pitch) was seen at two of the poses that turn or tilt the hand;
- **your hand turned about 0.1 times as far as the arm's**: the hand moved much
  less or more than the arm (0.3 to 3 times fits, `TRACK_ORIENT_MIN_GAIN`,
  `TRACK_ORIENT_MAX_GAIN`);
- **the poses do not line up**: a typical error over 20 degrees for roll or 15 for
  pitch (`TRACK_ORIENT_MAX_ROLL_RMS`, `_PITCH_RMS`), for example pose 5 turned the
  same way as pose 2 instead of clockwise, or a ball color mixed up.

Until December 9, 2026 a roll that did not fit was printed like one that did,
without the typical error, so it was easy to miss. All three runs that day (00:33,
03:11, 04:58) kept the roll learned on December 8 at 05:59. That roll turned the
arm's hand opposite to ours, so `calibration/arm/2026-12-09_05-24-33.h` is the
04:58 file with only the roll gain negated (written by hand); delete it to go back.

**Seeing the balls.** Both cameras must see the band. A ball that only one
camera sees is placed at its distance from the band center, learned while both
cameras saw it, so each ball needs only one camera after that. Start palm down
with the top knuckle ball in both cameras' view. **Mount both cameras above hand
height**: a camera below the hand sees the palm-side ball while the other sees the
back, and at the first pose neither ball is then in both views. During the poses
the status line shows what is located: `-> orientation pose 3 of 9 (hand turned
90 degrees), located: S1 S4 top`.

**Following.** The status line adds the hand's roll and pitch when measured:
`-> arm 117 0 43, roll 35, pitch -10`. Without wrist balls the roll holds, and
without knuckle balls the pitch holds; the position goes on. The arm moves servos
2 and 3 at the same speed limit as the rest. Servo 2's palm-down position is at
85° (about 371), so from palm down it turns 85° counterclockwise and about 151° clockwise.
Turning further stops at servo 2's limit, as servo 3 does at its limits. Only the
forward hand orientation is turned and tilted.

**Mounting the robotic hand** (remounted December 6, 2026; turned on servo 2
December 8 so it turns both ways). The palm must be
parallel to servo 2's axis, with the fingers pointing out along the arm. Then
servo 2 turns the hand like a forearm and servo 3 tilts it like a wrist, so your
roll and pitch map straight onto them, and palm down is the level hand. To mount
it at the angle the code expects:

1. Start the IK terminal (**Exo: Launch (JLink)**, `DEMO=ik`, F5 twice). Type
   `2 0` and `2 200` and watch which way the hand turns as the value rises.
2. Type `2 0` and attach the hand with its palm facing sideways: turned 90° from
   palm down the way servo 2 turns as its value falls (counterclockwise as you see
   it when calibrating), fingers pointing out along the arm.
3. Type `117 0 43`: the arm goes home with the hand level and servo 2 at about
   371 (85°), its palm-down position (`ARM_HAND_FORWARD_ROLL_DEG`). The palm
   should face straight down. At 90° (about 392) it sat about 5° clockwise
   (servo 2 up), so on December 9 it moved to 85°.

From palm down the hand then turns 85° counterclockwise (to servo 2 = 0) and
about 151° clockwise (to 1000). Pose 4 turns 80° counterclockwise, so keep
`ARM_HAND_FORWARD_ROLL_DEG` at 80° or more. If you mirror the arm, match the arm's turn the mirror way;
calibration learns which. If the palm is not flat at home, find the servo 2
value where it is (`2 <value>`) and set `ARM_HAND_FORWARD_ROLL_DEG` in
`modules/arm_config.h` to its angle (`modules/arm_calibration.c` converts:
371 is 85°, 392 is 90°, about 4 units per degree). A lower angle turns the palm
counterclockwise, the way pose 2 turns. The backward hand orientation would need palm down 180° further,
beyond servo 2's travel, so the arm no longer uses it: a target only it reaches
(above and behind the base) fails with "hand roll servo (2) out of range". Until
December 8 palm down was at servo 2 = 0, which allowed the backward orientation
but let the hand turn only one way.

`ARM_HAND_PALM_DOWN_PITCH_DEG` (root `Makefile`) is servo 3's tilt from level for
palm down: 0 for this mount. The first mount had the palm facing along servo 2's
axis; that needed −90, and servo 2 could then only spin the hand about the palm,
never tip it onto its side, so roll could not be mirrored.

**Following.** Calibrated, **Enter** starts following without an origin, and the
arm goes to the position matching the band. The status line shows
`band at arm 130 -40 60 mm, mismatch 1 px`. The mismatch shows how far the two
cameras' pixels are from matching one place, normally a few pixels. `CHECK: cameras
disagree by N px` appears when it stayed above 15 px for a whole status line, so
a camera probably sees something else or has moved. During a fast move it can
spike briefly, because one camera sees the new place first. `TRACK_DIST_A_MM` and
`TRACK_DIST_B_MM` still set how big the band looks in each image. Set them to
about each camera's distance to the hand area.

**One camera for a moment** (December 9, 2026). When one camera loses the band,
the arm goes on with the other for up to 300 ms after both last saw it
(`TRACK_ONE_CAM_MS` in `camera/Makefile`, 0 = off). One camera gives a line of
sight, not a place, so the arm goes to the point on that line nearest to the last
position both cameras gave. That camera then sees moves across its view but not
toward or away from it, and roll and pitch hold. The status line shows
`band at arm 128 -8 59 mm from camera A alone (B lost it 150 ms ago)`. After that
time the arm holds: `-> arm holds, camera B has not seen a listed color for over
300 ms`. When both see the band again it follows as usual. Following on one camera
starts only after both cameras have seen the band since **Enter**, and only when
calibrated: not calibrated, the arm holds whenever either camera loses the band.
In the calibration test, a 43 mm move made on camera A alone was followed to
within 15 mm (the part of the move along A's line of sight is the part missed).

**Band center.** The cameras do not need to see the same colors; each needs at
least one. In each camera:

1. Listed colors within the band's size of each other (`TRACK_BAND_MM`, 100 mm)
   form a group. The group with the most colors is used (then the largest area),
   so one larger background object does not replace a band with two visible colors.
   **With only one visible color, a background object can still be picked.**
2. The camera remembers where each ball is relative to the center, and estimates
   the center from whichever balls it sees. A simple average would jump whenever
   a ball appears or disappears.
3. Remembered positions follow the visible balls as the wrist rolls
   (`TRACK_BAND_LEARN_MS`, 150 ms), and the center moves slowly to the middle of
   the known balls (`TRACK_BAND_RECENTER_MS`, 2.7 s). Balls not seen for 5 s are
   forgotten (`TRACK_BAND_MEMORY_MS`). These are times, so they do not depend on
   the cameras' image rate.

Before setting the origin, hold the band still for a few seconds with as many
balls as possible visible to both cameras. If balls are learned after that, the
target can drift slowly by up to the band radius times the scale (about 18 mm for
a 35 mm radius at 0.5).

In simulation (a still hand, each visible ball detected 60% of the time, arm target
error relative to its mean, before EMA), one color gave a position 36% of the time.
The band did 86% of the time, with an error of 9.5 mm rms for a simple average and
about 1 mm with remembered positions. This is not a hardware measurement.

Using every image helps with brief, random misses, not with a color the camera
keeps missing. In simulation, with a still hand and each ball detected 30% of the
time, both cameras had a position in 95% of packets (50% with one image every
85 ms) when misses were random, but only 53% (51%) when each lasted about 300 ms.
With camera A seeing a wrong object in 5% of images, the middle value needed 1.8 arm
moves a second, compared with 11 for an average (and 3.3 before).

**Balls leaving the image.** A ball cut off by the image edge reports a center
too far inward, which can pull the band center with it. Objects within 2 px of the
edge (`TRACK_EDGE_PX`, 0 = off) are therefore ignored, and the other balls'
remembered positions keep the center steady. In simulation, with the camera
distance set correctly, this cut the worst band-center error while the band slid
out of view and back from 12.6–13.8 mm to 8.6–10.6 mm at 150–300 mm. Readings
with a position dropped from 100% to about 90%, because there is none when only
edge balls are visible.

Two settings matter more:

- **`TRACK_DIST_A_MM` and `TRACK_DIST_B_MM` must match the real distances** from
  each lens to where the center lines cross. If the cameras are closer than these,
  the band looks larger than the code allows for (`TRACK_BAND_PX`), so its balls are
  split into separate groups and the center jumps. With cameras at 300 mm set to
  600, a band at 200 mm had a worst error of 30 mm.
- **Keep the band inside both images.** At distance D, the band center can move
  about ±(0.58 D − 48) mm sideways and ±(0.36 D − 48) mm up and down with every
  ball in view, if the origin is at the image center (60° × 40° view, 35 mm band
  radius, 25 mm balls). Raise `TRACK_SCALE` until the arm's whole range fits:

| Cameras at | Sideways | Up/down | Smallest `TRACK_SCALE` |
| ---: | ---: | ---: | ---: |
| 200 mm | ±67 mm | ±25 mm | 1.73 |
| 300 mm | ±125 mm | ±61 mm | 0.70 |
| 450 mm | ±212 mm | ±116 mm | 0.41 |
| 600 mm | ±298 mm | ±170 mm | 0.29 |

  Set the origin with the band near the middle of both images. A larger scale makes
  the arm move more for each mm of hand movement, so noise is larger too.

**Choosing colors.** Set `TRACK_COLORS` in `camera/Makefile` to one or more Pixy
signatures, such as `s4`, `s1 s4` or `s1,s4`. The build stops on anything other
than `s1` to `s7`. Each number must be the same color on both cameras. **List only
colors on the band**; for a single ball, list only its color. Readings show which
colors each camera is using, such as `A S1 S3 (160,104)`. If you change the
colors, also change `TRACK_BAND_ORDER`, their order around the band, or leave it
empty ([order around the band](hand-tracking-markers.md)).

**If a camera only detects balls up close,** the band alone may not fix it. Use
`PIXY_TEST=1` at the working distance. If the ball is listed but smaller than
`TRACK_MIN_SIZE_PX` (4) in `w` or `h`, try 3. If it is not listed, check the lens
focus, then the PixyMon settings below. Larger balls help too.

**PixyMon settings.** These are saved on each camera, so check both. This comes from
Pixy's published firmware source; the installed version may differ. Values seen on
one camera on December 1, 2026:

| Setting | Seen | Default | Try | Why |
| --- | ---: | ---: | ---: | --- |
| Max blocks per signature | **1** | 100 | 2 (all 7 colors) or 3 (up to 5) | The limit applies before pieces are merged. With 1, only the largest piece of each color is kept, so a background object can replace the ball and a split ball cannot be merged. Keep listed colors × this number at 15 or less (`PIXY_MAX_BLOCKS`) |
| Min block area | 20 | 20 | 8 | Counts matching pixels at half the sideways resolution, so 20 is about 40 px² in the positions we receive |
| Block filtering | 4 | 3 | 1 | 4 needs about 5 images in a row before a color is reported (1 needs about 2). It can then report the old position for up to about 2 images (1 for about 1) |
| Max merge dist | 5 | 7 | 7 | Joins nearby pieces of one color. It cannot help while Max blocks per signature is 1 |
| Signature 3 (yellow) range | **1.2** | 3.5 | raise slowly | Much narrower than the others, so yellow is easily missed. Signature 7 (violet, 2.0) is also narrow |
| Signature 4 (green) and 6 (blue) range | 3.0 | 3.5 | lower only if needed | Some background is detected as green or blue; see [the steps below](#fixing-false-green-or-blue) |
| Color code mode | Enabled | Enabled | Disabled | We do not use color codes. Teach colors with "Set signature", not "Set CC signature" |
| Min brightness, Camera brightness | 0.2, 50 | 0.2, 50 | adjust if needed | Lower Min brightness slightly only if the ball is dark |

Max blocks (100), Max tracking velocity (65), Signature teach threshold (3700) and
the default program (color connected components) are at their defaults. Keep them.
In the Camera tab, set the white balance, then turn off Auto White Balance and Auto
White Balance on power-up (on by default).

**Large background objects can erase balls.** After finding objects, the firmware
removes any object completely inside a larger one's box, even if they are different
colors. This uses every **taught** signature, not just those in `TRACK_COLORS`, so
leaving a color out of the Makefile does not prevent it. Look for large boxes around
the band in PixyMon. Remove that background, narrow that color's range, or back up
the settings and clear that signature.

Estimated share of a 2.5 cm ball's pixels that must match its color to be reported
(nominal lens, in focus):

| Distance | Ball size | Min block area 20 | Min block area 8 |
| ---: | ---: | ---: | ---: |
| 30 cm | 23 px | 9% | 4% |
| 45 cm | 15 px | 21% | 8% |
| 60 cm | 11 px | 38% | 15% |
| 75 cm | 9 px | 59% | 23% |
| 90 cm | 8 px | 84% | 34% |
| 100 cm | 7 px | never | 42% |

How often a color is reported with Block filtering, if the camera detects it in a
random 60% / 30% of images (simulated from the firmware's filter; the totals include
old positions):

| Block filtering | 60% detected | 30% detected |
| ---: | ---: | ---: |
| 4 (seen) | 45% | 1% |
| 3 (default) | 59% | 4% |
| 1 | 66% | 20% |
| 0 | 36% | 9% |

Change one setting at a time, and check for false detections with the band out of
view. Lower Min block area and Block filtering values can increase them.

Other settings in `camera/Makefile`: `TRACK_DIST_A_MM` and
`TRACK_DIST_B_MM` (lens to crossing point, 600), `TRACK_CAL_ROUNDS` (2),
`TRACK_EMA_ALPHA` (0.4), and, when not calibrated, `TRACK_CAM_B_ON_RIGHT` (1) and
`TRACK_SCALE` (0.5; or `_X`, `_Y`, `_Z`). Center pixels and focal lengths are
nominal values in `camera/include/hand_track.h`, used only when not calibrated.
Build with `PIXY_TEST=1` for the diagnostic that prints every object.

**Tracking range.** `library/track_range.h` sets the range for both boards:
x 91–143, y −86–86, z 0–86 mm. Its middle, **(117, 0, 43)**, is the arm's home
and corresponds to the origin set with Enter. Every whole-mm target in the range
uses the same IK pose (base facing the target, elbow bent down, hand forward), so
tracking cannot flip the arm; `tests/test_hand_track.c` checks all of them. Do
not extend the range toward x=0, y=0: near the base axis, tiny target changes
turn the base by up to 135°. At x=90 the elbow already reaches its limit. Beyond
±120° around the base, the IK turns the base about 180° to reach backward.
z stays at 0 or above until the table clearance is measured. Between targets the
joints move together, so the wrist can briefly leave the range (about z −2 to
95 mm in simulation), and the hand hangs below the wrist axis. Rerun the tests
after changing the range, arm geometry or servo calibration.

**Arm board** (`DEMO=track`) enables torque on servos 2–6, then follows the newest
target with the hand level. **There is no queue:** each packet replaces the last.
Smoothing (EMA) happens on the camera board, so replaced packets still count.

- **Short steps.** Every 50 ms (`TRACK_STEP_MS`), the arm takes one step toward the
  newest target: up to 3° per joint at 60°/s (`ARM_SPEED_DEG_S`). It can change
  direction at the next step instead of finishing a long move. Servos 2–6 start
  together and cover the same fraction of their remaining travel. The code keeps
  fractions of a servo unit between steps, so slow servos keep up (`modules/ik.c`).
- **Smoothness.** Each servo gets 40 ms longer than the step
  (`TRACK_STEP_OVERLAP_MS`), so steps blend together. The speed limit still holds.
- **Holding.** It starts no more steps if a target is not valid, is outside the
  tracking range or is rejected by the IK, or if no valid packet arrives for 250 ms
  (`TRACK_LINK_HOLD_MS`). The current step still finishes (up to 90 ms). **This is
  not an emergency stop.** Changes under `TRACK_DEADBAND_MM` (2 mm) are ignored.
- **First move.** The starting pose is unknown, so the first move is one slow move
  (5 s at 60°/s) that **cannot be interrupted** by **s**, losing the band or losing
  the link. A packet from during it is dropped, and the arm waits for a new one.
- **Not measured.** Each step starts from where the last one should have ended. The
  real servo positions are unknown, for example if a servo lags under load.
- **Messages.** While moving, the terminal shows the target, whether the arm is
  `moving`, `there` or `holding`, the packets received per second and the last
  commanded servo positions, at most twice a second. After 1 s without a packet it
  shows "no packets, holding" and the bytes received, then repeats every 2 s.
- **Timing.** Steps use a 1 ms SysTick clock (`modules/arm_clock.c`). Do not use
  SysTick for anything else in `DEMO=track`.

In a simulation of the full loop with the earlier camera timing (one image and one
packet every 85 ms, 60°/s, ideal servos), these are typical / worst times after the hand, band or link changes partway through a
large move, including camera, smoothing and radio delay. They are not hardware
measurements.

| | Finish each move (before) | Short steps (now) |
| --- | ---: | ---: |
| Arm turns after the hand reverses | 306 / 744 ms | 174 / 324 ms |
| Arm stops after the band is lost | 272 / 742 ms | 162 / 222 ms |
| Arm stops after the link is lost | 272 / 742 ms | 332 / 392 ms |
| Stops per second, hand swaying | 10.2 | 0.6 |
| Lag, hand swaying | 260 ms | 275 ms |

With short steps, changing the camera loop to use every image and send a packet
every 50 ms gives these times. This simulation also models when each image is
taken and uses many start times, so its "before" column differs slightly:

| | One image every 85 ms (before) | Every image, 50 ms packets (now) |
| --- | ---: | ---: |
| Lag, hand swaying | 285 ms | 246 ms |
| Arm turns after the hand reverses | 186 / 344 ms | 189 / 278 ms |
| Arm stops after the band is lost | 172 / 234 ms | 206 / 235 ms |
| Arm stops after the link is lost | 325 / 390 ms | 367 / 392 ms |

With random target changes partway through moves, the pose never flipped, the hand
tilted less than 3°, and the wrist reached z −1.3 to 93.1 mm (`tests/test_ik_step.c`).

**First test, servo power off.**

1. Teach each band color with the same signature number on both cameras in PixyMon
   under the final lighting, and remove objects of those colors from both views.
   If a color matches more than one signature, Pixy2 uses the lowest number, so
   keep the colors distinct. Back up the settings before clearing any.
2. Open both terminals, then start the paired launch. **Check the startup
   messages:** "Band tracking: colors S1 S2 S3 S4 S5 S6 S7" (your `TRACK_COLORS`) on the camera board and "Arm
   tracking" on the arm board. Builds started within about a second of each other
   with different settings sometimes kept the old program. If a message is wrong
   or a setting has no effect, stop debugging, delete `build/` and `camera/build/`
   (generated files only), and launch again. The camera terminal should then show
   the colors in A and B, most images showing the band (such as `27/30`), no read
   errors, the band position, and `zA-zB` near 0.
3. Move the band 100 mm forward, left and up. The matching position (x, y, z)
   should rise by about 100 each time. If not, check the distances, the camera B
   side and the alignment.
4. Press Enter in the camera terminal with the band still. Check that the arm
   terminal says "following the ball". Cover one camera: it should say "not
   following; holding".
5. If the arm terminal reports no packets, use the byte count (shown after 1 s,
   then every 2 s):
   - **0 bytes:** nothing reaches P5.1. Check XBee power, ground, pairing, camera
     P5.0 → XBee DIN, and XBee DOUT → arm P5.1.
   - **Bytes but none valid:** something arrives, but not our packets. Check that
     both XBees use 9600 baud and transparent mode, and that no other board (such
     as the glove) is sending. The displayed bytes may start partway through a
     packet. A complete one starts with `A5 5A 51`.

   **To test without the XBees,** turn servo power off, stop debugging and unplug
   both boards. Disconnect both XBees from P5.0 and P5.1, especially the arm XBee's
   DOUT, so two outputs never drive P5.1. Connect camera P5.0 to arm P5.1 and the
   boards' grounds together, then plug both in and launch again. If packets arrive,
   the boards and firmware work and the problem is in the XBees or their wiring.
   If not, check those two wires and the pins. Unplug both boards before rewiring.

**Then, with servo power on.** The arm board enables servo torque only when it
starts, so **turn servo power on before resetting it**:

1. Press **s** in the camera terminal and wait at least 5 s, in case the first
   move is still running. The newest arm status must be "not following; holding".
2. Clear the area, be ready to cut servo power, and turn it on.
3. Reset the arm board. This enables torque and makes it forget moves made
   without servo power. It should say "not following; holding".
4. Hold the band still and press **Enter** in the camera terminal. The arm moves
   slowly to home (about 5 s); **s** cannot interrupt this first move. Then move
   the band slowly. For the first test, use `ARM_SPEED_DEG_S ?= 30`: the first move
   then takes about 10 s, so wait at least that long in step 1 too. Check that the
   servos move smoothly from step to step. After the first move, **s** stops the
   arm after its current step, once the arm receives it.

The origin is lost whenever the camera board restarts, including every launch.
Until it is set, the arm receives packets but holds. A calibration is lost too,
except the one built in from `calibration/arm/`. **With one, the arm follows the
band as soon as the camera board starts**, without Enter, so clear the area
before a reset or launch. To calibrate with servo power on, follow steps 1–3, then press **c** instead of Enter. The arm
moves slowly to the first point, then follows the steps above.

### Sweep test: is the vibration from the steps?

`DEMO=sweep` moves the arm without cameras or XBee: one slow move to home, then a
smooth path using the same short steps as tracking. It goes side to side (±40 mm,
base) and up and down (±30 mm, shoulder, elbow and wrist), 3 cycles of 4 s each,
then holds at home. The path is perfectly smooth, so vibration during it comes
from the steps or the servos, not the cameras. Reset the arm board to run it again.

The paired launch always builds `DEMO=track`. To run the sweep, set `DEMO ?= sweep`
in the root `Makefile`, run **Exo: Launch (JLink)** (it stops at `main`; press F5
again), and check the startup line for the speed, step and overlap. Clear the area
and be ready to cut servo power; the first move cannot be interrupted.

Try one row at a time, changing only `TRACK_STEP_MS` and `TRACK_STEP_OVERLAP_MS`:

| Steps | Overlap | If only this row is smooth |
| ---: | ---: | --- |
| 50 | 40 (default) | The steps are fine; vibration while tracking comes from target noise |
| 50 | 0 | A new command seems to start from where the last one should have ended, so overlap makes it jump. Use 0 |
| 100 | 0 | The servos do not handle a command every 50 ms well. Use 100 ms steps |
| 100 | 50 | Longer, overlapping moves suit these servos. Use these values |

If every row vibrates, check servo power, ground and mechanical looseness, and try
`ARM_SPEED_DEG_S ?= 30`. Afterwards set `DEMO` back to `ik` (or leave it: the paired
launch uses `DEMO=track` anyway). `TRACK_STEP_MS` and `TRACK_STEP_OVERLAP_MS` apply
to tracking too.

### Fixing false green or blue

Signatures are S1 red, S2 orange, S3 yellow, S4 green, S5 cyan, S6 blue and S7
violet. Range scales the accepted color area around the taught color: from 3.0,
2.7 makes it 19% smaller, 2.4 makes it 36% smaller and 2.1 makes it 51% smaller.
Where ranges overlap, the lowest number wins. Narrowing green (S4) can therefore
turn the same background into cyan (S5) or blue (S6), so check all three after
each change. Parts of a blue ball can also be labelled cyan.

Work only on the camera that sees the false color, in this order:

1. Remove or cover the background, ideally with a plain, matte, neutral backdrop.
2. If white or gray things look blue or green, set the white balance under the demo
   lights, turn off both automatic white balance settings, and teach all the
   colors again.
3. Teach green and blue again from a bright, evenly lit part of the ball, without
   shadows, edges or background.
4. Lower that color's range by 0.3 at a time. After each step, check that S4, S5
   and S6 show nothing with the band out of view, and that the ball is still
   detected at the farthest and darkest places. If the ball is missed, go back one
   step.
5. If no range does both, back up the settings and clear that color **on that
   camera**. The other camera can keep using it, because the cameras do not need to
   see the same colors. If both cameras clear it, also remove it from
   `TRACK_COLORS`. Removing it only from `TRACK_COLORS` is not enough, because its
   large boxes can still erase balls.

If only dark areas are false, try Min brightness 0.25. It affects every color and
can hide darker balls, such as blue and violet.

## Build isolation

- Root application: `build/last_config/mtb-example-xmc-empty-app.elf`.
- Camera application: `camera/build/last_config/exo-camera.elf`.
- Root `.cyignore` excludes `camera/`, preventing duplicate main functions,
  mixed generated board code, and camera objects in the arm build.
- Each application has its own BSP `design.modus` and generated configuration.
  Arm USIC1 channel 0 is UART; camera USIC1 channel 0 is SPI.
- Both reuse the installed libraries in the repository's sibling `mtb_shared/`.
  The camera Makefile points to `../../mtb_shared` from its project directory.
- Cortex-Debug allocates GDB/SWO/console ports for each J-Link server, starting
  at 50000. A VS Code compound launch starts both servers at once, so both
  pick 50000 and the camera server exits with "Failed to open listener port
  50000". The paired launch is therefore a Cortex-Debug chained launch: the
  camera starts after the arm's `postInit` event, when the arm's ports are
  already bound. Avoid fixed port overrides. The paired launch does not
  provide synchronized reset or camera sampling.

## Regenerate the local workspace

On this Mac, `exo.local.code-workspace` already contains the installed tool
paths. Generate the paired workspace with:

```sh
python3 scripts/setup-dual-debug.py
```

The script defaults to the camera folder and probe assignments in the table.
It writes `exo.dual.local.code-workspace` plus `camera/.vscode/launch.json` and
`camera/.vscode/tasks.json`, backs up existing copies, and preserves the original
local workspace. The camera launch and build task must live in the camera
folder: Cortex-Debug starts chained launches from a folder's `launch.json`,
not from the `.code-workspace` file. In the Run and Debug dropdown the camera
entry appears as **Exo: Camera board (JLink) (camera)**. Neither workspace is committed:
the portable scripts, source code, and these instructions are tracked.
The setup script does not build, flash, or start either board.

For other boards, override the assignments explicitly:

```sh
python3 scripts/setup-dual-debug.py --arm-serial ARM_PROBE_NUMBER --camera-serial CAMERA_PROBE_NUMBER
```

Use numeric probe IDs, not COM port names. List probes with SEGGER J-Link
Configurator or J-Link Commander (`ShowEmuList USB`). Connecting one board at
a time establishes the mapping. The script rejects duplicate probe IDs and
nested camera projects that are not explicitly excluded from the arm build.

On a fresh Mac checkout, first follow [normal setup](commands.md), then generate
and open the paired workspace. Run **Tasks: Run Task → Exo: Get camera libraries**
once to create the camera application's dependency metadata before its first
build. The library task uses the same detected Mac tools as the arm setup.
Generated peripheral sources are produced by the build from each design file.
If either project's application name is changed, update its ELF/HEX launch paths.

References: [Cortex-Debug chained configurations](https://github.com/Marus/cortex-debug/wiki/Chained-Configurations),
[Cortex-Debug attributes](https://github.com/Marus/cortex-debug/blob/master/debug_attributes.md).

## Verification performed

Both Debug firmware builds completed on this Mac after the import. The camera
build generated SPI initialization at 1 MHz and both camera-select outputs from
its own `design.modus`. Workspace setup tests cover separate firmware paths,
probe assignment, duplicate-ID rejection, nested-project exclusion and repeatable
generation. The first board run used a VS Code compound launch: the camera probe
connected at 3.30 V, then its J-Link server exited because port 50000 was already
taken. The chained launch that replaced it has not yet been run on the boards;
runtime camera output remains to be checked.

**Camera calibration, December 1, 2026** (not yet run on the boards). Tests use
simulated cameras turned by 90° and −35°, tilted, at about 80° to each other and
with lens distortion, plus a hand area scaled per axis and turned 10°. Covered:

- exact fits
- rejected inputs (too few points, all on one plane, behind the camera)
- accuracy with placement errors
- finding a forgotten move, with and without a fit
- every calibration step: back, not seen, stop, redo, accept, drop
- calibrated following, limits and smoothing
- loading a saved line

The camera loop test runs the real main loop. A simulated user presses c, matches
all 18 points and presses Enter. The test checks each arm target, the messages,
following within 4 mm, and that the printed line gives back the same calibration.
The Debug firmware built from a clean copy without warnings: 37 KB flash and an
8 KB stack. With the ARM compiler, the deepest calibration path uses about 2.5 KB
of stack, so the 2 KB default would have overflowed.

**Hand orientation, December 5, 2026** (not yet run on the boards).
`tests/test_orientation.c` simulates the five wrist balls (unevenly spaced) and
the two knuckle balls on a hand that turns and tilts, the same turned and tilted
cameras, and a hand area scaled per axis. A ball counts as seen by a camera only
when its side faces that camera. Results:

| Case | Roll error | Pitch error |
| --- | --- | --- |
| Exact ball positions, user turning the same way or mirrored | 0° | under 1° |
| Balls 2 mm off, user's hand 4° off at each pose | 3.4° RMS | 3.5° RMS |
| Full c run with simulated cameras, then 300 random poses over the whole range | 2.8° RMS | 2.2° RMS |

All 300 following poses gave both roll and pitch. The tests also cover a pose
not saved while the knuckle balls are covered, **o** alone with a mirrored user,
a user who does not move (fails, previous kept), **s** during the poses after
**c**, covered balls while following, and loading a saved line. The camera loop
test, built with knuckle balls, checks the messages and packets for **o** before
calibrating, **c** going on to the poses, and **s** during them. On the arm,
`tests/test_track.c` checks that roll and pitch go into each step, are kept when
packets leave them out, and ignore changes under 2°; `tests/test_ik_step.c`
checks that servos 2 and 3 turn by the right amount within the speed limit and
stop at their limits. The camera and arm (`track`, `ik`, `sweep`) firmware built
without warnings.
