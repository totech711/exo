# Pixy camera board firmware

Imported from `pixy-7sigs` commit
`1de46b37cd290a952aa902cecb18ba604ff87a49` on November 30, 2026. The local
branch and `origin/pixy-7sigs` pointed to that same commit when imported.
This directory contains that branch's main program, Pixy/flex sources and
headers, dependency locks, and board support/configuration files.

The repository root builds the robotic arm. This directory is an independent
ModusToolbox application, excluded from the root build by `.cyignore`.
Its ELF/HEX name is `exo-camera`, its build directory is `camera/build/`, and
its shared dependencies are in `../../mtb_shared` relative to this directory.
Generated BSP files and dependency metadata remain ignored by Git.

Changes from the imported firmware:

- Corrected the invalid `#define PIXY_TEST 0 s`. `PIXY_TEST` is now set in
  `Makefile` (see Modes below).
- Made the non-test frame cache static so an initial busy response cannot
  retain uninitialized detections.
- Renamed the application and adjusted the shared-library path for this layout.

The Pixy driver and packet format are otherwise inherited from the branch.
Camera A selects P0.0; camera B selects P0.10; both use SPI1 channel 0.
The generated branch configuration sets SPI to 1 MHz and selects initially high.
Do not copy the arm's generated peripheral files here: its USIC1 channel 0 is
UART, while the camera board uses that channel for SPI.

## Modes

`PIXY_TEST` in `Makefile` selects the program:

- `0` (default): wrist band tracking. It reads every new image from both cameras.
  Each camera estimates the band center in each image from any listed colors it sees (`TRACK_COLORS`, one or more of `s1` to `s7`, default
  our five band colors), remembering where each ball is on the band. Roll takes
  the band balls as evenly spaced in `TRACK_BAND_ORDER`, their order around the
  band (`../context/hand-tracking-markers.md`). The middle value
  from the images since the last packet is that camera's reading. Both cameras
  together give the 3D position (`source/hand_track.c`; settings in `Makefile` and
  `include/hand_track.h`). After calibrating (**c** on the debug UART: the arm
  visits 18 points and the user matches each with the band), each camera has a
  fitted camera model (`source/track_calibrate.c`). The arm target is then the
  matching arm position, whatever the cameras' placement and rotation.
  `../scripts/camera-terminal.py` saves the printed calibration as a new file in
  `../calibration/arm/` (**l** there loads one while running); builds start with
  the most recent file there and follow it without Enter. **p** calibrates the position only. With knuckle
  balls (`TRACK_KNUCKLE_TOP`, `TRACK_KNUCKLE_BOTTOM`), the band's balls also give
  the hand's roll and the knuckle balls its pitch (`source/hand_orient.c`):
  **c** goes on to 9 hand poses after the points, **o** runs only those, and
  their line is saved in the same file. Without calibration,
  the target is relative to an origin set with Enter. Sends a position packet (`../library/track_packet.h`)
  over XBee every 50 ms (`source/xbee.c`, interrupt driven; timed by
  `source/cam_clock.c`, which uses SysTick) and prints a summary twice a second. It
  shows camera read errors and missing images separately from `no color`. Targets are valid
  while calibrating, and while following (after Enter) when both cameras see a listed color.
- `1`: Pixy diagnostic. Prints every detected object and the raw packet
  (`source/pixy_packet.c`) on the debug UART once a second; sends nothing.

The XBee UART (`XBEE_UART`, USIC2 channel 0, 9600 baud, TX P5.0) comes from the
`exo_pixy` branch's `design.modus`. The position packet library is shared with
the arm firmware through `SOURCES`/`INCLUDES` in `Makefile`.

See [dual-board setup](../context/dual-board-debug.md) for the confirmed probe
assignments, Mac launch instructions and the camera-to-arm tracking test.
