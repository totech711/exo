# Open and debug Exo

For the arm and Pixy boards together on Mac, use the
[two-board launch instructions](dual-board-debug.md). The paired workspace is
`exo.dual.local.code-workspace`, with **Exo: Arm + Camera** as its launch choice.

Install VS Code, ModusToolbox (including ARM GCC), SEGGER J-Link, and Git first.
Install the recommended Cortex-Debug and ModusToolbox extensions when VS Code
offers them. Mac also needs Python 3 and Apple's command-line tools (`make`).

The setup scripts find installed tool paths automatically, fetch project
libraries with `make getlibs`, and create `exo.local.code-workspace`. They select
the newest detected tool version and back up an existing local workspace before
replacing it. They do not build, flash, or run the firmware.

## Windows: first setup after cloning

In PowerShell, from your clone's folder:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\setup-windows.ps1
```

For your current checkout, first run:

```powershell
cd C:\Users\tsubasao\mtw\exo
```

`ExecutionPolicy Bypass` applies only to this PowerShell process; it does not
change the system's execution policy. The script searches `C:\Infineon\Tools`,
`C:\ModusToolbox`, your user `ModusToolbox` and `Applications` directories, and
the usual SEGGER directories. Custom installations can use `-ToolsPath`,
`-GdbPath`, and `-JLinkPath` arguments instead of editing JSON.

## Mac: first setup after cloning

From your clone's folder:

```sh
python3 scripts/setup-mac.py
```

For your current checkout, first run:

```sh
cd /Users/tsubasao/Documents/classes/EECS373/exo
```

The script searches common system and user installation directories. Custom
installations can use `--tools`, `--gdb`, and `--jlink`; see `--help`.

If libraries are already fetched, use `-SkipLibraries` on Windows or
`--skip-libraries` on Mac. Add `-NoOpen` / `--no-open` to configure without opening
VS Code. A failed library fetch must be resolved before building; rerun setup
after correcting the network or dependency error.

## Open it again later

Windows, from the project folder:

```powershell
code .\exo.local.code-workspace
```

Mac, from the project folder:

```sh
code ./exo.local.code-workspace
```

If `code` is unavailable, use **File → Open Workspace from File…** in VS Code
and choose `exo.local.code-workspace`.

## Run a test

1. Set `DEMO ?= hand`, `DEMO ?= arm`, `DEMO ?= ik`, `DEMO ?= sweep` or `DEMO ?= imu` in
   `Makefile` and save it. `sweep` moves the arm along a smooth test path with the tracking steps
   ([details](dual-board-debug.md#sweep-test-is-the-vibration-from-the-steps)).
   `imu` keeps the arm at home and turns and tilts its hand with the glove's roll and pitch, no
   cameras: from the glove board's packets (`ORIENT=glove`, the default) or an LSM303 wired to the
   arm board (`ORIENT=imu`, SDA P0.5, SCL P0.11).
   With `DEMO ?= track`, `ORIENT ?= glove` (the default) takes roll and pitch from
   the glove board's packets, `camera` from the wrist band, `imu` from an LSM303
   on the arm board ([details](imu.md)).
2. For the hand, set `HAND_DURATION_MS` (for example, `2000`). For the arm, set
   the intended `ARM_SERVO_ID`, distinct verified A/B positions, and duration.
3. The fingertip force sensors run alongside every demo except `rob` and light
   the user LEDs on contact; set `FSR ?= 0` to leave them off
   ([details](fsr.md)).
4. Select **Exo: Launch (JLink)** in **Run and Debug** and press **F5**.
5. It builds and flashes, then pauses at `main`. Press **F5** again to continue.
   Disable other breakpoints to observe continuous movement.

## Open the serial terminals

Use a separate Mac terminal tab for each board (115200 baud). Open both before
launching so you can see the startup messages.

Each command first quits any program still using that board's port, such as an
old `screen` session in another tab, a closed tab or a detached session. Then it
opens the port. If nothing is using the port, the first part does nothing.

**Tab 1, arm board** (probe 591215250 since December 6, 2026; `DEMO=track`
messages, or typed `DEMO=ik` targets). It only prints status, so `screen` is
enough:

```sh
lsof -t /dev/cu.usbmodem0005912152501 | xargs kill; sleep 1; screen /dev/cu.usbmodem0005912152501 115200
```

**Tab 2, Pixy camera board** (probe 591214369). Run it from the repository
folder. `scripts/camera-terminal.py` works like `screen`, saves every calibration
as a new file in `calibration/arm/`, and loads saved ones with **l** (see below).
Quit it with **Ctrl+C**:

```sh
lsof -t /dev/cu.usbmodem0005912143691 | xargs kill; sleep 1; python3 scripts/camera-terminal.py
```

Then launch **Exo: Arm + Camera** from `exo.dual.local.code-workspace` with F5.
Flash both boards from the same branch: the XBee packet between them carries
roll and pitch, so both need matching firmware.

### Camera board keys

Click the Pixy tab before pressing a key. Clear the area around the arm before
calibrating, following or setting the origin: **when the board starts with a
saved calibration (the newest in `calibration/arm/`), the arm follows the band
about a second later, without Enter.**

| Key | What it does |
| --- | --- |
| **c** | Full calibration: the arm visits 18 points; at each one put the band where the arm is, hold still and press **Enter**. Then the 9 hand poses for roll and pitch (the hand turns both ways). |
| **p** | Position only: the 18 points, no poses. The orientation calibration in use stays. |
| **o** | Hand poses only (roll and pitch). Keeps the camera calibration, which it needs, so run **c** or **p** at least once first. |
| **l** | (`camera-terminal.py`, not the board) Load a saved calibration: it lists `calibration/arm/`; type a file name (`.h` optional) or its number, then **Enter**. The arm follows it right away. **Esc** cancels. |
| **Enter** | While calibrating, saves the point or pose. Otherwise follows; when not calibrated, sets the origin and moves the arm to home. |
| **b** | Back one point or pose. |
| **a** | Keeps the calibration with the point it just flagged, as it is. |
| **s** | Stops. A stopped calibration keeps the previous one. |
| **u** | Drops the camera calibration (back to the hand frame settings). |

### Saving and loading calibrations

Every **c**, **p** or **o** that changes the calibration prints the whole
calibration in use (the camera line, the orientation line once it is calibrated,
then `#define TRACK_CALIBRATION_END`). `scripts/camera-terminal.py` saves that
as a new file in `calibration/arm/`, named by the time, such as
`2026-12-07_15-42-10.h`. A stopped calibration that changed nothing saves
nothing. The files are tracked by git, so commit the ones to keep.

- **Startup:** the camera firmware is built with the most recent file in
  `calibration/arm/`, and follows it about a second after it starts, without
  Enter. If a newer file was saved since that build, the camera terminal sends
  it in that second. So every restart uses the most recent calibration while
  the terminal runs, without F5. With no file it starts uncalibrated.
- **Use another one now:** press **l** in the camera terminal and pick it.
- **Go back to an older one:** delete (or move out of the folder) the newer
  files.
- **Terminal not running when the board started?** Press **l** and pick the
  most recent file, or restart the board with the terminal running.

Other options: `--port` for a different camera port, `--dir` for another folder,
`--no-save` to save nothing (**l** still loads), `--no-auto-load` to keep the
board's built-in calibration when it starts.

### Quitting and finding the ports

Quit `screen` with **Ctrl-A**, then **K**, then **Y**. Closing a terminal does not
stop the arm.

These device names are for our two boards: each is `/dev/cu.usbmodem000`, the
board's J-Link probe number, then `1`. After moving to another board, find its
probe number with `ShowEmuList` in J-Link Commander. List the connected ports with:

```sh
ls /dev/cu.usbmodem*
```

Only one program can use a port at a time. The commands above free it first.
To see what is using a port without quitting it:

```sh
lsof /dev/cu.usbmodem*
```

If it is `screen`, go to its tab. If you cannot find the tab, list the sessions:

```sh
screen -ls
```

Then bring one into the current tab, replacing `SESSION_ID` with its number:

```sh
screen -d -r SESSION_ID
```

See [two-board debugging](dual-board-debug.md) for the full tracking test.

### Hand and glove boards

For the hand and glove (`python3 scripts/setup-dual-debug.py --pair glove`, then
**Exo: Hand + Glove**), open one terminal tab per board. Calibrate and follow from
the glove terminal (**c**, Enter at each pose, then Enter). See
[glove calibration](glove-calibration.md). The glove's IMU calibrates from the
same terminal: **z**, then Enter at each of four poses (flat, fingers up,
fingers down, thumb side up; [details](imu.md)). Both are saved, in `calibration/glove/` and
`calibration/imu/`, and every glove build uses the most recent of each.

Glove board (probe 591215290), with the terminal that saves every calibration
as a new file in `calibration/glove/` and loads a saved one with **l** (quit it
with Ctrl+C). The glove starts following the most recent file there without
Enter; see [saved calibrations](glove-calibration.md#saved-calibrations):

```sh
lsof -t /dev/cu.usbmodem0005912152901 | xargs kill; sleep 1; python3 scripts/glove-terminal.py
```

Hand board (probe 591215224, built from the root project with `DEMO=fingers`):

```sh
lsof -t /dev/cu.usbmodem0005912152241 | xargs kill; sleep 1; screen /dev/cu.usbmodem0005912152241 115200
```

### Arm and glove boards

After calibrating with the hand, plug in the arm (probe 591215250) and the glove,
run `python3 scripts/setup-dual-debug.py --pair arm-glove` once, then open
`exo.arm-glove.local.code-workspace` and select **Exo: Arm + Glove**. One F5
builds and flashes the arm with `DEMO=track` (roll and pitch from the glove's
IMU) and the glove with its most recent finger and IMU calibrations. Use the
glove terminal above for the glove; the arm terminal is its usual port,
`/dev/cu.usbmodem0005912152501`.

## Launch notes

Use the launch option with the **Exo:** prefix. Its build task and debugger
paths are embedded in the local workspace, so a fresh clone does not need
generated `.vscode/launch.json` or `.vscode/tasks.json` files. Existing generic
`Launch (JLink)` entries may still use old folder settings.

Keep each computer's `exo.local.code-workspace` local; do not copy it between
Mac and Windows. It is ignored by Git. The old
`mtb-example-xmc-empty-app.code-workspace` is no longer tracked in this change;
do not open it for the new setup. The example workspace is a portable template,
not the configured debug workspace. Rerun setup after relocating the toolchain.
