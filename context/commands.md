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

1. Set `DEMO ?= hand`, `DEMO ?= arm`, `DEMO ?= ik` or `DEMO ?= sweep` in `Makefile` and
   save it. `sweep` moves the arm along a smooth test path with the tracking steps
   ([details](dual-board-debug.md#sweep-test-is-the-vibration-from-the-steps)).
2. For the hand, set `HAND_DURATION_MS` (for example, `2000`). For the arm, set
   the intended `ARM_SERVO_ID`, distinct verified A/B positions, and duration.
3. Select **Exo: Launch (JLink)** in **Run and Debug** and press **F5**.
4. It builds and flashes, then pauses at `main`. Press **F5** again to continue.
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
folder. `scripts/camera-terminal.py` works like `screen` and also saves each
completed calibration (see below). Quit it with **Ctrl+C**:

```sh
lsof -t /dev/cu.usbmodem0005912143691 | xargs kill; sleep 1; python3 scripts/camera-terminal.py
```

Then launch **Exo: Arm + Camera** from `exo.dual.local.code-workspace` with F5.
Flash both boards from the same branch: the XBee packet between them carries
roll and pitch, so both need matching firmware.

### Camera board keys

Click the Pixy tab before pressing a key. Clear the area around the arm before
calibrating, following or setting the origin.

| Key | What it does |
| --- | --- |
| **c** | Full calibration: the arm visits 18 points; at each one put the band where the arm is, hold still and press **Enter**. Then the 8 hand poses for roll and pitch. |
| **o** | Hand poses only (roll and pitch). Keeps the camera calibration, which it needs, so run **c** at least once first. |
| **Enter** | While calibrating, saves the point or pose. Otherwise follows; when not calibrated, sets the origin and moves the arm to home. |
| **b** | Back one point or pose. |
| **a** | Keeps the calibration with the point it just flagged, as it is. |
| **s** | Stops. A stopped calibration keeps the previous one. |
| **u** | Drops the camera calibration (back to the hand frame settings). |

### Saving the calibration

A finished **c** prints a `#define TRACK_CALIBRATION …` line and a finished **o**
prints `#define TRACK_ORIENT_CALIBRATION …`. `scripts/camera-terminal.py` writes
each into `camera/include/track_calibration.h`, replacing the old line of the
same kind and keeping the other. The next F5 rebuilds the camera firmware, so it
starts calibrated. A stopped or failed calibration prints no line, so the saved
one stays. Other options: `--port` for a different camera port, `--no-save` for a
terminal only.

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
