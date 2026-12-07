# Open and debug Exo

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

1. Set `DEMO ?= hand`, `DEMO ?= arm` or `DEMO ?= ik` in `Makefile` and save it.
2. For the hand, set `HAND_DURATION_MS` (for example, `2000`). For the arm, set
   the intended `ARM_SERVO_ID`, distinct verified A/B positions, and duration.
3. Select **Exo: Launch (JLink)** in **Run and Debug** and press **F5**.
4. It builds and flashes, then pauses at `main`. Press **F5** again to continue.
   Disable other breakpoints to observe continuous movement.

## Open the serial terminal

Each command below first quits any program still using that board's port, such
as an old `screen` session in another tab, a closed tab or a detached session.
Then it opens the port (115200 baud). If nothing is using the port, the first
part does nothing.

The `ik` demo reads targets from, and prints to, the arm board's USB serial port:

```sh
lsof -t /dev/cu.usbmodem0005912152241 | xargs kill; sleep 1; screen /dev/cu.usbmodem0005912152241 115200
```

The number in the device name is specific to this board; run
`ls /dev/cu.usbmodem*` to find it on another one. Quit `screen` with
**Ctrl-A**, then **K**, then **Y**.

For the hand and glove (`python3 scripts/setup-dual-debug.py --pair glove`, then
**Exo: Hand + Glove**), open one terminal tab per board. Calibrate and follow from
the glove terminal (**c**, Enter at each pose, then Enter). See
[glove calibration](glove-calibration.md).

Glove board (probe 591215248), with the terminal that saves every calibration
as a new file in `calibration/glove/` and loads a saved one with **l** (quit it
with Ctrl+C). The glove starts following `calibration/glove/main.h` without
Enter; see [saved calibrations](glove-calibration.md#saved-calibrations):

```sh
lsof -t /dev/cu.usbmodem0005912152481 | xargs kill; sleep 1; python3 scripts/glove-terminal.py
```

Hand board (the arm board):

```sh
lsof -t /dev/cu.usbmodem0005912152241 | xargs kill; sleep 1; screen /dev/cu.usbmodem0005912152241 115200
```

To see what is using a port without quitting it:

```sh
lsof /dev/cu.usbmodem*
```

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
