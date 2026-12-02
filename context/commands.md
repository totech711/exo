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

Arm board (`DEMO=track` messages, or typed `DEMO=ik` targets):

```sh
screen /dev/cu.usbmodem0005912152241 115200
```

Pixy camera board (**c** calibrates: the arm visits 18 points and you match each
one with the band and **Enter**. Then **Enter** follows. Not calibrated, **Enter**
sets the origin and moves the arm to home. **s** stops):

```sh
screen /dev/cu.usbmodem0005912143691 115200
```

Click the Pixy tab before pressing a key. Clear the area around the arm before
calibrating, following or setting the origin.

Quit `screen` with **Ctrl-A**, then **K**, then **Y**. Closing a terminal does not
stop the arm.

These device names are for our two boards. List the connected ports with:

```sh
ls /dev/cu.usbmodem*
```

If a port is busy, only one program can use it at a time. Find that program with:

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
