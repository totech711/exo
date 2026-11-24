# Local VS Code setup

Use [commands.md](commands.md) for the copy/paste setup and opening commands.

## After cloning

Install VS Code, ModusToolbox with ARM GCC, SEGGER J-Link, and Git. Install the
recommended VS Code extensions. Mac also needs Python 3 and command-line tools.

From the repository folder, run one of:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\setup-windows.ps1
```

```sh
python3 scripts/setup-mac.py
```

Setup discovers installed tools, chooses the newest detected versions, fetches
libraries with `make getlibs`, and creates `exo.local.code-workspace`. Existing
local workspaces are backed up before replacement. Use the script's path options
for custom installations instead of manually editing JSON. It does not build,
flash, or run the board. A library-fetch failure must be fixed before building.

On an already prepared checkout, use `-SkipLibraries` on Windows or
`--skip-libraries` on Mac. Rerun setup if the tools move or are reinstalled.

## Opening and running

Open the local workspace with `code ./exo.local.code-workspace` (Windows also
accepts `.\exo.local.code-workspace`), or use **File → Open Workspace from File…**.
Do not open the old `mtb-example-xmc-empty-app.code-workspace` for this setup.

Select **Exo: Launch (JLink)** and press **F5**. Its prelaunch task builds the
selected demo, then the debugger flashes and pauses at `main`. Press **F5** again
to continue. The **Exo:** launch configuration contains explicit GDB, toolchain,
and J-Link paths, so stale generic Cortex-Debug settings do not control that
launch. Its build task also uses the detected tools directly. Both configurations
are embedded in the workspace; a fresh clone does not need `.vscode` files.

Set `DEMO ?= hand` or `DEMO ?= arm` in `Makefile` before launching. For hand,
`HAND_DURATION_MS ?= 2000` sets each gesture transition to approximately 2 seconds.
For arm, choose the intended ID, verified distinct A/B positions, and duration.
Disable breakpoints when observing continuous servo movement.

## How the local paths work

For Enter-guided flex calibration, the workspace also has
**Exo: Human hand calibration (PC)**. It prompts for serial ports, finger ID and
CSV filename, then runs the Python script in the integrated terminal. The two
boards must already be programmed and running. See
[human-hand calibration](human-hand-calibration.md#using-the-vs-code-rundebug-button)
for setup and the distinction between the MCU and PC launch entries.


The `.code-workspace` file is JSON. Its `folders` section loads the repository and
shared libraries, `settings` supplies editor preferences, `tasks` defines the
build, and `launch` defines the debugger session. Setup inserts the paths found
on that computer. `code .` opens only the folder and does not load these workspace
configurations. Keep the Mac and Windows local workspace files on their own
computers.

Git shares the setup scripts and portable example. It ignores local workspaces,
`.vscode`, generated build output and ModusToolbox session files. This change
removes the old machine-specific workspace, `.ninja_log`, and generated
`.modustoolbox/mtb_env.*` files from tracking while retaining local copies.
The current code should be committed and pushed normally; no history rewrite is
needed. Existing clones may lose the formerly tracked workspace when pulling its
removal, so use the generated local workspace first. Older branches may still
contain the old tracked files; continue using `exo.local.code-workspace` there.

Do not force-add generated configuration files. `.gitignore` cannot protect a
file that has been explicitly force-added or is already tracked. The portable
`exo.example.code-workspace` has no computer-specific tool paths and is not the
configured debug workspace.

## J-Link server starts but cannot connect

If the `gdb-server` terminal says `Connecting to J-Link failed` or
`Could not connect to J-Link`, the executable started but cannot access the USB
probe. This is separate from a missing GDB path and occurs before debugging the
application.

Connect the Mac or Windows computer to **X101**, the Relax Kit's debug USB
connector, with a USB data cable. X100 is the application USB connector; board
power alone does not establish a debug connection. See the [Infineon board
manual](https://www.infineon.com/assets/row/public/documents/30/44/infineon-board-user-manual-xmc4700-xmc4800-relax-kit-series-usermanual-en.pdf).
If the probe is absent from the USB device list, reconnect it and check the cable
and hub/adapter. If present, check whether another debugger session already owns
it. The team previously resolved this connection error by rechecking the cable.
