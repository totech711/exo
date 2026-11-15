# Local VS Code setup

## Opening the workspace on Windows

From PowerShell, open the `.code-workspace` file explicitly:

```powershell
cd C:\Users\tsubasao\mtw\exo
code .\mtb-example-xmc-empty-app.code-workspace
```

If the repository has moved, use its current folder in the `cd` command.
Alternatively, in VS Code choose **File → Open Workspace from File…** and
select `mtb-example-xmc-empty-app.code-workspace` in the project folder.

`code .` opens the folder without loading settings from the `.code-workspace`
file. It can work when all required paths are in User Settings, but opening
the workspace explicitly also loads its tool paths and shared-library folder.
If using a configured local copy named `exo.local.code-workspace`, open that
filename instead. The example workspace is a template and has no tool paths.

Once open, select **Launch (JLink)** in **Run and Debug**, then press **F5** to
build, flash and start debugging. It pauses at `main`; press **F5** again to run.
Disable any other breakpoints when observing continuous servo movement.

## Opening the workspace on Mac

From Terminal:

```sh
cd /Users/tsubasao/Documents/classes/EECS373/exo
code ./exo.local.code-workspace
```

If the `code` command is unavailable, use **File → Open Workspace from File…**
in VS Code, or run:

```sh
open -a "Visual Studio Code" ./exo.local.code-workspace
```

On November 15, 2026, `exo.local.code-workspace` was created on this Mac with
verified Mac paths for ModusToolbox 3.9, ARM GCC/GDB 14.2.1 and SEGGER J-Link.
This file is ignored by Git. Open this local workspace on this Mac.

The original `mtb-example-xmc-empty-app.code-workspace` contains Windows tool
paths, including a Windows executable under the macOS J-Link setting. Opening
that file can restore the `C:/Infineon/.../arm-none-eabi-gdb was not found` error:
workspace settings override User Settings. On another Mac, create and configure
its own local workspace using the setup instructions below.

The debug steps are the same: select **Launch (JLink)**, click the green triangle
or press **F5** (possibly **Fn+F5** depending on keyboard settings), then continue
past `main`.

## J-Link server starts but cannot connect

If the `gdb-server` terminal says `Connecting to J-Link failed` or
`Could not connect to J-Link`, the server executable has started but cannot
access the USB debug probe. This is separate from a missing GDB path and occurs
before debugging the application.

Connect the Mac to the Relax Kit's **X101 debug USB connector**, using a USB
data cable. X100 is the target/application USB connector; board power alone
does not establish a debugger connection. See the [Infineon board manual](https://www.infineon.com/assets/row/public/documents/30/44/infineon-board-user-manual-xmc4700-xmc4800-relax-kit-series-usermanual-en.pdf).
If the probe is missing from the Mac's USB device list, reconnect it and check
the cable and USB hub/adapter. If it is visible, check whether another debugger
session already owns it. Retry **Launch (JLink)** after resolving the connection.

## Tool paths and Git

VS Code tool paths belong to each computer. Git ignores `.vscode/`, personal `*.code-workspace` files, `.mtbqueryapi`, and `.cache/`. Only `*.example.code-workspace` templates are shared.

Keep using your existing local workspace if it already works. For a new computer:

1. Install ModusToolbox, the ARM toolchain, SEGGER J-Link, and the VS Code extensions recommended by `exo.example.code-workspace`.
2. Fetch dependencies with `make getlibs` and generate the local VS Code configuration with `make vscode` from a ModusToolbox-configured terminal. On Windows, use the ModusToolbox shell. These generated settings stay local.
3. Open the generated workspace. Alternatively, copy `exo.example.code-workspace` to `exo.local.code-workspace` in the repository root and open that copy.
4. Set the following paths for this computer in the local workspace's `settings` object, or in **Preferences: Open User Settings (JSON)**. Remove any conflicting paths from the local workspace and `.vscode/settings.json` when using User Settings.

| Setting | Value |
| --- | --- |
| `modustoolbox.toolsPath` | Installed ModusToolbox `tools_X.Y` directory |
| `cortex-debug.armToolchainPath` | Toolchain `bin` directory containing `arm-none-eabi-gdb` (`.exe` on Windows) |
| `cortex-debug.JLinkGDBServerPath` | Full path to the installed J-Link GDB server executable |
| `clangd.path` | Full path to clangd, only if using that extension |

Use forward slashes in JSON paths, including on Windows. Replace obsolete `cortex-debug.gccPath` settings with `cortex-debug.armToolchainPath`. Check any OS-specific settings such as `cortex-debug.JLinkGDBServerPath.windows` for stale paths too. The supplied debug launch configurations use J-Link, so OpenOCD paths are only needed if you switch debug servers.

When first pulling the change that stops tracking the old workspace, Git may remove its previously tracked copy. Before that pull, copy any workspace settings you want to keep into `exo.local.code-workspace`. Afterward, configure the Windows tool paths once; future pulls will leave that local file alone.

ModusToolbox exports can regenerate `.vscode` and workspace files, so recheck local paths after running `make vscode`. Do not add computer-specific paths to the shared example or force-add ignored configuration files.

## Running a hand or arm test

The generated `Launch (JLink)` configuration runs the `Build` task before
flashing and starting the debugger. That task uses the defaults in `Makefile`,
so terminal arguments are not required:

1. Set `DEMO ?= hand` or `DEMO ?= arm` in `Makefile` and save it.
   For the hand, `HAND_DURATION_MS ?= 2000` sets each gesture transition to
   approximately 2 seconds; increase it for slower movement.
2. For the arm, also fill in `ARM_POSITION_A ?=` and `ARM_POSITION_B ?=` with
   verified raw position values. The generated UART configuration must be ready.
3. In VS Code's **Run and Debug** dropdown, select **Launch (JLink)**, then click
   the green triangle or press **F5**.
4. The generated configuration stops at `main`. Press **F5** again to continue
   into the selected test. This stop occurs before board initialization.

Use **Launch**, not **Attach**, to build and flash the selected test. The active
editor tab does not select the test; `DEMO` in `Makefile` does. These defaults are
shared through Git, while machine-specific debugger paths remain local.
