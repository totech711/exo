# Local VS Code setup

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
2. For the arm, also fill in `ARM_POSITION_A ?=` and `ARM_POSITION_B ?=` with
   verified raw position values. The generated UART configuration must be ready.
3. In VS Code's **Run and Debug** dropdown, select **Launch (JLink)**, then click
   the green triangle or press **F5**.
4. The generated configuration stops at `main`. Press **F5** again to continue
   into the selected test. This stop occurs before board initialization.

Use **Launch**, not **Attach**, to build and flash the selected test. The active
editor tab does not select the test; `DEMO` in `Makefile` does. These defaults are
shared through Git, while machine-specific debugger paths remain local.
