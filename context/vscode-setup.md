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
