#!/usr/bin/env python3
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]


def version_key(path):
    for part in reversed(Path(path).parts):
        match = re.fullmatch(r"(?:tools_|JLink_V)?(\d+(?:\.\d+)*)([a-z]?)", part)
        if match:
            return tuple(map(int, match[1].split("."))), match[2]
    return (0,), ""


def choose(label, candidates, override=None, valid=None):
    candidates = [Path(override).expanduser()] if override else candidates
    usable = [p for p in candidates if p.is_file() and os.access(p, os.X_OK)]
    if valid:
        usable = [p for p in usable if valid(p)]
    if not usable:
        raise ValueError(f"Cannot find {label}. Install it or supply the corresponding path option; see --help.")
    return max(usable, key=lambda p: (version_key(p), str(p)))


def render(value, paths):
    if isinstance(value, dict):
        return {k: render(v, paths) for k, v in value.items()}
    if isinstance(value, list):
        return [render(v, paths) for v in value]
    return paths.get(value, value) if isinstance(value, str) else value


def generate(root, paths):
    template = json.loads((root / "scripts/workspace-template.json").read_text())
    workspace = render(template, paths)
    if re.search(r"@[A-Z]+@", json.dumps(workspace)):
        raise ValueError("Unresolved workspace template token")
    destination = root / "exo.local.code-workspace"
    if destination.exists():
        backup = destination.with_name(destination.name + f".{uuid.uuid4().hex}.bak")
        shutil.copy2(destination, backup)
        print(f"Backed up existing workspace: {backup.name}")
    destination.write_text(json.dumps(workspace, indent=4) + "\n")
    return destination, workspace


def library_tasks(workspace):
    """One "Exo: Get libraries <project>" task per board project (robot, glove)."""
    tasks = [t for t in workspace["tasks"]["tasks"] if t["label"].startswith("Exo: Get libraries ")]
    if not tasks:
        raise ValueError('Workspace template has no "Exo: Get libraries" tasks')
    return tasks


def main():
    parser = argparse.ArgumentParser(description="Detect Mac tools and create the local Exo VS Code workspace.")
    parser.add_argument("--tools", help="ModusToolbox tools_X.Y directory")
    parser.add_argument("--gdb", help="Full path to arm-none-eabi-gdb")
    parser.add_argument("--jlink", help="Full path to JLinkGDBServerCLExe")
    parser.add_argument("--skip-libraries", action="store_true", help="Skip make getlibs for an already prepared checkout")
    parser.add_argument("--no-open", action="store_true", help="Do not open VS Code")
    args = parser.parse_args()
    if sys.platform != "darwin":
        parser.error("Use setup-windows.ps1 on Windows.")

    home = Path.home()
    tool_bases = [home / "Applications/ModusToolbox", home / "ModusToolbox", Path("/Applications/ModusToolbox")]
    tool_candidates = [p / "make/start.mk" for base in tool_bases for p in base.glob("tools_*")]
    if args.tools:
        tool_candidates = [Path(args.tools).expanduser() / "make/start.mk"]
    tool_candidates = [p for p in tool_candidates if p.is_file()]
    if not tool_candidates:
        raise ValueError("Cannot find ModusToolbox. Install it or use --tools /path/to/tools_X.Y.")
    tools_dir = max(tool_candidates, key=version_key).parent.parent
    gcc_roots = [home / "Applications", home / "ModusToolbox", Path("/Applications"), Path("/opt/Infineon")]
    gdb_candidates = [p for base in gcc_roots for pattern in
                      ("mtb-gcc-arm-eabi/*/gcc/bin/arm-none-eabi-gdb", "tools_*/gcc/bin/arm-none-eabi-gdb")
                      for p in base.glob(pattern)]
    on_path = shutil.which("arm-none-eabi-gdb")
    if on_path:
        gdb_candidates.append(Path(on_path))
    gdb = choose("ARM GCC/GDB", gdb_candidates, args.gdb,
                 lambda p: all((p.parent / name).is_file() for name in
                               ("arm-none-eabi-gcc", "arm-none-eabi-objdump", "arm-none-eabi-nm")))
    jlink = choose("SEGGER J-Link", list(Path("/Applications/SEGGER").glob("JLink*/JLinkGDBServerCLExe")), args.jlink)
    make = shutil.which("make")
    if not make:
        raise ValueError("Cannot find make. Install Apple's command-line tools using xcode-select --install.")
    paths = {"@TOOLS@": str(tools_dir), "@COMPILER@": str(gdb.parent), "@GCCROOT@": str(gdb.parent.parent), "@GDB@": str(gdb),
             "@JLINK@": str(jlink), "@BASH@": "/bin/bash", "@MAKE@": make}
    for name in ("@TOOLS@", "@GDB@", "@JLINK@"):
        print(f"{name.strip('@')}: {paths[name]}")
    destination, workspace = generate(ROOT, paths)
    if not args.skip_libraries:
        for task in library_tasks(workspace):
            cwd = task["options"]["cwd"].replace("${workspaceFolder:exo}", str(ROOT))
            print(f"Running {task['label']} in {cwd}")
            subprocess.run([task["command"], *task["args"]], cwd=cwd,
                           env={**os.environ, **task["options"]["env"]}, check=True)
    print(f"Ready: {destination}\nSelect Exo: Launch robot (JLink) or Exo: Launch glove (JLink), then F5. "
          "F5 again continues past main.")
    if not args.no_open:
        code = shutil.which("code")
        subprocess.run([code, str(destination)] if code else
                       ["open", "-a", "Visual Studio Code", str(destination)], check=True)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print(f"Setup failed: {error}", file=sys.stderr)
        sys.exit(1)
