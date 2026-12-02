#!/usr/bin/env python3
"""Create a local VS Code workspace for two independently built XMC boards."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import re
import shutil
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]


def configure(workspace, arm_root, camera_root, arm_serial, camera_serial):
    arm_root, camera_root = Path(arm_root).resolve(), Path(camera_root).resolve()
    if arm_root == camera_root or camera_root in arm_root.parents:
        raise ValueError("Arm and camera need separate project/build folders.")
    if arm_root in camera_root.parents:
        relative = camera_root.relative_to(arm_root).as_posix()
        ignore = arm_root / ".cyignore"
        entries = ignore.read_text().splitlines() if ignore.is_file() else []
        if relative + "/" not in [line.strip() for line in entries]:
            raise ValueError(f"Exclude {relative}/ in the arm project's .cyignore before nesting projects.")
    for root in (arm_root, camera_root):
        if not (root / "Makefile").is_file():
            raise ValueError(f"No Makefile in project folder: {root}")
    for serial in (arm_serial, camera_serial):
        if not re.fullmatch(r"[0-9]+", serial) or int(serial) == 0:
            raise ValueError("Supply each board's numeric J-Link serial number, not its COM/USB serial port.")
    if int(arm_serial) == int(camera_serial):
        raise ValueError("Arm and camera must use different J-Link serial numbers.")

    result = deepcopy(workspace)
    base_launch = next((c for c in result["launch"]["configurations"]
                        if c.get("name") == "Exo: Launch (JLink)"), None)
    base_build = next((t for t in result["tasks"]["tasks"]
                       if t.get("label") == "Exo: Build"), None)
    if base_launch is None or base_build is None:
        raise ValueError("Run the normal workspace setup first; Exo launch/build configuration is missing.")
    if base_launch.get("servertype") != "jlink" or base_build.get("type") != "process":
        raise ValueError("Expected the standard Exo J-Link launch and process build task.")

    # Keep existing launch options and machine-specific tool paths untouched.
    result["folders"] = [f for f in result["folders"] if f.get("name") != "camera"]
    result["folders"].append({"name": "camera", "path": camera_root.as_posix()})
    base_launch["serialNumber"] = arm_serial
    libraries = next((t for t in result["tasks"]["tasks"]
                      if t.get("label") == "Exo: Get libraries"), None)
    if libraries is not None:
        libraries = deepcopy(libraries)
        libraries["label"] = "Exo: Get camera libraries"
        libraries["options"]["cwd"] = "${workspaceFolder:camera}"
        result["tasks"]["tasks"] = [t for t in result["tasks"]["tasks"]
                                    if t.get("label") != libraries["label"]]
        result["tasks"]["tasks"].append(libraries)
    for role, serial in (("Arm", arm_serial), ("Camera", camera_serial)):
        name = f"Exo: {role} board (JLink)"
        label = f"Exo: Build {role.lower()} board"
        folder = "${workspaceFolder:exo}" if role == "Arm" else "${workspaceFolder:camera}"
        build = deepcopy(base_build)
        build["label"] = label
        build.pop("group", None)
        build["options"]["cwd"] = folder
        if role == "Arm":
            # The paired run follows hand position packets from the camera
            # board over XBee.
            build["args"] = [a.replace("build TOOLCHAIN=", "build DEMO=track TOOLCHAIN=")
                             for a in build["args"]]
            if not any("DEMO=track" in a for a in build["args"]):
                raise ValueError("Cannot identify the standard build command to select DEMO=track.")

        launch = deepcopy(base_launch)
        launch.update(name=name, cwd=folder, serialNumber=serial,
                      executable=folder + "/build/last_config/" +
                      ("mtb-example-xmc-empty-app" if role == "Arm" else "exo-camera") + ".elf",
                      preLaunchTask=label, breakAfterReset=False)
        launch.pop("runToEntryPoint", None)
        # HEX paths are relative to each launch's cwd, as in the original setup.
        app = "mtb-example-xmc-empty-app" if role == "Arm" else "exo-camera"
        launch["preLaunchCommands"] = [f"exec-file build/last_config/{app}.hex"]
        for collection, key, item in ((result["tasks"]["tasks"], "label", build),
                                       (result["launch"]["configurations"], "name", launch)):
            collection[:] = [old for old in collection if old.get(key) != item[key]]
            collection.append(item)

    name = "Exo: Arm + Camera"
    # A native VS Code compound starts both adapters at once. In Cortex-Debug
    # 1.12.1 both can choose 50000 before either J-Link binds it. Launch the
    # camera only after arm initialization, when its ports are already bound.
    compounds = result["launch"].setdefault("compounds", [])
    compounds[:] = [c for c in compounds if c.get("name") != name]
    configurations = result["launch"]["configurations"]
    tasks = result["tasks"]["tasks"]
    paired = deepcopy(next(c for c in configurations if c["name"] == "Exo: Arm board (JLink)"))
    paired["name"] = name
    paired["chainedConfigurations"] = {
        "enabled": True,
        "waitOnEvent": "postInit",
        "detached": True,
        "lifecycleManagedByParent": True,
        "launches": [{"name": "Exo: Camera board (JLink)", "folder": "camera"}],
    }
    configurations[:] = [c for c in configurations if c.get("name") != name]
    configurations.append(paired)

    # Cortex-Debug starts chained launches by name from a folder's
    # .vscode/launch.json, never from the .code-workspace file, so the camera
    # launch and its preLaunchTask live in the camera folder.
    camera_launch = next(c for c in configurations if c["name"] == "Exo: Camera board (JLink)")
    camera_build = next(t for t in tasks if t["label"] == camera_launch["preLaunchTask"])
    configurations.remove(camera_launch)
    tasks.remove(camera_build)
    camera_vscode = {
        "launch.json": {"version": result["launch"]["version"], "configurations": [camera_launch]},
        "tasks.json": {"version": result["tasks"]["version"], "tasks": [camera_build]},
    }
    return result, camera_vscode


def write_with_backup(destination, data):
    if destination.exists():
        shutil.copy2(destination, str(destination) + f".{uuid.uuid4().hex}.bak")
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(data, indent=4) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-project", type=Path, default=ROOT / "camera")
    parser.add_argument("--arm-serial", default="591215224")
    parser.add_argument("--camera-serial", default="591214369")
    args = parser.parse_args()
    source = ROOT / "exo.local.code-workspace"
    workspace = json.loads(source.read_text())
    result, camera_vscode = configure(workspace, ROOT, args.camera_project,
                                      args.arm_serial, args.camera_serial)
    destination = ROOT / "exo.dual.local.code-workspace"
    write_with_backup(destination, result)
    for filename, data in camera_vscode.items():
        write_with_backup(args.camera_project.resolve() / ".vscode" / filename, data)
    print(f"Created {destination} and camera/.vscode/{{launch,tasks}}.json")
    print("Open the workspace in VS Code and select Exo: Arm + Camera, then F5.")
    print("Both sessions run past startup automatically unless a breakpoint is hit.")
    print("No firmware has been built, flashed, or started by this setup script.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError) as error:
        print(f"Dual-board setup failed: {error}", file=sys.stderr)
        sys.exit(1)
