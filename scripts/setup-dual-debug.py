#!/usr/bin/env python3
"""Create a local VS Code workspace that builds, flashes and runs two XMC boards with one F5.

  python3 scripts/setup-dual-debug.py                     # Exo: Arm + Camera (Pixy tracking)
  python3 scripts/setup-dual-debug.py --pair glove        # Exo: Hand + Glove (flex sensors)
  python3 scripts/setup-dual-debug.py --pair arm-glove    # Exo: Arm + Glove (glove IMU, tracking)

Each glove build uses the most recent finger and IMU calibrations saved in
calibration/glove/ and calibration/imu/.

The root project is always the arm/hand board. Run the normal workspace setup
(scripts/setup-mac.py) first: this reads its exo.local.code-workspace.
"""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import re
import shutil
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
ROOT_APP = "mtb-example-xmc-empty-app"

PAIRS = {
    "camera": {
        "main_role": "Arm", "partner_role": "Camera", "project": "camera",
        "main_demo": "track", "partner_demo": None, "partner_app": "exo-camera",
        "name": "Exo: Arm + Camera", "workspace": "exo.dual.local.code-workspace",
        # The arm board's probe since December 6, 2026 (context/dual-board-debug.md)
        "main_serial": "591215250", "partner_serial": "591214369",
    },
    "glove": {
        "main_role": "Hand", "partner_role": "Glove", "project": "flexsensor",
        "main_demo": "fingers", "partner_demo": "glove", "partner_app": "mtb-example-xmc-empty-app",
        "name": "Exo: Hand + Glove", "workspace": "exo.glove.local.code-workspace",
        # The hand board and the glove board (context/commands.md; the glove's
        # probe since December 9, 2026). The arm board is a third board
        # (591215250). If the boards change, pass --main-serial and --partner-serial.
        "main_serial": "591215224", "partner_serial": "591215290",
    },
    "arm-glove": {
        # After calibrating with the hand: the arm (roll and pitch from the
        # glove's IMU, ORIENT=glove) and the glove. The camera board, flashed
        # with Arm + Camera, only needs power.
        "main_role": "Arm", "partner_role": "Glove", "project": "flexsensor",
        "main_demo": "track", "partner_demo": "glove", "partner_app": "mtb-example-xmc-empty-app",
        "name": "Exo: Arm + Glove", "workspace": "exo.arm-glove.local.code-workspace",
        "main_serial": "591215250", "partner_serial": "591215290",
    },
}


def select_demo(build, demo):
    build["args"] = [a.replace("build TOOLCHAIN=", f"build DEMO={demo} TOOLCHAIN=") for a in build["args"]]
    if not any(f"DEMO={demo}" in a for a in build["args"]):
        raise ValueError(f"Cannot identify the standard build command to select DEMO={demo}.")


def configure(workspace, main_root, partner_root, main_serial, partner_serial, pair="camera"):
    spec = PAIRS[pair]
    main_role, partner_role = spec["main_role"], spec["partner_role"]
    main_root, partner_root = Path(main_root).resolve(), Path(partner_root).resolve()
    # Cortex-Debug finds a chained launch's folder by its full path or base name,
    # so the partner's workspace folder is named after its directory.
    folder = partner_root.name
    if main_root == partner_root or partner_root in main_root.parents:
        raise ValueError(f"{main_role} and {partner_role.lower()} need separate project/build folders.")
    if main_root in partner_root.parents:
        relative = partner_root.relative_to(main_root).as_posix()
        ignore = main_root / ".cyignore"
        entries = ignore.read_text().splitlines() if ignore.is_file() else []
        if relative + "/" not in [line.strip() for line in entries]:
            raise ValueError(f"Exclude {relative}/ in the root project's .cyignore before nesting projects.")
    for root in (main_root, partner_root):
        if not (root / "Makefile").is_file():
            raise ValueError(f"No Makefile in project folder: {root}")
    for serial in (main_serial, partner_serial):
        if not re.fullmatch(r"[0-9]+", serial) or int(serial) == 0:
            raise ValueError("Supply each board's numeric J-Link serial number, not its COM/USB serial port.")
    if int(main_serial) == int(partner_serial):
        raise ValueError(f"{main_role} and {partner_role.lower()} must use different J-Link serial numbers.")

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
    result["folders"] = [f for f in result["folders"] if f.get("name") != folder and
                         Path(f.get("path", "")).expanduser().resolve() != partner_root]
    result["folders"].append({"name": folder, "path": partner_root.as_posix()})
    base_launch["serialNumber"] = main_serial
    libraries = next((t for t in result["tasks"]["tasks"]
                      if t.get("label") == "Exo: Get libraries"), None)
    if libraries is not None:
        libraries = deepcopy(libraries)
        libraries["label"] = f"Exo: Get {partner_role.lower()} libraries"
        libraries["options"]["cwd"] = "${workspaceFolder:" + folder + "}"
        result["tasks"]["tasks"] = [t for t in result["tasks"]["tasks"]
                                    if t.get("label") != libraries["label"]]
        result["tasks"]["tasks"].append(libraries)

    for role, serial, cwd, app, demo in (
            (main_role, main_serial, "${workspaceFolder:exo}", ROOT_APP, spec["main_demo"]),
            (partner_role, partner_serial, "${workspaceFolder:" + folder + "}", spec["partner_app"],
             spec["partner_demo"])):
        label = f"Exo: Build {role.lower()} board"
        build = deepcopy(base_build)
        build["label"] = label
        build.pop("group", None)
        build["options"]["cwd"] = cwd
        if demo is not None:
            # The paired run always uses these modes, whatever the Makefile default.
            select_demo(build, demo)

        launch = deepcopy(base_launch)
        launch.update(name=f"Exo: {role} board (JLink)", cwd=cwd, serialNumber=serial,
                      executable=cwd + f"/build/last_config/{app}.elf",
                      preLaunchTask=label, breakAfterReset=False)
        launch.pop("runToEntryPoint", None)
        # HEX paths are relative to each launch's cwd, as in the original setup.
        launch["preLaunchCommands"] = [f"exec-file build/last_config/{app}.hex"]
        for collection, key, item in ((result["tasks"]["tasks"], "label", build),
                                       (result["launch"]["configurations"], "name", launch)):
            collection[:] = [old for old in collection if old.get(key) != item[key]]
            collection.append(item)

    name = spec["name"]
    # A native VS Code compound starts both adapters at once. In Cortex-Debug
    # 1.12.1 both can choose port 50000 before either J-Link binds it. Launch the
    # partner only after the main board's initialization, when its ports are bound.
    compounds = result["launch"].setdefault("compounds", [])
    compounds[:] = [c for c in compounds if c.get("name") != name]
    configurations = result["launch"]["configurations"]
    tasks = result["tasks"]["tasks"]
    partner_name = f"Exo: {partner_role} board (JLink)"
    paired = deepcopy(next(c for c in configurations if c["name"] == f"Exo: {main_role} board (JLink)"))
    paired["name"] = name
    paired["chainedConfigurations"] = {
        "enabled": True,
        "waitOnEvent": "postInit",
        "detached": True,
        "lifecycleManagedByParent": True,
        "launches": [{"name": partner_name, "folder": partner_root.as_posix()}],
    }
    # First in the list, so VS Code selects it by default instead of the plain
    # launch, which builds the root Makefile's default DEMO.
    configurations[:] = [paired] + [c for c in configurations if c.get("name") != name]

    # Cortex-Debug starts chained launches by name from a folder's
    # .vscode/launch.json, never from the .code-workspace file, so the partner
    # launch and its preLaunchTask live in the partner folder.
    partner_launch = next(c for c in configurations if c["name"] == partner_name)
    partner_build = next(t for t in tasks if t["label"] == partner_launch["preLaunchTask"])
    configurations.remove(partner_launch)
    tasks.remove(partner_build)
    partner_vscode = {
        "launch.json": {"version": result["launch"]["version"], "configurations": [partner_launch]},
        "tasks.json": {"version": result["tasks"]["version"], "tasks": [partner_build]},
    }
    return result, partner_vscode


def write_with_backup(destination, data):
    if destination.exists():
        shutil.copy2(destination, str(destination) + f".{uuid.uuid4().hex}.bak")
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(data, indent=4) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pair", choices=sorted(PAIRS), default="camera")
    parser.add_argument("--partner-project", "--camera-project", dest="partner_project", type=Path,
                        help="default: camera/ for camera, flexsensor/ for glove and arm-glove")
    parser.add_argument("--main-serial", "--arm-serial", dest="main_serial",
                        help="J-Link serial of the arm/hand board")
    parser.add_argument("--partner-serial", "--camera-serial", dest="partner_serial",
                        help="J-Link serial of the camera or glove board")
    args = parser.parse_args()
    spec = PAIRS[args.pair]
    partner = args.partner_project or ROOT / spec["project"]
    workspace = json.loads((ROOT / "exo.local.code-workspace").read_text())
    result, partner_vscode = configure(workspace, ROOT, partner, args.main_serial or spec["main_serial"],
                                       args.partner_serial or spec["partner_serial"], args.pair)
    destination = ROOT / spec["workspace"]
    write_with_backup(destination, result)
    for filename, data in partner_vscode.items():
        write_with_backup(Path(partner).resolve() / ".vscode" / filename, data)
    print(f"Created {destination.name} and {Path(partner).name}/.vscode/{{launch,tasks}}.json")
    print(f"Open the workspace in VS Code and select {spec['name']}, then F5.")
    print("Both sessions run past startup automatically unless a breakpoint is hit.")
    print("No firmware has been built, flashed, or started by this setup script.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError) as error:
        print(f"Dual-board setup failed: {error}", file=sys.stderr)
        sys.exit(1)
