import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shlex.split(os.environ.get("CC", "cc"))
with tempfile.TemporaryDirectory(prefix="exo-servo-test-") as directory:
    for finger, step, both in [(1, 100, 1), (2, 70, 1), (4, 50, 0)]:
        executable = Path(directory) / "calibration_hand"
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root),
            "-DAPP_CALIBRATION_HAND", f"-DHAND_CAL_FINGER={finger}",
            f"-DHAND_CAL_STEP_US={step}", f"-DHAND_CAL_BOTH_DIRECTIONS={both}",
            str(root / "modules/calibration_hand.c"), str(root / "library/calibration_terminal.c"),
            str(root / "tests/test_calibration_hand.c"), "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True)

    for name, define, sources in [
        ("hand_calibration", "APP_HAND_CALIBRATION", ["modules/hand_calibration.c", "library/calibration_terminal.c"]),
        ("flex_calibration", "APP_FLEX_CALIBRATION", ["flexsensor/flex_calibration.c"]),
    ]:
        executable = Path(directory) / name
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root), "-D" + define,
            *[str(root / source) for source in sources],
            str(root / f"tests/test_{name}.c"), "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_servo_bus"
    for position_a, position_b in [(500, 510), (510, 500), (501, 510)]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root),
            "-DAPP_ARM_TEST", f"-DARM_POSITION_A={position_a}", f"-DARM_POSITION_B={position_b}",
            str(root / "library/servo_bus.c"), str(root / "modules/arm.c"),
            str(root / "tests/test_servo_bus.c"), "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_arm_calibration"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(root),
        str(root / "modules/arm_calibration.c"), str(root / "tests/test_arm_calibration.c"),
        "-o", str(executable), "-lm",
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_kinematics"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(root),
        str(root / "modules/kinematics.c"), str(root / "tests/test_kinematics.c"),
        str(root / "modules/arm_calibration.c"),
        "-o", str(executable), "-lm",
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_ik"
    for polar, speed in [(0, 30), (1, 30), (0, 10), (1, 37), (0, 60)]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root),
            "-DAPP_IK_TEST", f"-DARM_IK_INPUT_POLAR={polar}",
            f"-DARM_SPEED_DEG_S={speed}",
            str(root / "modules/ik.c"), str(root / "modules/kinematics.c"),
            str(root / "modules/arm_calibration.c"),
            str(root / "tests/test_ik.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_hand"
    for duration in [2000, 1013, 20]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root),
            f"-DHAND_DURATION_MS={duration}",
            str(root / "modules/hand.c"), str(root / "tests/test_hand.c"),
            "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True)
