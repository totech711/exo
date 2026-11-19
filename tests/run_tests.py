import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
robot = root / "robot"
compiler = shlex.split(os.environ.get("CC", "cc"))
with tempfile.TemporaryDirectory(prefix="exo-servo-test-") as directory:
    executable = Path(directory) / "test_servo_bus"
    for position_a, position_b in [(500, 510), (510, 500), (501, 510)]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(robot),
            "-DAPP_ARM_TEST", f"-DARM_POSITION_A={position_a}", f"-DARM_POSITION_B={position_b}",
            str(robot / "library/servo_bus.c"), str(robot / "modules/arm.c"),
            str(root / "tests/test_servo_bus.c"), "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_hand"
    for duration in [2000, 1013, 20]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(robot),
            f"-DHAND_DURATION_MS={duration}",
            str(robot / "modules/hand.c"), str(root / "tests/test_hand.c"),
            "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True)
