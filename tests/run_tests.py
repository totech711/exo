import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shlex.split(os.environ.get("CC", "cc"))
with tempfile.TemporaryDirectory(prefix="exo-servo-test-") as directory:
    executable = Path(directory) / "test_servo_bus"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror",
        "-I", str(root / "tests/stubs"), "-I", str(root),
        "-DAPP_ARM_TEST", "-DARM_POSITION_A=500", "-DARM_POSITION_B=510",
        str(root / "library/servo_bus.c"), str(root / "arm.c"),
        str(root / "tests/test_servo_bus.c"), "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
