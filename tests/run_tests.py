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

    executable = Path(directory) / "test_finger_packet"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(root),
        str(root / "library/finger_packet.c"), str(root / "tests/test_finger_packet.c"), "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_fingers"
    for settings in [[], ["-DFINGERS_SPEED_PCT_S=100", "-DFINGERS_LINK_HOLD_MS=300"], ["-DFINGERS_SPEED_PCT_S=400"]]:
        subprocess.run(compiler + [
            "-std=gnu99", "-Wall", "-Wextra", "-Werror", "-DAPP_FINGERS", *settings,
            "-I", str(root / "tests/stubs"), "-I", str(root),
            str(root / "library/finger_packet.c"), str(root / "modules/fingers.c"),
            str(root / "modules/finger_link.c"), str(root / "tests/test_fingers.c"),
            "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    glove_sources = [str(root / "flexsensor/source/glove_track.c"), str(root / "flexsensor/source/flex_fit.c"),
                     str(root / "library/finger_packet.c")]
    glove_includes = ["-DAPP_GLOVE", "-I", str(root / "tests/stubs"), "-I", str(root / "flexsensor/include"),
                      "-I", str(root / "library"), "-I", str(root)]
    executable = Path(directory) / "test_glove"
    saved = "{ { 1, 0.5, -0.45, 0.1, 2000, 400 }, { 0, 0, 0, 0, 0, 0 }, { 1, 1, 2, 0.3, 1800, 350.5 }, " \
            "{ 1, 0, 0, 0, 0, 0 }, { 1, 0.4, -0.5, 0, 2500, 300 } }"
    for settings in [[], ["-DFLEX_CAL_LEVELS=4", "-DFLEX_CAL_SAMPLES=3"], ["-DFLEX_CAL_LEVELS=11"],
                     ["-DFLEX_CAL_LEVELS=3", "-DFLEX_EMA_ALPHA=1"], [f"-DFLEX_CALIBRATION={saved}"]]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror", *settings, *glove_includes,
            *glove_sources, str(root / "tests/test_glove.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_glove_loop"
    # As flexsensor/Makefile builds it with a file from calibration/glove/
    calibration = Path(directory) / "calibration"
    (calibration / "glove").mkdir(parents=True)
    (calibration / "glove" / "test.h").write_text(f"#define FLEX_CALIBRATION {saved}\n")
    for settings in [[], ['-DFLEX_CALIBRATION_FILE="glove/test.h"', "-I", str(calibration)]]:
        subprocess.run(compiler + [
            "-std=gnu99", "-Wall", "-Wextra", "-Werror", *settings, *glove_includes,
            *glove_sources, str(root / "tests/test_glove_loop.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    subprocess.run(["python3", "-m", "unittest", "-q", str(root / "tests/test_dual_debug_setup.py")], check=True)
    subprocess.run(["python3", "-m", "unittest", "-q", str(root / "tests/test_glove_terminal.py")], check=True)
