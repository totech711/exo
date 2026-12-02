import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
compiler = shlex.split(os.environ.get("CC", "cc"))
with tempfile.TemporaryDirectory(prefix="exo-servo-test-") as directory:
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

    executable = Path(directory) / "test_track_packet"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(root),
        str(root / "library/track_packet.c"), str(root / "tests/test_track_packet.c"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_hand_track"
    for settings in [
        [],
        ["-DTRACK_S1=1", "-DTRACK_S2=1", "-DTRACK_S3=1", "-DTRACK_S4=1",
         "-DTRACK_S5=1", "-DTRACK_S6=1", "-DTRACK_S7=1"],
        ["-DTRACK_CAM_B_ON_RIGHT=0", "-DTRACK_S2=1", "-DTRACK_S3=1", "-DTRACK_S5=1", "-DTRACK_S7=1", "-DTRACK_ORIGIN_SAMPLES=25", "-DTRACK_MAX_Z_GAP_MM=80", "-DTRACK_EDGE_PX=0",
         "-DTRACK_DIST_A_MM=800", "-DTRACK_DIST_B_MM=650",
         "-DTRACK_SCALE_X=-0.35", "-DTRACK_SCALE_Y=-0.5", "-DTRACK_SCALE_Z=1.0", "-DTRACK_EMA_ALPHA=0.5"],
    ]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root / "camera/include"),
            "-I", str(root / "library"), "-I", str(root),
            *settings,
            str(root / "camera/source/hand_track.c"), str(root / "camera/source/track_calibrate.c"),
            str(root / "library/track_packet.c"),
            str(root / "modules/kinematics.c"), str(root / "modules/arm_calibration.c"),
            str(root / "tests/test_hand_track.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_calibration"
    saved = "{ { " + ", ".join(f"{i * 1.25:g}" for i in range(12)) + " }, { " + \
            ", ".join(f"{-i * 0.5e-3:g}" for i in range(12)) + " } }"
    for settings in [[], ["-DTRACK_CAL_ROUNDS=1"], ["-DTRACK_CAL_ROUNDS=3", "-DTRACK_ORIGIN_SAMPLES=4"],
                     [f"-DTRACK_CALIBRATION={saved}"]]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root / "camera/include"),
            "-I", str(root / "library"), "-I", str(root),
            *settings,
            str(root / "camera/source/hand_track.c"), str(root / "camera/source/track_calibrate.c"),
            str(root / "library/track_packet.c"),
            str(root / "tests/test_calibration.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_camera_loop"
    subprocess.run(compiler + [
        "-std=gnu99", "-Wall", "-Wextra", "-Werror", "-DPIXY_TEST=0", "-DTRACK_S1=1", "-DTRACK_S2=1",
        "-I", str(root / "tests/stubs"), "-I", str(root / "camera/include"),
        "-I", str(root / "library"), "-I", str(root),
        str(root / "camera/source/hand_track.c"), str(root / "camera/source/track_calibrate.c"),
        str(root / "library/track_packet.c"),
        str(root / "tests/test_camera_loop.c"), "-o", str(executable), "-lm",
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_track"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror",
        "-I", str(root / "tests/stubs"), "-I", str(root), "-DAPP_TRACK",
        str(root / "modules/track.c"), str(root / "tests/test_track.c"),
        "-o", str(executable), "-lm",
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_ik_step"
    for speed in [60, 30, 10, 240]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root),
            "-DAPP_TRACK", f"-DARM_SPEED_DEG_S={speed}",
            str(root / "modules/ik.c"), str(root / "modules/kinematics.c"),
            str(root / "modules/arm_calibration.c"),
            str(root / "tests/test_ik_step.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_xbee_rx"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror",
        "-I", str(root / "tests/stubs"), "-I", str(root), "-DAPP_TRACK",
        str(root / "modules/xbee.c"), str(root / "library/track_packet.c"),
        str(root / "tests/test_xbee_rx.c"), "-o", str(executable),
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
