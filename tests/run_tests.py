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

    executable = Path(directory) / "test_imu"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(root),
        str(root / "library/lsm303.c"), str(root / "library/hand_tilt.c"),
        str(root / "tests/test_imu.c"), "-o", str(executable), "-lm",
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_hand_imu"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(root),
        str(root / "library/hand_imu.c"), str(root / "library/lsm303.c"), str(root / "library/hand_tilt.c"),
        str(root / "tests/test_hand_imu.c"), "-o", str(executable), "-lm",
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_i2c_master"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror", "-DI2C_MASTER_TEST", "-I", str(root),
        str(root / "library/i2c_master.c"), str(root / "library/lsm303.c"),
        str(root / "tests/test_i2c_master.c"), "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_kinematics"
    # The hand as mounted now (palm down at servo 2 = 85 degrees), at 90 (the
    # exact servo units), and as it was (at 0, with the backward hand orientation).
    for settings in [[], ["-DARM_HAND_FORWARD_ROLL_DEG=90.0f"], ["-DARM_HAND_FORWARD_ROLL_DEG=0.0f"]]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(root), *settings,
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
            # Its scripted moves include reaches only the backward hand makes,
            # which needs palm down at servo 2 = 0 (test_kinematics covers 90).
            "-DARM_HAND_FORWARD_ROLL_DEG=0.0f",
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
            str(root / "camera/source/hand_track.c"), str(root / "camera/source/hand_orient.c"),
            str(root / "camera/source/track_calibrate.c"),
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
            str(root / "camera/source/hand_track.c"), str(root / "camera/source/hand_orient.c"),
            str(root / "camera/source/track_calibrate.c"),
            str(root / "library/track_packet.c"),
            str(root / "tests/test_calibration.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_orientation"
    orient_saved = "{ 1.05, 12, 80.5, 150, 214, 1000, 290, 1000, 1.1, 9.5, -9.25, 20.5, 52.25, 51 }"
    for settings in [[], ["-DTRACK_ORIGIN_SAMPLES=4"], [f"-DTRACK_ORIENT_CALIBRATION={orient_saved}"]]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root / "camera/include"),
            "-I", str(root / "library"), "-I", str(root),
            "-DTRACK_S1=1", "-DTRACK_S2=1", "-DTRACK_S3=1", "-DTRACK_S4=1", "-DTRACK_S6=1",
            "-DTRACK_KNUCKLE_TOP=5", "-DTRACK_KNUCKLE_BOTTOM=7", *settings,
            str(root / "camera/source/hand_track.c"), str(root / "camera/source/hand_orient.c"),
            str(root / "camera/source/track_calibrate.c"), str(root / "library/track_packet.c"),
            str(root / "tests/test_orientation.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    # Roll with the band order, built like camera/Makefile builds our band; then
    # with a calibration saved before the order was set built in.
    executable = Path(directory) / "test_band_order"
    saved_0328 = ("{ 1.15958011, -128.786148, 27.0539322, 1000, 104.236618, -5.7797761, 1000, 1000, "
                  "0.604937196, 37.1936111, -34.4553452, 14.1452761, 29.6166954, 51.9114494 }")
    for settings in [[], [f"-DTRACK_ORIENT_CALIBRATION={saved_0328}"]]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root / "camera/include"),
            "-I", str(root / "library"), "-I", str(root),
            "-DTRACK_S1=1", "-DTRACK_S2=1", "-DTRACK_S4=1", "-DTRACK_S5=1", "-DTRACK_S6=1",
            "-DTRACK_KNUCKLE_TOP=7", "-DTRACK_KNUCKLE_BOTTOM=3", "-DTRACK_BAND_ORDER=25164", *settings,
            str(root / "camera/source/hand_track.c"), str(root / "camera/source/hand_orient.c"),
            str(root / "camera/source/track_calibrate.c"), str(root / "library/track_packet.c"),
            str(root / "tests/test_band_order.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    def camera_calibration(cameras, home=(117, 0, 43), scale=1.6):
        """TRACK_CALIBRATION for test_camera_loop.c's cameras (look(), without lens
        distortion): each camera's matrix, scaled so its last row gives the
        distance in front of it in arm mm."""
        import math
        models = []
        for c, target, roll in cameras:
            f = [t - p for t, p in zip(target, c)]
            f = [v / math.sqrt(sum(v * v for v in f)) for v in f]
            r = [f[1], -f[0], 0.0]
            r = [v / math.hypot(r[0], r[1]) for v in r]
            d = [f[1] * r[2] - f[2] * r[1], f[2] * r[0] - f[0] * r[2], f[0] * r[1] - f[1] * r[0]]
            a = math.radians(roll)
            right = [math.cos(a) * ri + math.sin(a) * di for ri, di in zip(r, d)]
            down = [-math.sin(a) * ri + math.cos(a) * di for ri, di in zip(r, d)]
            # The camera, in arm mm: hand = scale * (arm - home), seen from c.
            at = [scale * h + ci for h, ci in zip(home, c)]
            rows = [[273.7 * x + 157.5 * z for x, z in zip(right, f)],
                    [285.7 * y + 103.5 * z for y, z in zip(down, f)], f]
            models.append(", ".join(f"{v:.9g}" for row in rows
                                    for v in row + [-sum(x * y for x, y in zip(row, at)) / scale]))
        return "{ " + ", ".join("{ " + m + " }" for m in models) + " }"

    startup = camera_calibration([((650, 60, 160), (0, 0, 0), 90), ((120, -570, -90), (20, 0, 30), -35)])
    executable = Path(directory) / "test_camera_loop"
    for knuckles in [[], ["-DTRACK_KNUCKLE_TOP=5", "-DTRACK_KNUCKLE_BOTTOM=7"],
                     [f"-DTRACK_CALIBRATION={startup}", '-DTRACK_CALIBRATION_FILE="arm/test.h"']]:
        subprocess.run(compiler + [
            "-std=gnu99", "-Wall", "-Wextra", "-Werror", "-DPIXY_TEST=0", "-DTRACK_S1=1", "-DTRACK_S2=1", *knuckles,
            "-I", str(root / "tests/stubs"), "-I", str(root / "camera/include"),
            "-I", str(root / "library"), "-I", str(root),
            str(root / "camera/source/hand_track.c"), str(root / "camera/source/hand_orient.c"),
            str(root / "camera/source/track_calibrate.c"), str(root / "library/track_packet.c"),
            str(root / "tests/test_camera_loop.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_track"
    # ORIENT=glove also with the arm's roll reversed (IMU_ROLL_SIGN=-1).
    for orient in [[], ["-DAPP_ORIENT_GLOVE"], ["-DAPP_ORIENT_GLOVE", "-DIMU_ROLL_SIGN=-1"],
                   ["-DAPP_FSR"], ["-DAPP_FSR", "-DAPP_ORIENT_GLOVE"]]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root), "-DAPP_TRACK", *orient,
            str(root / "modules/track.c"), str(root / "tests/test_track.c"),
            "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_ik_step"
    # The last one: a hand whose palm faces along servo 2's axis (palm down 90
    # degrees below level).
    for speed, palm_down in [(60, 0), (30, 0), (10, 0), (240, 0), (60, -90)]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root),
            "-DAPP_TRACK", f"-DARM_SPEED_DEG_S={speed}", f"-DARM_HAND_PALM_DOWN_PITCH_DEG={palm_down}",
            str(root / "modules/ik.c"), str(root / "modules/kinematics.c"),
            str(root / "modules/arm_calibration.c"),
            str(root / "tests/test_ik_step.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_imu_glove"
    for sign in ["1", "-1"]:
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            "-I", str(root / "tests/stubs"), "-I", str(root),
            "-DAPP_TRACK", "-DAPP_IMU_TEST", "-DAPP_ORIENT_GLOVE", "-DARM_SPEED_DEG_S=60", f"-DIMU_ROLL_SIGN={sign}",
            str(root / "modules/imu.c"), str(root / "tests/test_imu_glove.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    executable = Path(directory) / "test_xbee_rx"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror",
        "-I", str(root / "tests/stubs"), "-I", str(root), "-DAPP_TRACK",
        str(root / "modules/xbee.c"), str(root / "library/track_packet.c"),
        str(root / "library/finger_packet.c"),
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

    executable = Path(directory) / "test_fsr"
    # The FSR stand-ins (LEDs, ADC group 0) come before the shared stubs.
    fsr_build = compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror",
        "-I", str(root / "tests/stubs/fsr"), "-I", str(root / "modules"),
        str(root / "modules/fsr.c"), str(root / "tests/test_fsr.c"), "-o", str(executable),
    ]
    for settings in [[], ["-DFSR_CONTACT_MARGIN=250", "-DFSR_RELEASE_MARGIN=100"],
                     ["-DFSR_HOLD_MS=5", "-DFSR_TARE_MS=100"]]:
        subprocess.run(fsr_build + settings, check=True)
        subprocess.run([str(executable)], check=True)
    # A release margin at or above the contact margin, or the old threshold names, must not build.
    for settings, message in [(["-DFSR_RELEASE_MARGIN=500"], "FSR_RELEASE_MARGIN must be from 0 to below FSR_CONTACT_MARGIN"),
                              (["-DFSR_CONTACT_COUNTS=400"], "FSR_CONTACT_COUNTS and FSR_RELEASE_COUNTS are now")]:
        refused = subprocess.run(fsr_build + settings, capture_output=True, text=True)
        assert refused.returncode != 0 and message in refused.stderr, refused.stderr

    subprocess.run(["python3", "-m", "unittest", "-q", str(root / "tests/test_camera_terminal.py")], check=True)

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
                     str(root / "library/finger_packet.c"), str(root / "flexsensor/source/glove_store.c")]
    glove_includes = ["-DAPP_GLOVE", "-I", str(root / "tests/stubs"), "-I", str(root / "flexsensor/include"),
                      "-I", str(root / "library"), "-I", str(root)]
    executable = Path(directory) / "test_glove_store"
    subprocess.run(compiler + [
        "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(root / "flexsensor/include"),
        str(root / "flexsensor/source/glove_store.c"), str(root / "tests/test_glove_store.c"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)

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
    (calibration / "imu").mkdir()
    (calibration / "imu" / "test.h").write_text("#define IMU_MOUNT { 0, 1, 0, -1, 0, 0, 0, 0, 1 }\n")
    for settings in [[], ['-DFLEX_CALIBRATION_FILE="glove/test.h"', "-I", str(calibration)], ["-DGLOVE_IMU"],
                     ["-DGLOVE_IMU", '-DFLEX_CALIBRATION_FILE="glove/test.h"', '-DIMU_CALIBRATION_FILE="imu/test.h"',
                      "-I", str(calibration)]]:
        subprocess.run(compiler + [
            "-std=gnu99", "-Wall", "-Wextra", "-Werror", *settings, *glove_includes,
            *glove_sources, str(root / "tests/test_glove_loop.c"), "-o", str(executable), "-lm",
        ], check=True)
        subprocess.run([str(executable)], check=True)

    subprocess.run(["python3", "-m", "unittest", "-q", str(root / "tests/test_dual_debug_setup.py")], check=True)
    subprocess.run(["python3", "-m", "unittest", "-q", str(root / "tests/test_glove_terminal.py")], check=True)
