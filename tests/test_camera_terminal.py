import datetime
import errno
import importlib.util
import io
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile
import threading
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("camera_terminal", ROOT / "scripts/camera-terminal.py")
terminal = importlib.util.module_from_spec(spec)
spec.loader.exec_module(terminal)

# As the camera board prints it (camera/main.c, print_calibration): %.9g, one
# 12-number camera model (3 x 4 matrix, row by row) per camera.
LINE = ("#define TRACK_CALIBRATION { { 0.912345678, -0.0123456789, 0.25, 157.5, 0.01, 0.987654321, -0.3, 103.5,"
        " 2.5e-05, -1e-05, 0.00123, 1 }, { -0.5, 0.75, 0.125, 160.25, 0.2, -0.1, 0.95, 99.75,"
        " -3.5e-06, 4e-06, 0.0011, 1 } }")
# As it prints the orientation (print_orient_calibration): roll gain, 7 wrist angles
# (1000 = not learned), pitch gain, top and bottom knuckle angles, 3 distances.
ORIENT_LINE = ("#define TRACK_ORIENT_CALIBRATION { 1.0625, 12.5, 80, 150.25, -145, 1000, -70, 1000, 1.125,"
               " 9.5, -9.25, 20.5, 52.25, 51 }")
END = "#define TRACK_CALIBRATION_END"
# Another position calibration (after p)
NEWER = LINE.replace("0.912345678", "0.75")


class CameraTerminalTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="exo camera terminal ")
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name) / "calibration" / "arm"
        self.dir.mkdir(parents=True)
        (self.dir / "README.md").write_text("Not a calibration.\n")

    def names(self):
        return [p.name for p in terminal.calibration_files(self.dir)]

    def test_only_complete_lines_are_calibrations(self):
        cameras = terminal.parse_calibration(LINE + "  ")
        self.assertEqual(len(cameras), 2)
        self.assertEqual(len(cameras[0]), 12)
        self.assertEqual(cameras[0][8:10], [2.5e-05, -1e-05])
        self.assertEqual(cameras[1][0], -0.5)
        for bad in [LINE[:-20],                                  # cut off
                    LINE.replace(", 160.25", ""),                # 11 numbers
                    LINE.replace("{ -0.5", "{ 7, -0.5"),         # 13 numbers
                    LINE.replace(", { -0.5, 0.75, 0.125, 160.25, 0.2, -0.1, 0.95, 99.75,"
                                 " -3.5e-06, 4e-06, 0.0011, 1 }", ""),   # one camera
                    LINE.replace("0.125", "0.12x"),
                    "A no color 0/31  B no color 0/31  -> arm holds",
                    "To keep it after a reset, " + LINE,
                    END]:
            self.assertIsNone(terminal.parse_calibration(bad), bad)
            self.assertIsNone(terminal.define_of(bad), bad)
        self.assertEqual(terminal.define_of(LINE), terminal.DEFINE)

        orient = terminal.parse_orientation(ORIENT_LINE)
        self.assertEqual(len(orient), 14)
        self.assertEqual(orient[0], 1.0625)
        self.assertEqual(orient[13], 51.0)
        self.assertEqual(terminal.define_of(ORIENT_LINE), terminal.ORIENT_DEFINE)
        for bad in [ORIENT_LINE[:-10],                           # cut off
                    ORIENT_LINE.replace(", 51 }", " }"),         # 13 numbers
                    ORIENT_LINE.replace("1.125", "1.12.5"),
                    ORIENT_LINE.replace("{ 1.0625", "{ { 1.0625")]:
            self.assertIsNone(terminal.parse_orientation(bad), bad)
            self.assertIsNone(terminal.define_of(bad), bad)

    def test_every_save_is_a_new_file_named_by_its_time(self):
        # Orientation line first: the file still has the camera line first.
        first = terminal.save_calibration(self.dir, [ORIENT_LINE, LINE], datetime.datetime(2026, 12, 7, 15, 42, 10))
        later = terminal.save_calibration(self.dir, [NEWER], datetime.datetime(2026, 12, 7, 15, 43, 5),
                                          what="calibration (position only)")
        same_second = terminal.save_calibration(self.dir, [NEWER, ORIENT_LINE],
                                                datetime.datetime(2026, 12, 7, 15, 43, 5))
        self.assertEqual(self.names(), ["2026-12-07_15-42-10.h", "2026-12-07_15-43-05.h", "2026-12-07_15-43-05_2.h"])
        self.assertEqual([first.name, later.name, same_second.name], self.names())
        self.assertEqual(terminal.read_calibration(first), [LINE, ORIENT_LINE])   # never replaced
        self.assertTrue(first.read_text().endswith("\n" + LINE + "\n" + ORIENT_LINE + "\n"))
        self.assertEqual(terminal.read_calibration(later), [NEWER])
        self.assertEqual(terminal.read_calibration(same_second), [NEWER, ORIENT_LINE])
        self.assertTrue(later.read_text().startswith(
            "/* Camera board calibration (position only), saved by scripts/camera-terminal.py on 2026-12-07 15:43:05."))
        for bad in [[LINE[:-5]], [ORIENT_LINE], [], [LINE, LINE], [LINE, ORIENT_LINE, ORIENT_LINE],
                    [LINE, "Calibrated."], [LINE, END]]:
            with self.assertRaises(ValueError, msg=bad):
                terminal.save_calibration(self.dir, bad)
        self.assertEqual(len(self.names()), 3)                     # a bad calibration saves nothing
        self.assertEqual(list(self.dir.glob("*.tmp")), [])

    def test_the_most_recent_file_is_used(self):
        self.assertIsNone(terminal.startup_file(self.dir))
        (self.dir / "good.h").write_text(LINE + "\n")              # named by hand
        self.assertEqual(terminal.startup_file(self.dir).name, "good.h")
        for name in ["2026-12-07_16-00-00.h", "2026-12-06_09-30-00.h"]:
            (self.dir / name).write_text(LINE + "\n")
        self.assertEqual(terminal.startup_file(self.dir).name, "2026-12-07_16-00-00.h")
        saved = terminal.save_calibration(self.dir, [LINE], datetime.datetime(2026, 12, 8, 8, 0, 0))
        self.assertEqual(saved, terminal.startup_file(self.dir))
        again = terminal.save_calibration(self.dir, [LINE], datetime.datetime(2026, 12, 8, 8, 0, 0))
        self.assertEqual(again.name, "2026-12-08_08-00-00_2.h")      # the same second: still the newest
        self.assertEqual(again, terminal.startup_file(self.dir))
        saved.unlink()
        again.unlink()                                              # going back: delete the newer ones
        self.assertEqual(terminal.startup_file(self.dir).name, "2026-12-07_16-00-00.h")

    def test_the_makefile_picks_the_same_file(self):
        """camera/Makefile's choice, run by make itself, matches startup_file.
        (make's wildcard splits paths at spaces, so this folder has none.)"""
        spaceless = tempfile.TemporaryDirectory(prefix="exo_camera_make_")
        self.addCleanup(spaceless.cleanup)
        self.dir = Path(spaceless.name) / "calibration" / "arm"
        self.dir.mkdir(parents=True)
        (self.dir / "README.md").write_text("Not a calibration.\n")
        makefile = Path(spaceless.name) / "pick.mk"
        lines = (ROOT / "camera/Makefile").read_text().splitlines()
        first = next(i for i, line in enumerate(lines) if line.startswith("TRACK_CALIBRATION_FILE ?="))
        last = first
        while lines[last].endswith("\\"):
            last += 1
        rule = "\n".join(lines[first:last + 1])
        makefile.write_text(f"TRACK_CALIBRATION_DIR={self.dir}\n{rule}\nall:\n\t@echo '$(TRACK_CALIBRATION_FILE)'\n")

        def picked():
            return subprocess.run(["make", "-s", "-f", str(makefile)], capture_output=True, text=True,
                                  check=True).stdout.strip()
        self.assertEqual(picked(), "")
        steps = [("good.h", "good.h"), ("2026-12-07_16-00-00.h", "2026-12-07_16-00-00.h"),
                 ("2026-12-06_09-30-00.h", "2026-12-07_16-00-00.h"),
                 ("2026-12-07_16-00-00_2.h", "2026-12-07_16-00-00_2.h"), ("2026-12-08_00-00-00.h", "2026-12-08_00-00-00.h")]
        for name, expected in steps:
            (self.dir / name).write_text(LINE + "\n")
            self.assertEqual(picked(), expected, name)
            self.assertEqual(picked(), terminal.startup_file(self.dir).name, name)

    def test_a_typed_name_or_number_finds_the_file(self):
        (self.dir / "2026-12-08_09-00-00.h").write_text(LINE + "\n" + ORIENT_LINE + "\n")
        (self.dir / "2026-12-07_15-43-05.h").write_text(NEWER + "\n")
        find = lambda answer: terminal.find_calibration(self.dir, answer).name
        self.assertEqual(find("2026-12-07_15-43-05"), "2026-12-07_15-43-05.h")
        self.assertEqual(find(" 2026-12-08_09-00-00.h "), "2026-12-08_09-00-00.h")
        self.assertEqual(find("calibration/arm/2026-12-08_09-00-00"), "2026-12-08_09-00-00.h")
        self.assertEqual(find("1"), "2026-12-07_15-43-05.h")       # as numbered in the list
        self.assertEqual(find("2"), "2026-12-08_09-00-00.h")
        for bad in ["3", "0", "nope", "README.md", "README", ""]:
            with self.assertRaises(ValueError, msg=bad):
                terminal.find_calibration(self.dir, bad)
        listing = terminal.calibration_list(self.dir)
        self.assertIn("  1. 2026-12-07_15-43-05.h   (position only)\r\n"
                      "  2. 2026-12-08_09-00-00.h   (position and orientation)   builds start with this one", listing)

    def test_a_file_without_a_camera_line_cannot_be_loaded(self):
        empty = self.dir / "empty.h"
        empty.write_text("/* nothing */\n")
        orient_only = self.dir / "orient.h"
        orient_only.write_text(ORIENT_LINE + "\n")
        for path in (empty, orient_only):
            with self.assertRaises(ValueError, msg=path.name):
                terminal.read_calibration(path)

    def test_a_calibration_is_saved_at_its_end_line(self):
        collector = terminal.Collector()
        feed = lambda lines: [collector.feed(line) for line in lines]
        # A camera line on its own (as after l, if echoed) is not saved.
        self.assertEqual(feed([LINE, "Camera calibration loaded."]), [None, None])
        # The board's block: a new camera line starts over.
        self.assertEqual(feed([NEWER, "  Orientation calibrated.", ORIENT_LINE + " ", END]),
                         [None, None, None, [NEWER, ORIENT_LINE]])
        self.assertEqual(feed([END]), [None])                       # nothing collected since
        self.assertEqual(feed([ORIENT_LINE, END]), [None, None])    # no camera line
        self.assertEqual(feed([LINE, END]), [None, [LINE]])         # position only

    def test_saved_file_loads_in_the_firmware(self):
        """The camera firmware, built as camera/Makefile builds it, starts with the
        saved file, and reads the lines the terminal sends to load one the same way."""
        built = terminal.save_calibration(self.dir, [LINE, ORIENT_LINE], datetime.datetime(2026, 12, 8, 9, 0, 0))
        terminal.save_calibration(self.dir, [NEWER], datetime.datetime(2026, 12, 7, 9, 0, 0))   # an older one
        self.assertEqual(terminal.startup_file(self.dir), built)
        program = Path(self.temp.name) / "check.c"
        program.write_text("""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hand_track.h"
int main(int argc, char **argv)
{
    static track_state_t s;
    track_init(&s);
    assert(s.cal.valid);
    assert(s.cal.cam[0][0] == 0.912345678f && s.cal.cam[0][8] == 2.5e-05f && s.cal.cam[1][11] == 1.0f);
    assert(s.cal.cam[1][3] == 160.25f && s.cal.cam[1][8] == -3.5e-06f);
    assert(s.orient.roll_gain == 1.0625f && s.orient.ball_deg[0] == 12.5f && s.orient.ball_deg[4] == 1000.0f);
    assert(s.orient.pitch_gain == 1.125f && s.orient.bottom_deg == -9.25f && s.orient.distance_mm[2] == 51.0f);

    /* Loading: the sent lines are what the build started with (the newest), or
       the older position-only file, which clears the orientation. */
    assert(argc == 3 || argc == 2);
    track_calibration_t cal;
    assert(track_parse_calibration(argv[1], &cal));
    if (argc == 3) {
        track_orient_cal_t orient;
        assert(track_parse_orientation(argv[2], &orient));
        assert(memcmp(cal.cam, s.cal.cam, sizeof cal.cam) == 0);
        assert(memcmp(&orient, &s.orient, sizeof orient) == 0);
        printf("loaded newest\\n");
    } else {
        assert(cal.cam[0][0] == 0.75f && cal.cam[1][3] == 160.25f);
        track_load_calibration(&s, &cal);
        assert(s.cal.valid && s.cal.cam[0][0] == 0.75f && s.orient.roll_gain == 0.0f && s.orient.pitch_gain == 0.0f);
        printf("loaded older\\n");
    }
    return 0;
}
""")
        # The real track_calibration.h, ahead of the tests' stand-in (which has none)
        include = Path(self.temp.name) / "include"
        include.mkdir()
        (include / "track_calibration.h").write_text((ROOT / "camera/include/track_calibration.h").read_text())
        executable = Path(self.temp.name) / "check"
        compiler = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror",
            f'-DTRACK_CALIBRATION_FILE="arm/{built.name}"', "-I", str(include), "-I", str(self.dir.parent),
            "-I", str(ROOT / "tests/stubs"), "-I", str(ROOT / "camera/include"), "-I", str(ROOT / "library"),
            "-I", str(ROOT), str(ROOT / "camera/source/hand_track.c"), str(ROOT / "camera/source/hand_orient.c"),
            str(ROOT / "camera/source/track_calibrate.c"),
            str(ROOT / "library/track_packet.c"), str(ROOT / "modules/kinematics.c"),
            str(ROOT / "modules/arm_calibration.c"), str(program), "-o", str(executable), "-lm",
        ], check=True)
        for answer, expected in [(built.stem, "loaded newest\n"), ("1", "loaded older\n")]:
            sent = terminal.read_calibration(terminal.find_calibration(self.dir, answer))
            self.assertEqual(subprocess.run([str(executable)] + sent, capture_output=True, text=True,
                                            check=True).stdout, expected)

    def test_lines_split_anywhere(self):
        lines = terminal.Lines()
        self.assertEqual(lines.feed(b"A 1 2"), [])
        self.assertEqual(lines.feed(b" 3\r\n#define TRACK_CALIB"), ["A 1 2 3"])
        self.assertEqual(lines.feed(LINE[len("#define TRACK_CALIB"):].encode() + b"\r\nPress"), [LINE])

    def test_terminal_on_a_serial_port(self):
        """A pseudo-terminal stands in for the camera board's serial port."""
        board, port_fd = os.openpty()
        port = os.ttyname(port_fd)
        keys_read, keys = os.pipe()
        out = io.BytesIO()
        result = []
        thread = threading.Thread(target=lambda: result.append(terminal.run(port, self.dir, keys_read, out)),
                                  daemon=True)
        thread.start()

        def wait_for(check, what):
            for _ in range(150):
                if check():
                    return
                time.sleep(0.02)
            self.fail(what)

        def board_reads(expected):
            received = b""
            for _ in range(150):
                received += os.read(board, 4096) if select_ready(board) else b""
                if len(received) >= len(expected):
                    break
                time.sleep(0.02)
            self.assertEqual(received, expected)

        wait_for(lambda: b"Camera terminal on" in out.getvalue(), "no banner")
        self.assertIn(b"l = load a saved calibration", out.getvalue())

        # Keys go to the board, Enter as a carriage return.
        os.write(keys, b"c\nb")
        board_reads(b"c\rb")

        # The board's output is shown, and its calibration saved at the end line, even
        # in pieces, as a new file named by the time.
        os.write(board, b"Calibrated. The points are 6 mm (typical)\r\n" + LINE[:40].encode())
        time.sleep(0.1)
        os.write(board, LINE[40:].encode() + b"\r\n" + ORIENT_LINE.encode() + b"\r\n")
        time.sleep(0.2)
        self.assertEqual(self.names(), [])                  # not before the end line
        os.write(board, END.encode() + b"\r\nEnter = follow\r\n")
        wait_for(lambda: len(self.names()) == 1, "first calibration not saved")
        first = terminal.calibration_files(self.dir)[0]
        self.assertRegex(first.name, r"^\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d\.h$")
        wait_for(lambda: b"The board uses it now, and loads it when it restarts while this terminal runs (built in from the next F5)." in out.getvalue(), "no note")
        self.assertIn(b"Saved the calibration (position and orientation) as ", out.getvalue())
        self.assertIn(b"Calibrated. The points are 6 mm (typical)\r\n", out.getvalue())
        self.assertEqual(terminal.read_calibration(first), [LINE, ORIENT_LINE])

        # p: position only, a newer file (_2 if in the same second), which builds now start with.
        os.write(board, NEWER.encode() + b"\r\n" + END.encode() + b"\r\n")
        wait_for(lambda: len(self.names()) == 2, "second calibration not saved")
        wait_for(lambda: out.getvalue().count(b"The board uses it now, and loads it when it restarts while this terminal runs (built in from the next F5).") == 2,
                 "no note for the second")
        self.assertIn(b"Saved the calibration (position only) as ", out.getvalue())
        second = terminal.calibration_files(self.dir)[1]
        self.assertEqual(terminal.calibration_files(self.dir)[0], first)
        self.assertEqual(terminal.read_calibration(first), [LINE, ORIENT_LINE])
        self.assertEqual(terminal.read_calibration(second), [NEWER])

        # With a newer file already there (a clock set wrong), it says which one builds use.
        future = self.dir / "2099-01-01_00-00-00.h"
        future.write_text(LINE + "\n")
        os.write(board, NEWER.encode() + b"\r\n" + END.encode() + b"\r\n")
        wait_for(lambda: b"The most recent is still 2099-01-01_00-00-00.h, which is newer." in out.getvalue(),
                 "no note for an older save")
        third = next(p for p in terminal.calibration_files(self.dir) if p not in (first, second, future))
        future.unlink()
        third.unlink()

        # l lists the files and asks for one; the board's output waits meanwhile.
        os.write(keys, b"l")
        wait_for(lambda: b"load> " in out.getvalue(), "no prompt")
        self.assertIn(f"2. {second.name}   (position only)   builds start with this one".encode(), out.getvalue())
        os.write(board, b"A 3/31 B 3/31 held back\r\n")
        time.sleep(0.2)
        self.assertNotIn(b"held back", out.getvalue())
        os.write(keys, first.stem.encode() + b"x\x7f\r")     # a typo, rubbed out
        board_reads(LINE.encode() + b"\r" + ORIENT_LINE.encode() + b"\r")   # l and the name stay here
        wait_for(lambda: b"held back" in out.getvalue(), "held output not shown")
        wait_for(lambda: b"to the board (position and orientation).]" in out.getvalue(), "no sent note")

        # By its number in the list; keys typed after Enter go to the board.
        os.write(keys, b"l2\rs")
        board_reads(NEWER.encode() + b"\rs")
        wait_for(lambda: b"to the board (position only).]" in out.getvalue(), "no sent note for the number")

        # A name that is not there loads nothing.
        os.write(keys, b"lnope\r")
        wait_for(lambda: b"Not loaded: no calibration named 'nope'. Press l to see the list." in out.getvalue(),
                 "no not-loaded note")
        self.assertFalse(select_ready(board))
        self.assertEqual(len(self.names()), 2)         # loading saves nothing

        # The board restarts with an older calibration built in: the most recent is
        # sent at once, while the board waits before following.
        os.write(board, b"Band tracking: colors S1\r\nBuilt-in calibration: calibration/arm/"
                 + first.name.encode() + b"\r\nCalibration calibration/arm/" + first.name.encode()
                 + b": following in 1 s\r\n")
        board_reads(NEWER.encode() + b"\r")
        wait_for(lambda: f"The board started with calibration/arm/{first.name}, so the most recent saved "
                         f"calibration was sent: ".encode() in out.getvalue(), "no auto-load note")
        self.assertIn(b"(position only).]", out.getvalue())

        # Built with the most recent one: nothing is sent.
        os.write(board, b"Built-in calibration: calibration/arm/" + second.name.encode() + b"\r\n")
        wait_for(lambda: b"The board started with the most recent saved calibration." in out.getvalue(),
                 "no note for the most recent")
        time.sleep(0.2)
        self.assertFalse(select_ready(board))

        # Built without one (no file then): the most recent is sent.
        os.write(board, b"Built-in calibration: none\r\n")
        board_reads(NEWER.encode() + b"\r")

        os.write(keys, b"\x1d")                   # Ctrl+] quits
        thread.join(5)
        self.assertFalse(thread.is_alive())
        self.assertEqual(result, [0])
        for fd in (board, port_fd, keys_read, keys):
            os.close(fd)

    def test_the_board_says_what_it_started_with(self):
        line = "Built-in calibration: calibration/arm/2026-12-08_03-28-17.h\r"
        self.assertEqual(terminal.built_in_calibration(line), "calibration/arm/2026-12-08_03-28-17.h")
        self.assertIsNone(terminal.built_in_calibration("Calibration calibration/arm/x.h: following in 1 s"))
        # The line as the firmware prints it
        printed = re.search(r'printf\("(Built-in calibration: )%s\\n", start_calibration\)',
                            (ROOT / "camera/main.c").read_text())
        self.assertIsNotNone(printed)
        self.assertEqual(terminal.built_in_calibration(printed.group(1) + "none"), "none")

        # Which to send: the most recent, unless the board started with it.
        self.assertIsNone(terminal.calibration_to_load(self.dir, "none"))       # nothing saved
        older, newer = self.dir / "2026-12-08_00-05-00.h", self.dir / "2026-12-08_03-28-17.h"
        older.write_text(LINE + "\n")
        newer.write_text(NEWER + "\n" + ORIENT_LINE + "\n")
        self.assertEqual(terminal.calibration_to_load(self.dir, "calibration/arm/2026-12-08_00-05-00.h"), newer)
        self.assertEqual(terminal.calibration_to_load(self.dir, "none"), newer)
        self.assertEqual(terminal.calibration_to_load(self.dir, "the built-in calibration"), newer)
        self.assertIsNone(terminal.calibration_to_load(self.dir, "calibration/arm/2026-12-08_03-28-17.h"))

    def test_no_auto_load_keeps_the_built_in_one(self):
        (self.dir / "2026-12-08_03-28-17.h").write_text(LINE + "\n")
        board, port_fd = os.openpty()
        keys_read, keys = os.pipe()
        out = io.BytesIO()
        thread = threading.Thread(target=terminal.run, args=(os.ttyname(port_fd), self.dir, keys_read, out),
                                  kwargs={"load_newest": False}, daemon=True)
        thread.start()
        for _ in range(150):
            if b"Camera terminal on" in out.getvalue():
                break
            time.sleep(0.02)
        self.assertNotIn(b"the most recent one is loaded", out.getvalue())
        os.write(board, b"Built-in calibration: calibration/arm/2026-12-08_00-05-00.h\r\n")
        for _ in range(150):
            if b"Built-in calibration" in out.getvalue():
                break
            time.sleep(0.02)
        time.sleep(0.2)
        self.assertFalse(select_ready(board))
        self.assertNotIn(b"The board started with", out.getvalue())
        os.write(keys, b"\x1d")
        thread.join(5)
        self.assertFalse(thread.is_alive())
        for fd in (board, port_fd, keys_read, keys):
            os.close(fd)

    def test_a_port_in_use_says_how_to_free_it(self):
        """A USB serial port another program holds exclusively (screen does) fails with EBUSY.
        Pseudo-terminals ignore that flag, so the error is simulated."""
        def busy(port):
            raise OSError(errno.EBUSY, "Resource busy")
        real, terminal.open_port = terminal.open_port, busy
        self.addCleanup(setattr, terminal, "open_port", real)
        keys_read, keys = os.pipe()
        self.addCleanup(os.close, keys_read)
        self.addCleanup(os.close, keys)
        out = io.BytesIO()
        self.assertEqual(terminal.run("/dev/cu.camera", self.dir, keys_read, out), 1)
        self.assertIn(b"/dev/cu.camera is in use by another program, probably a screen session. "
                      b"Close it (in screen: Ctrl+A then k, then y), or find it with: lsof /dev/cu.camera",
                      out.getvalue())


def select_ready(fd):
    import select
    return bool(select.select([fd], [], [], 0)[0])


if __name__ == "__main__":
    unittest.main()
