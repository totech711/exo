import datetime
import errno
import importlib.util
import io
import os
from pathlib import Path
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
HEADER = "/*\n * Saved camera calibration.\n */\n"


class CameraTerminalTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="exo camera terminal ")
        self.addCleanup(self.temp.cleanup)
        self.header = Path(self.temp.name) / "track_calibration.h"
        self.header.write_text(HEADER)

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
                    "To keep it after a reset, " + LINE]:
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

    def test_saving_replaces_the_previous_line_and_keeps_the_comment(self):
        self.header.write_text(HEADER + "\n#define TRACK_CALIBRATION { pasted by hand }\n\n")
        first = LINE.replace("0.912345678", "0.5")
        terminal.save_calibration(self.header, first, datetime.datetime(2026, 12, 2, 2, 30))
        terminal.save_calibration(self.header, LINE, datetime.datetime(2026, 12, 2, 2, 45))
        text = self.header.read_text()
        self.assertTrue(text.startswith(HEADER))
        self.assertEqual(text.count("#define TRACK_CALIBRATION"), 1)
        self.assertEqual(text.count("saved by"), 1)
        self.assertTrue(text.endswith("/* TRACK_CALIBRATION saved by scripts/camera-terminal.py on 2026-12-02 02:45 */\n"
                                      + LINE + "\n"))
        with self.assertRaises(ValueError):
            terminal.save_calibration(self.header, LINE[:-5])
        self.assertTrue(text == self.header.read_text())      # a bad line changes nothing

    def test_each_kind_replaces_only_its_own_line(self):
        # A note from the earlier version of this terminal goes with the old camera line.
        self.header.write_text(HEADER + "\n/* Saved by scripts/camera-terminal.py on 2026-12-05 02:13 */\n" + LINE + "\n")
        terminal.save_calibration(self.header, ORIENT_LINE, datetime.datetime(2026, 12, 5, 9, 0))
        text = self.header.read_text()
        self.assertIn(LINE + "\n", text)
        self.assertTrue(text.endswith("/* TRACK_ORIENT_CALIBRATION saved by scripts/camera-terminal.py on "
                                      "2026-12-05 09:00 */\n" + ORIENT_LINE + "\n"))
        newer = LINE.replace("0.912345678", "0.75")
        terminal.save_calibration(self.header, newer, datetime.datetime(2026, 12, 5, 9, 5))
        text = self.header.read_text()
        self.assertNotIn(LINE, text)
        self.assertNotIn("/* Saved by", text)
        self.assertEqual(text.count("#define TRACK_CALIBRATION"), 1)
        self.assertEqual(text.count("#define TRACK_ORIENT_CALIBRATION"), 1)
        self.assertIn(ORIENT_LINE + "\n", text)
        self.assertTrue(text.endswith(newer + "\n"))
        orient2 = ORIENT_LINE.replace("1.0625", "-0.98")
        terminal.save_calibration(self.header, orient2)
        text = self.header.read_text()
        self.assertEqual(text.count("#define TRACK_ORIENT_CALIBRATION"), 1)
        self.assertIn(orient2, text)
        self.assertIn(newer, text)
        self.assertEqual(text.count("saved by"), 2)

    def test_saved_file_loads_in_the_firmware(self):
        """The camera board's own startup code (track_init) reads the saved header."""
        include = Path(self.temp.name) / "include"
        include.mkdir()
        header = include / "track_calibration.h"
        header.write_text(HEADER)
        terminal.save_calibration(header, LINE)
        terminal.save_calibration(header, ORIENT_LINE)
        program = Path(self.temp.name) / "check.c"
        program.write_text("""
#include <assert.h>
#include <stdio.h>
#include "hand_track.h"
int main(void)
{
    static track_state_t s;
    track_init(&s);
    assert(s.cal.valid);
    assert(s.cal.cam[0][0] == 0.912345678f && s.cal.cam[0][8] == 2.5e-05f && s.cal.cam[1][11] == 1.0f);
    assert(s.cal.cam[1][3] == 160.25f && s.cal.cam[1][8] == -3.5e-06f);
    assert(s.orient.roll_gain == 1.0625f && s.orient.ball_deg[0] == 12.5f && s.orient.ball_deg[4] == 1000.0f);
    assert(s.orient.pitch_gain == 1.125f && s.orient.bottom_deg == -9.25f && s.orient.distance_mm[2] == 51.0f);
    printf("loaded\\n");
    return 0;
}
""")
        executable = Path(self.temp.name) / "check"
        compiler = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run(compiler + [
            "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(include),
            "-I", str(ROOT / "tests/stubs"), "-I", str(ROOT / "camera/include"), "-I", str(ROOT / "library"),
            "-I", str(ROOT), str(ROOT / "camera/source/hand_track.c"), str(ROOT / "camera/source/hand_orient.c"),
            str(ROOT / "camera/source/track_calibrate.c"),
            str(ROOT / "library/track_packet.c"), str(ROOT / "modules/kinematics.c"),
            str(ROOT / "modules/arm_calibration.c"), str(program), "-o", str(executable), "-lm",
        ], check=True)
        self.assertEqual(subprocess.run([str(executable)], capture_output=True, text=True, check=True).stdout,
                         "loaded\n")

    def test_lines_split_anywhere(self):
        lines = terminal.Lines()
        self.assertEqual(lines.feed(b"sensors 1 2"), [])
        self.assertEqual(lines.feed(b" 3\r\n#define TRACK_CALIB"), ["sensors 1 2 3"])
        self.assertEqual(lines.feed(LINE[len("#define TRACK_CALIB"):].encode() + b"\r\nPress"), [LINE])

    def test_terminal_on_a_serial_port(self):
        """A pseudo-terminal stands in for the camera board's serial port."""
        board, port_fd = os.openpty()
        port = os.ttyname(port_fd)
        keys_read, keys = os.pipe()
        out = io.BytesIO()
        result = []
        thread = threading.Thread(target=lambda: result.append(terminal.run(port, self.header, keys_read, out)),
                                  daemon=True)
        thread.start()

        def wait_for(check, what):
            for _ in range(100):
                if check():
                    return
                time.sleep(0.02)
            self.fail(what)

        wait_for(lambda: b"Camera terminal on" in out.getvalue(), "no banner")

        # Keys go to the board, Enter as a carriage return.
        os.write(keys, b"c\nb")
        received = b""
        for _ in range(100):
            received += os.read(board, 64) if select_ready(board) else b""
            if len(received) >= 3:
                break
            time.sleep(0.02)
        self.assertEqual(received, b"c\rb")

        # The board's output is shown, and its calibration line saved, even in pieces.
        os.write(board, b"Calibrated. The points are 6 mm (typical)\r\n" + LINE[:40].encode())
        time.sleep(0.1)
        os.write(board, LINE[40:].encode() + b"\r\nPress Enter to follow\r\n")
        wait_for(lambda: LINE in self.header.read_text(), "calibration not saved")
        wait_for(lambda: b"Saved the camera calibration to " in out.getvalue(), "no note")
        os.write(board, b"Orientation calibrated.\r\n" + ORIENT_LINE.encode() + b"\r\n")
        wait_for(lambda: ORIENT_LINE in self.header.read_text(), "orientation not saved")
        wait_for(lambda: b"Saved the hand orientation calibration to " in out.getvalue(), "no orientation note")
        self.assertIn(LINE, self.header.read_text())
        self.assertIn(b"Calibrated. The points are 6 mm (typical)\r\n", out.getvalue())

        os.write(keys, b"\x1d")                   # Ctrl+] quits
        thread.join(5)
        self.assertFalse(thread.is_alive())
        self.assertEqual(result, [0])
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
        self.assertEqual(terminal.run("/dev/cu.camera", self.header, keys_read, out), 1)
        self.assertIn(b"/dev/cu.camera is in use by another program, probably a screen session. "
                      b"Close it (in screen: Ctrl+A then k, then y), or find it with: lsof /dev/cu.camera",
                      out.getvalue())


def select_ready(fd):
    import select
    return bool(select.select([fd], [], [], 0)[0])


if __name__ == "__main__":
    unittest.main()
