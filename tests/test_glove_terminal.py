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
spec = importlib.util.spec_from_file_location("glove_terminal", ROOT / "scripts/glove-terminal.py")
terminal = importlib.util.module_from_spec(spec)
spec.loader.exec_module(terminal)

# As the glove board prints it (glove.c, print_calibration): %.9g, a finger with no curve as zeros.
LINE = ("#define FLEX_CALIBRATION { { 1, 0.290626466, -0.279458582, 0.418752939, 2038.59009, 460.983215 },"
        " { 0, 0, 0, 0, 0, 0 }, { 1, 0.236094385, -0.228298292, 0.526307702, 1691.99683, 560.216858 },"
        " { 1, 0.259806484, -0.246515527, 0.480236709, 885.030029, 319.350006 },"
        " { 1, 2.5e-05, -1e+10, 0.440301239, 2104.49658, 532.096619 } }")
HEADER = "/*\n * Saved flex sensor calibration.\n */\n"


class GloveTerminalTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="exo glove terminal ")
        self.addCleanup(self.temp.cleanup)
        self.header = Path(self.temp.name) / "flex_calibration_saved.h"
        self.header.write_text(HEADER)

    def test_only_complete_lines_are_calibrations(self):
        fingers = terminal.parse_calibration(LINE + "  ")
        self.assertEqual(len(fingers), 5)
        self.assertEqual(fingers[1], [0.0] * 6)
        self.assertEqual(fingers[4][1:3], [2.5e-05, -1e+10])
        for bad in [LINE[:-20],                                  # cut off
                    LINE.replace("{ 0, 0, 0, 0, 0, 0 },", ""),   # four fingers
                    LINE.replace("{ 0, 0, 0, 0, 0, 0 }", "{ 0, 0, 0, 0, 0 }"),
                    LINE.replace("{ 0, 0", "{ 2, 0"),            # valid must be 0 or 1
                    LINE.replace("0.236094385", "0.23x"),
                    "sensors 2800 1700 1600 2900 3000",
                    "To keep it after a reset, " + LINE]:
            self.assertIsNone(terminal.parse_calibration(bad), bad)

    def test_saving_replaces_the_previous_line_and_keeps_the_comment(self):
        self.header.write_text(HEADER + "\n#define FLEX_CALIBRATION { pasted by hand }\n\n")
        first = LINE.replace("0.290626466", "0.5")
        terminal.save_calibration(self.header, first, datetime.datetime(2026, 12, 2, 2, 30))
        terminal.save_calibration(self.header, LINE, datetime.datetime(2026, 12, 2, 2, 45))
        text = self.header.read_text()
        self.assertTrue(text.startswith(HEADER))
        self.assertEqual(text.count("#define FLEX_CALIBRATION"), 1)
        self.assertEqual(text.count("/* Saved by"), 1)
        self.assertTrue(text.endswith("/* Saved by scripts/glove-terminal.py on 2026-12-02 02:45 */\n" + LINE + "\n"))
        with self.assertRaises(ValueError):
            terminal.save_calibration(self.header, LINE[:-5])
        self.assertTrue(text == self.header.read_text())      # a bad line changes nothing

    def test_saved_file_loads_in_the_firmware(self):
        """The glove's own startup code (glove_init) reads the saved header."""
        include = Path(self.temp.name) / "include"
        include.mkdir()
        header = include / "flex_calibration_saved.h"
        header.write_text(HEADER)
        terminal.save_calibration(header, LINE)
        program = Path(self.temp.name) / "check.c"
        program.write_text("""
#include <assert.h>
#include <stdio.h>
#include "glove_track.h"
int main(void)
{
    glove_state_t s;
    glove_init(&s);
    assert(glove_calibrated(&s) == 0x1DU);
    assert(s.model[0].a == 0.290626466f && s.model[3].half == 319.350006f && s.model[4].b == -1e10f);
    printf("loaded\\n");
    return 0;
}
""")
        executable = Path(self.temp.name) / "check"
        compiler = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run(compiler + [
            "-std=gnu99", "-Wall", "-Wextra", "-Werror", "-DAPP_GLOVE", "-I", str(include),
            "-I", str(ROOT / "tests/stubs"), "-I", str(ROOT / "flexsensor/include"), "-I", str(ROOT / "library"),
            str(ROOT / "flexsensor/source/glove_track.c"), str(ROOT / "flexsensor/source/flex_fit.c"),
            str(ROOT / "library/finger_packet.c"), str(program), "-o", str(executable), "-lm",
        ], check=True)
        self.assertEqual(subprocess.run([str(executable)], capture_output=True, text=True, check=True).stdout,
                         "loaded\n")

    def test_lines_split_anywhere(self):
        lines = terminal.Lines()
        self.assertEqual(lines.feed(b"sensors 1 2"), [])
        self.assertEqual(lines.feed(b" 3\r\n#define FLEX_CALIB"), ["sensors 1 2 3"])
        self.assertEqual(lines.feed(LINE[len("#define FLEX_CALIB"):].encode() + b"\r\nPress"), [LINE])

    def test_terminal_on_a_serial_port(self):
        """A pseudo-terminal stands in for the glove's serial port."""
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

        wait_for(lambda: b"Glove terminal on" in out.getvalue(), "no banner")

        # Keys go to the board, Enter as a carriage return.
        os.write(keys, b"c\n2")
        received = b""
        for _ in range(100):
            received += os.read(board, 64) if select_ready(board) else b""
            if len(received) >= 3:
                break
            time.sleep(0.02)
        self.assertEqual(received, b"c\r2")

        # The board's output is shown, and its calibration line saved, even in pieces.
        os.write(board, b"Calibrated:\r\n  thumb  typical error 3%\r\n" + LINE[:40].encode())
        time.sleep(0.1)
        os.write(board, LINE[40:].encode() + b"\r\nPress Enter to follow\r\n")
        wait_for(lambda: LINE in self.header.read_text(), "calibration not saved")
        wait_for(lambda: b"The next build (F5) starts with this calibration." in out.getvalue(), "no note")
        self.assertIn(b"  thumb  typical error 3%\r\n", out.getvalue())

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
        self.assertEqual(terminal.run("/dev/cu.glove", self.header, keys_read, out), 1)
        self.assertIn(b"/dev/cu.glove is in use by another program, probably a screen session. "
                      b"Close it (in screen: Ctrl+A then k, then y), or find it with: lsof /dev/cu.glove",
                      out.getvalue())


def select_ready(fd):
    import select
    return bool(select.select([fd], [], [], 0)[0])


if __name__ == "__main__":
    unittest.main()
