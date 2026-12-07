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
class GloveTerminalTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="exo glove terminal ")
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name) / "calibration" / "glove"
        self.dir.mkdir(parents=True)
        (self.dir / "README.md").write_text("Not a calibration.\n")

    def names(self):
        return [p.name for p in terminal.calibration_files(self.dir)]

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

    def test_first_save_is_main_then_one_new_file_each_time(self):
        first = LINE.replace("0.290626466", "0.5")
        main = terminal.save_calibration(self.dir, first, datetime.datetime(2026, 12, 7, 15, 42, 10))
        self.assertEqual(main, self.dir / "main.h")
        later = terminal.save_calibration(self.dir, LINE, datetime.datetime(2026, 12, 7, 15, 43, 5))
        same_second = terminal.save_calibration(self.dir, LINE, datetime.datetime(2026, 12, 7, 15, 43, 5))
        self.assertEqual(self.names(), ["2026-12-07_15-43-05.h", "2026-12-07_15-43-05_2.h", "main.h"])
        self.assertEqual((later.name, same_second.name), ("2026-12-07_15-43-05.h", "2026-12-07_15-43-05_2.h"))
        self.assertEqual(terminal.read_calibration(main), first)    # main is never replaced
        self.assertEqual(terminal.read_calibration(later), LINE)
        self.assertTrue(later.read_text().startswith(
            "/* Glove calibration, saved by scripts/glove-terminal.py on 2026-12-07 15:43:05."))
        with self.assertRaises(ValueError):
            terminal.save_calibration(self.dir, LINE[:-5])
        self.assertEqual(len(self.names()), 3)                     # a bad line saves nothing

    def test_without_main_the_first_file_by_name_is_used(self):
        self.assertIsNone(terminal.startup_file(self.dir))
        for name in ["2026-12-07_16-00-00.h", "2026-12-06_09-30-00.h"]:
            (self.dir / name).write_text(LINE + "\n")
        self.assertEqual(terminal.startup_file(self.dir).name, "2026-12-06_09-30-00.h")
        # Not main: a file already exists, so the next one gets the time.
        saved = terminal.save_calibration(self.dir, LINE, datetime.datetime(2026, 12, 7, 8, 0, 0))
        self.assertEqual(saved.name, "2026-12-07_08-00-00.h")
        (self.dir / "main.h").write_text(LINE + "\n")
        self.assertEqual(terminal.startup_file(self.dir).name, "main.h")

    def test_a_typed_name_or_number_finds_the_file(self):
        for name in ["main.h", "2026-12-07_15-43-05.h"]:
            (self.dir / name).write_text(LINE + "\n")
        find = lambda answer: terminal.find_calibration(self.dir, answer).name
        self.assertEqual(find("2026-12-07_15-43-05"), "2026-12-07_15-43-05.h")
        self.assertEqual(find(" main.h "), "main.h")
        self.assertEqual(find("calibration/glove/main"), "main.h")
        self.assertEqual(find("1"), "2026-12-07_15-43-05.h")       # as numbered in the list
        self.assertEqual(find("2"), "main.h")
        for bad in ["3", "nope", "README.md", "README", ""]:
            with self.assertRaises(ValueError, msg=bad):
                terminal.find_calibration(self.dir, bad)
        listing = terminal.calibration_list(self.dir)
        self.assertIn("  1. 2026-12-07_15-43-05.h\r\n  2. main.h   (the board starts with this one)", listing)

    def test_a_file_without_a_calibration_line_cannot_be_loaded(self):
        empty = self.dir / "empty.h"
        empty.write_text("/* nothing */\n")
        with self.assertRaises(ValueError):
            terminal.read_calibration(empty)

    def test_saved_file_loads_in_the_firmware(self):
        """The glove firmware, built as flexsensor/Makefile builds it, starts with the
        saved file, and reads the line the terminal sends to load one the same way."""
        terminal.save_calibration(self.dir, LINE)
        program = Path(self.temp.name) / "check.c"
        program.write_text("""
#include <assert.h>
#include <stdio.h>
#include "glove_track.h"
int main(int argc, char **argv)
{
    assert(argc == 2);
    glove_state_t s;
    glove_init(&s);
    assert(glove_calibrated(&s) == 0x1DU);
    assert(s.model[0].a == 0.290626466f && s.model[3].half == 319.350006f && s.model[4].b == -1e10f);
    flex_model_t sent[GLOVE_FINGERS];
    assert(glove_parse_calibration(argv[1], sent));
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        assert(sent[f].valid == s.model[f].valid && sent[f].a == s.model[f].a && sent[f].b == s.model[f].b &&
               sent[f].d == s.model[f].d && sent[f].mid == s.model[f].mid && sent[f].half == s.model[f].half);
    }
    printf("loaded\\n");
    return 0;
}
""")
        executable = Path(self.temp.name) / "check"
        compiler = shlex.split(os.environ.get("CC", "cc"))
        subprocess.run(compiler + [
            "-std=gnu99", "-Wall", "-Wextra", "-Werror", "-DAPP_GLOVE",
            '-DFLEX_CALIBRATION_FILE="glove/main.h"', "-I", str(self.dir.parent),
            "-I", str(ROOT / "tests/stubs"), "-I", str(ROOT / "flexsensor/include"), "-I", str(ROOT / "library"),
            str(ROOT / "flexsensor/source/glove_track.c"), str(ROOT / "flexsensor/source/flex_fit.c"),
            str(ROOT / "library/finger_packet.c"), str(program), "-o", str(executable), "-lm",
        ], check=True)
        sent = terminal.read_calibration(terminal.find_calibration(self.dir, "main"))
        self.assertEqual(subprocess.run([str(executable), sent], capture_output=True, text=True,
                                        check=True).stdout, "loaded\n")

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

        wait_for(lambda: b"Glove terminal on" in out.getvalue(), "no banner")
        self.assertIn(b"l = load a saved calibration", out.getvalue())

        # Keys go to the board, Enter as a carriage return.
        os.write(keys, b"c\n2")
        board_reads(b"c\r2")

        # The board's output is shown, and its calibration line saved, even in pieces:
        # the first as main.h, the next under its time.
        first = LINE.replace("0.290626466", "0.5")
        os.write(board, b"Calibrated:\r\n  thumb  typical error 3%\r\n" + first[:40].encode())
        time.sleep(0.1)
        os.write(board, first[40:].encode() + b"\r\nPress Enter to follow\r\n")
        wait_for(lambda: (self.dir / "main.h").exists(), "first calibration not saved as main.h")
        wait_for(lambda: b"The board starts with it from the next build (F5)." in out.getvalue(), "no note")
        self.assertIn(b"  thumb  typical error 3%\r\n", out.getvalue())
        os.write(board, LINE.encode() + b"\r\n")
        wait_for(lambda: len(self.names()) == 2, "second calibration not saved")
        wait_for(lambda: b"The board still starts with main.h; press l to load this one." in out.getvalue(),
                 "no note for the second")
        self.assertEqual(terminal.read_calibration(self.dir / "main.h"), first)

        # l lists the files and asks for one; the board's output waits meanwhile.
        os.write(keys, b"l")
        wait_for(lambda: b"load> " in out.getvalue(), "no prompt")
        self.assertIn(b"main.h   (the board starts with this one)", out.getvalue())
        os.write(board, b"sensors held back\r\n")
        time.sleep(0.2)
        self.assertNotIn(b"sensors held back", out.getvalue())
        os.write(keys, b"mainx\x7f\r")                 # a typo, rubbed out
        board_reads(first.encode() + b"\r")           # only the line: l and the name stay here
        wait_for(lambda: b"sensors held back" in out.getvalue(), "held output not shown")
        wait_for(lambda: b"to the board.]" in out.getvalue(), "no sent note")

        # A name that is not there loads nothing.
        os.write(keys, b"lnope\r")
        wait_for(lambda: b"Not loaded: no calibration named 'nope'. Press l to see the list." in out.getvalue(),
                 "no not-loaded note")
        self.assertFalse(select_ready(board))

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
        self.assertEqual(terminal.run("/dev/cu.glove", self.dir, keys_read, out), 1)
        self.assertIn(b"/dev/cu.glove is in use by another program, probably a screen session. "
                      b"Close it (in screen: Ctrl+A then k, then y), or find it with: lsof /dev/cu.glove",
                      out.getvalue())


def select_ready(fd):
    import select
    return bool(select.select([fd], [], [], 0)[0])


if __name__ == "__main__":
    unittest.main()
