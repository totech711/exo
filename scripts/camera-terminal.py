#!/usr/bin/env python3
"""Camera board terminal that keeps the camera calibration.

  python3 scripts/camera-terminal.py
  python3 scripts/camera-terminal.py --port /dev/cu.usbmodem0005912143691

Use it instead of screen for the Pixy camera board (115200 baud). What you type
goes to the board (Enter, c, o, b, a, s, u). Ctrl+C or Ctrl+] quits.

The board prints a "#define TRACK_CALIBRATION { ... }" line after a completed
camera calibration and a "#define TRACK_ORIENT_CALIBRATION { ... }" line after a
completed hand orientation calibration. Each is written to
camera/include/track_calibration.h, replacing the previous line of the same
kind and keeping the other. The camera firmware is rebuilt on every F5, so the
next run starts calibrated. A calibration that is stopped or fails prints no
line, so the saved one stays. Only the Python standard library is used.
"""

import argparse
import datetime
import errno
import fcntl
import os
from pathlib import Path
import re
import select
import sys
import termios
import tty

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PORT = "/dev/cu.usbmodem0005912143691"
DEFAULT_HEADER = ROOT / "camera/include/track_calibration.h"
DEFINE = "#define TRACK_CALIBRATION"               # the camera models
ORIENT_DEFINE = "#define TRACK_ORIENT_CALIBRATION"  # the hand's roll and pitch
ORIENT_NUMBERS = 14
LEGACY_NOTE = "/* Saved by scripts/camera-terminal.py"     # older notes, camera line only
WHAT = {DEFINE: "camera calibration", ORIENT_DEFINE: "hand orientation calibration"}
NUMBER = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
QUIT_KEYS = (b"\x1d", b"\x03")  # Ctrl+], Ctrl+C


def parse_calibration(line):
    """The 2 x 12 numbers (one camera model each) of a complete calibration line, or None."""
    line = line.strip()
    if not line.startswith(DEFINE + " {") or not line.endswith("}"):
        return None
    body = line[len(DEFINE):].strip()
    groups = re.fullmatch(r"\{\s*(\{[^{}]*\}\s*,\s*\{[^{}]*\})\s*\}", body)
    if groups is None:
        return None
    cameras = []
    for group in re.findall(r"\{([^{}]*)\}", groups.group(1)):
        parts = [p.strip() for p in group.split(",")]
        if len(parts) != 12 or not all(NUMBER.fullmatch(p) for p in parts):
            return None
        cameras.append([float(p) for p in parts])
    return cameras


def parse_orientation(line):
    """The 14 numbers of a complete orientation line, or None."""
    line = line.strip()
    if not line.startswith(ORIENT_DEFINE + " {") or not line.endswith("}"):
        return None
    body = line[len(ORIENT_DEFINE):].strip()[1:-1]
    if "{" in body or "}" in body:
        return None
    parts = [p.strip() for p in body.split(",")]
    if len(parts) != ORIENT_NUMBERS or not all(NUMBER.fullmatch(p) for p in parts):
        return None
    return [float(p) for p in parts]


def define_of(line):
    """Which saved line this is (DEFINE or ORIENT_DEFINE) if it is a complete one, else None."""
    if parse_calibration(line) is not None:
        return DEFINE
    if parse_orientation(line) is not None:
        return ORIENT_DEFINE
    return None


def note_for(define):
    return f"/* {define.split()[1]} saved by scripts/camera-terminal.py"


def save_calibration(header, line, now=None):
    """Writes the line at the end of the header, replacing any older line of the
    same kind and keeping the other kind."""
    define = define_of(line)
    if define is None:
        raise ValueError("not a complete calibration line")
    now = now or datetime.datetime.now()
    header = Path(header)
    old = header.read_text().splitlines() if header.exists() else []
    notes = (note_for(define),) + ((LEGACY_NOTE,) if define == DEFINE else ())
    kept = [l for l in old if not l.startswith(define + " ") and not l.startswith(notes)]
    while kept and not kept[-1].strip():
        kept.pop()
    kept += ["", f"{note_for(define)} on {now:%Y-%m-%d %H:%M} */", line.strip()]
    temporary = header.with_name(header.name + ".tmp")
    temporary.write_text("\n".join(kept) + "\n")
    os.replace(temporary, header)


class Lines:
    """Collects received bytes into complete text lines."""

    def __init__(self):
        self.pending = b""

    def feed(self, data):
        self.pending += data
        *complete, self.pending = self.pending.split(b"\n")
        return [l.rstrip(b"\r").decode("utf-8", "replace") for l in complete]


def open_port(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)       # no second program on the port
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0                                                  # iflag: raw
        attrs[1] = 0                                                  # oflag: raw
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL       # 8N1, no flow control
        attrs[3] = 0                                                  # lflag: raw
        attrs[4] = attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    except OSError:
        os.close(fd)
        raise
    return fd


def say(out, text):
    out.write(f"\r\n[{text}]\r\n".encode())
    out.flush()


def port_busy_help(port):
    return (f"{port} is in use by another program, probably a screen session. "
            f"Close it (in screen: Ctrl+A then k, then y), or find it with: lsof {port}")


def run(port, header, stdin_fd, out, save=True):
    """The terminal. Returns when a quit key is typed or stdin ends."""
    lines = Lines()
    fd = None
    waiting = False
    try:
        while True:
            if fd is None:
                try:
                    fd = open_port(port)
                    lines = Lines()
                    say(out, f"Camera terminal on {port}. Ctrl+C or Ctrl+] quits."
                        + (f" Calibrations are saved to {header}." if save else ""))
                    waiting = False
                except OSError as error:
                    if error.errno == errno.EBUSY:
                        say(out, port_busy_help(port))
                        return 1
                    if not waiting:
                        say(out, f"Waiting for {port} ({error.strerror})...")
                        waiting = True
                    ready, _, _ = select.select([stdin_fd], [], [], 1.0)
                    if ready:
                        data = os.read(stdin_fd, 64)
                        if not data or any(k in data for k in QUIT_KEYS):
                            return 0
                    continue

            ready, _, _ = select.select([fd, stdin_fd], [], [], 0.5)
            try:
                if fd in ready:
                    data = os.read(fd, 4096)
                    if data:
                        out.write(data)
                        out.flush()
                        for line in lines.feed(data):
                            if save and line.startswith((DEFINE + " ", ORIENT_DEFINE + " ")):
                                try:
                                    save_calibration(header, line)
                                    say(out, f"Saved the {WHAT[define_of(line)]} to {header}. "
                                             "The next build (F5) starts with it.")
                                except (ValueError, OSError) as error:
                                    say(out, f"Not saved: {error}")
                if stdin_fd in ready:
                    data = os.read(stdin_fd, 64)
                    if not data or any(k in data for k in QUIT_KEYS):
                        return 0
                    os.write(fd, data.replace(b"\n", b"\r"))     # Enter, as screen sends it
            except OSError as error:
                if error.errno in (errno.EAGAIN, errno.EINTR):
                    continue
                say(out, f"Lost {port} ({error.strerror}).")
                os.close(fd)
                fd = None
    finally:
        if fd is not None:
            os.close(fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--header", type=Path, default=DEFAULT_HEADER, help="where calibrations are saved")
    parser.add_argument("--no-save", action="store_true", help="only a terminal")
    args = parser.parse_args()

    stdin_fd = sys.stdin.fileno()
    tty_settings = termios.tcgetattr(stdin_fd) if os.isatty(stdin_fd) else None
    try:
        if tty_settings is not None:
            tty.setcbreak(stdin_fd)     # keys go out as typed; Ctrl+C still quits
        return run(args.port, args.header, stdin_fd, sys.stdout.buffer, save=not args.no_save)
    except KeyboardInterrupt:
        return 0
    finally:
        if tty_settings is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, tty_settings)


if __name__ == "__main__":
    sys.exit(main())
