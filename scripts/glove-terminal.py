#!/usr/bin/env python3
"""Glove board terminal that keeps the calibration.

  python3 scripts/glove-terminal.py
  python3 scripts/glove-terminal.py --port /dev/cu.usbmodem0005912152501

Use it instead of screen for the glove board (115200 baud). What you type goes
to the board (Enter, c, 1-5, b, a, s, u). Ctrl+C or Ctrl+] quits.

Whenever the board prints its "#define FLEX_CALIBRATION { ... }" line (after a
calibration), the line is written to flexsensor/include/flex_calibration_saved.h,
replacing the previous one. The glove firmware is rebuilt on every F5, so the
next run starts with that calibration. Only the Python standard library is used.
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
DEFAULT_PORT = "/dev/cu.usbmodem0005912152501"
DEFAULT_HEADER = ROOT / "flexsensor/include/flex_calibration_saved.h"
DEFINE = "#define FLEX_CALIBRATION"
SAVED_NOTE = "/* Saved by scripts/glove-terminal.py"
NUMBER = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
QUIT_KEYS = (b"\x1d", b"\x03")  # Ctrl+], Ctrl+C


def parse_calibration(line):
    """The 5 x 6 numbers of a complete, well-formed calibration line, or None."""
    line = line.strip()
    if not line.startswith(DEFINE + " {") or not line.endswith("}"):
        return None
    body = line[len(DEFINE):].strip()
    groups = re.fullmatch(r"\{\s*((?:\{[^{}]*\}\s*,\s*){4}\{[^{}]*\})\s*\}", body)
    if groups is None:
        return None
    fingers = []
    for group in re.findall(r"\{([^{}]*)\}", groups.group(1)):
        parts = [p.strip() for p in group.split(",")]
        if len(parts) != 6 or not all(NUMBER.fullmatch(p) for p in parts):
            return None
        values = [float(p) for p in parts]
        if values[0] not in (0.0, 1.0):
            return None
        fingers.append(values)
    return fingers


def save_calibration(header, line, now=None):
    """Writes the line at the end of the header, replacing any older one."""
    if parse_calibration(line) is None:
        raise ValueError("not a complete calibration line")
    now = now or datetime.datetime.now()
    header = Path(header)
    old = header.read_text().splitlines() if header.exists() else []
    kept = [l for l in old if not l.startswith(DEFINE) and not l.startswith(SAVED_NOTE)]
    while kept and not kept[-1].strip():
        kept.pop()
    kept += ["", f"{SAVED_NOTE} on {now:%Y-%m-%d %H:%M} */", line.strip()]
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
                    say(out, f"Glove terminal on {port}. Ctrl+C or Ctrl+] quits."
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
                            if save and line.startswith(DEFINE):
                                try:
                                    save_calibration(header, line)
                                    say(out, f"Saved to {header}. The next build (F5) starts with this calibration.")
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
