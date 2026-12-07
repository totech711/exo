#!/usr/bin/env python3
"""Glove board terminal that keeps the calibration.

  python3 scripts/glove-terminal.py
  python3 scripts/glove-terminal.py --port /dev/cu.usbmodem0005912152501
  python scripts\\glove-terminal.py              (Windows: finds the glove's COM port; needs pyserial)
  python scripts\\glove-terminal.py --port COM6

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
import os
from pathlib import Path
import re
import select
import sys
import time

WINDOWS = os.name == "nt"
if not WINDOWS:
    import fcntl
    import termios
    import tty

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PORT = "/dev/cu.usbmodem0005912152501"
GLOVE_JLINK_SERIAL = "591215250"     # the glove board's J-Link, which also provides its COM port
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


def configured_glove_serial():
    """The glove board's J-Link serial from setup-dual-debug.py's flexsensor/.vscode/launch.json."""
    import json
    try:
        launch = json.loads((ROOT / "flexsensor/.vscode/launch.json").read_text())
        return str(launch["configurations"][0]["serialNumber"])
    except (OSError, ValueError, KeyError, IndexError):
        return GLOVE_JLINK_SERIAL


def find_windows_port(jlink_serial=GLOVE_JLINK_SERIAL):
    """The COM port whose USB serial number is the glove board's J-Link, or None."""
    from serial.tools import list_ports
    for info in list_ports.comports():
        if info.serial_number and info.serial_number.lstrip("0") == jlink_serial.lstrip("0"):
            return info.device
    return None


def run_windows(port, header, out, save=True, jlink_serial=GLOVE_JLINK_SERIAL):
    """The same terminal on Windows, using pyserial and the console's msvcrt."""
    try:
        import serial
    except ImportError:
        say(out, "pyserial is missing: run  python -m pip install pyserial")
        return 1
    import msvcrt

    def key():
        """Bytes typed since the last call; None when a quit key was typed."""
        typed = b""
        while msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):        # arrow and function keys: ignore
                msvcrt.getwch()
                continue
            data = ch.encode("utf-8", "replace")
            if data in QUIT_KEYS:
                return None
            typed += data.replace(b"\n", b"\r")   # Enter, as screen sends it
        return typed

    lines = Lines()
    connection = None
    waiting = False
    try:
        while True:
            if connection is None:
                device = port or find_windows_port(jlink_serial)
                try:
                    if device is None:
                        raise serial.SerialException(f"no COM port for J-Link {jlink_serial}; is the glove board plugged in?")
                    connection = serial.Serial(device, 115200, bytesize=8, parity="N", stopbits=1, timeout=0)
                    lines = Lines()
                    say(out, f"Glove terminal on {device}. Ctrl+C or Ctrl+] quits."
                        + (f" Calibrations are saved to {header}." if save else ""))
                    waiting = False
                except serial.SerialException as error:
                    if "PermissionError" in str(error) or "Access is denied" in str(error):
                        say(out, f"{device} is in use by another program (PuTTY, another terminal?). Close it first.")
                        return 1
                    if not waiting:
                        say(out, f"Waiting for the glove board ({error})...")
                        waiting = True
                    if key() is None:
                        return 0
                    time.sleep(1.0)
                    continue
            try:
                data = connection.read(connection.in_waiting or 1)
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
                typed = key()
                if typed is None:
                    return 0
                if typed:
                    connection.write(typed)
                if not data:
                    time.sleep(0.02)
            except serial.SerialException as error:
                say(out, f"Lost the glove board ({error}).")
                connection.close()
                connection = None
    except KeyboardInterrupt:
        return 0
    finally:
        if connection is not None:
            connection.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default=None if WINDOWS else DEFAULT_PORT,
                        help="default: " + ("the COM port of the glove's J-Link" if WINDOWS else DEFAULT_PORT))
    parser.add_argument("--jlink-serial", help="Windows: the glove board's J-Link serial number "
                        "(default: the one in flexsensor/.vscode/launch.json)")
    parser.add_argument("--header", type=Path, default=DEFAULT_HEADER, help="where calibrations are saved")
    parser.add_argument("--no-save", action="store_true", help="only a terminal")
    args = parser.parse_args()
    if WINDOWS:
        return run_windows(args.port, args.header, sys.stdout.buffer, save=not args.no_save,
                           jlink_serial=args.jlink_serial or configured_glove_serial())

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
