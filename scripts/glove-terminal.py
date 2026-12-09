#!/usr/bin/env python3
"""Glove board terminal that keeps every calibration.

  python3 scripts/glove-terminal.py
  python3 scripts/glove-terminal.py --port /dev/cu.usbmodem0005912152901

Use it instead of screen for the glove board (115200 baud). What you type goes
to the board (Enter, c, 1-5, b, a, s, u, and the IMU's z and i), except l.
Ctrl+C or Ctrl+] quits.

Saving: whenever the board prints its "#define FLEX_CALIBRATION { ... }" line
(after every calibration, all fingers or one), the line is saved as a new file
in calibration/glove/, named by the time, such as 2026-12-07_15-42-10.h. No
file is ever replaced.

Startup: the glove firmware is built with the most recent file in
calibration/glove/. Each time the board starts it prints which one ("Built-in
calibration: ..."), and waits a second before following. If a newer file has
been saved since that build, this terminal sends it then, so every restart uses
the most recent calibration without F5 (--no-auto-load turns that off). If the
terminal was not running when the board started, press l. To go back to an
older calibration, delete (or move away) the newer files.

Kept on the glove: the board also keeps each calibration it starts using during
a run (made there, or sent from here) in its own flash, and starts with it,
without the laptop, until a firmware built with another file is flashed. It
then prints "Calibration stored on the glove: ..." instead of "Built-in
calibration: ...", and this terminal sends nothing.

Loading: press l, then type a file's name (or its number in the list) and Enter.
The terminal sends that calibration to the board, which uses it and follows.

The IMU: after z (palm down and level) or t, the board prints a
"#define IMU_MOUNT { ... }" line. It is saved the same way, as a new file in
calibration/imu/, the firmware is built with the most recent one, and at startup
("Built-in IMU calibration: ...") this terminal sends a newer one. To go back,
delete (or move away) the newer files there.
Only the Python standard library is used.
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
DEFAULT_PORT = "/dev/cu.usbmodem0005912152901"
DEFAULT_DIR = ROOT / "calibration/glove"
DEFINE = "#define FLEX_CALIBRATION"
IMU_DEFINE = "#define IMU_MOUNT"           # the IMU's mounting, in calibration/imu/
IMU_STARTUP = re.compile(r"Built-in IMU calibration: (.+)")
NUMBER = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
STARTUP = re.compile(r"Built-in calibration: (.+)")    # printed by the board at every start
QUIT_KEYS = (b"\x1d", b"\x03")  # Ctrl+], Ctrl+C
LOAD_KEYS = (b"l", b"L")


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


def parse_imu_mount(line):
    """The 9 numbers of a complete IMU calibration line, or None."""
    line = line.strip()
    if not line.startswith(IMU_DEFINE + " {") or not line.endswith("}"):
        return None
    body = line[len(IMU_DEFINE):].strip()[1:-1]
    parts = [p.strip() for p in body.split(",")]
    if "{" in body or "}" in body or len(parts) != 9 or not all(NUMBER.fullmatch(p) for p in parts):
        return None
    return [float(p) for p in parts]


def imu_directory_for(directory):
    """Where IMU calibrations go: calibration/imu/ beside calibration/glove/."""
    return Path(directory).parent / "imu"


def calibration_files(directory):
    """The saved calibrations, by name."""
    return sorted(p for p in Path(directory).glob("*.h") if p.is_file())


def startup_file(directory):
    """The calibration the firmware is built with (as in flexsensor/Makefile): the
    most recent, the last of the files named by the time (they sort by time);
    without any, the first file by name. None if there is none."""
    files = calibration_files(directory)
    timed = [p for p in files if p.name[:1].isdigit()]
    return timed[-1] if timed else (files[0] if files else None)


def built_in_calibration(line, startup=STARTUP):
    """What the board says it started with, from its "Built-in calibration:" line
    (such as "calibration/glove/2026-12-09_15-42-10.h", or "none"); None for any other line.
    With startup=IMU_STARTUP, the same for its "Built-in IMU calibration:" line."""
    match = startup.fullmatch(line.strip())
    return match.group(1).strip() if match else None


def calibration_to_load(directory, built_in):
    """The most recent saved calibration if the board started with another one, else None."""
    newest = startup_file(directory)
    if newest is None or Path(built_in).name == newest.name:
        return None
    return newest


def save_calibration(directory, line, now=None, imu=False):
    """Saves the line as a new file named by the time (never replacing a file)
    and returns its path. imu: an IMU calibration line, for calibration/imu/."""
    if (parse_imu_mount(line) if imu else parse_calibration(line)) is None:
        raise ValueError(f"not a complete {'IMU ' if imu else ''}calibration line")
    now = now or datetime.datetime.now()
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    stem = f"{now:%Y-%m-%d_%H-%M-%S}"
    path = directory / f"{stem}.h"
    n = 2
    while path.exists():
        path = directory / f"{stem}_{n}.h"
        n += 1
    if imu:
        text = (f"/* Glove IMU mounting, saved by scripts/glove-terminal.py on {now:%Y-%m-%d %H:%M:%S}.\n"
                f"   The glove board starts with the most recent file here. */\n"
                f"{line.strip()}\n")
    else:
        text = (f"/* Glove calibration, saved by scripts/glove-terminal.py on {now:%Y-%m-%d %H:%M:%S}.\n"
                f"   The glove board starts with the most recent file here; press l in the glove\n"
                f"   terminal to load another. */\n"
                f"{line.strip()}\n")
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(text)
    os.replace(temporary, path)
    return path


def find_calibration(directory, answer):
    """The saved calibration a typed answer names: its file name, with or without
    .h, or its number in the list. Raises ValueError if there is none."""
    answer = answer.strip()
    files = calibration_files(directory)
    if answer.isdigit() and 1 <= int(answer) <= len(files):
        return files[int(answer) - 1]
    name = Path(answer).name
    for candidate in (name, name + ".h"):
        path = Path(directory) / candidate
        if candidate and path.suffix == ".h" and path.is_file():
            return path
    raise ValueError(f"no calibration named {answer!r}")


def read_calibration(path, imu=False):
    """The calibration line saved in a file (imu: the IMU line). Raises ValueError if it has none."""
    define, parse = (IMU_DEFINE, parse_imu_mount) if imu else (DEFINE, parse_calibration)
    for line in Path(path).read_text().splitlines():
        if line.startswith(define) and parse(line) is not None:
            return line.strip()
    raise ValueError(f"{Path(path).name} has no complete {'IMU ' if imu else ''}calibration line")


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


def shown(path):
    """A path as the user sees it: from the repository folder if inside it."""
    try:
        return str(Path(path).resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def calibration_list(directory):
    """The numbered list shown when loading."""
    files = calibration_files(directory)
    if not files:
        return f"No saved calibration in {shown(directory)} yet."
    start = startup_file(directory)
    rows = [f"  {i}. {p.name}" + ("   (the board starts with this one)" if p == start else "")
            for i, p in enumerate(files, 1)]
    return f"Saved calibrations in {shown(directory)}:\r\n" + "\r\n".join(rows)


def port_busy_help(port):
    return (f"{port} is in use by another program, probably a screen session. "
            f"Close it (in screen: Ctrl+A then k, then y), or find it with: lsof {port}")


class LoadPrompt:
    """After l: reads a file name typed by the user, echoing it, until Enter."""

    def __init__(self):
        self.typed = None           # None: not asking

    @property
    def active(self):
        return self.typed is not None

    def start(self, out, directory):
        self.typed = ""
        out.write(f"\r\n[{calibration_list(directory)}]\r\n".encode())
        out.write(b"[Load which? Type its name or number, then Enter. Esc or an empty line cancels.]\r\nload> ")
        out.flush()

    def feed(self, data, out):
        """Returns the answer once Enter is typed ("" if cancelled), else None."""
        for byte in data:
            char = bytes([byte])
            if char in (b"\r", b"\n"):
                answer, self.typed = self.typed, None
                out.write(b"\r\n")
                out.flush()
                return answer
            if char == b"\x1b":
                self.typed = None
                out.write(b"\r\n")
                out.flush()
                return ""
            if char in (b"\x7f", b"\x08"):
                if self.typed:
                    self.typed = self.typed[:-1]
                    out.write(b"\b \b")
            elif 32 <= byte < 127:
                self.typed += char.decode()
                out.write(char)
        out.flush()
        return None


def auto_load(fd, directory, built_in, imu=False):
    """After the board's "Built-in calibration:" line (imu: "Built-in IMU
    calibration:"): sends the most recent saved calibration if it is another one.
    Returns a note for the user."""
    what = "IMU calibration" if imu else "calibration"
    path = calibration_to_load(directory, built_in)
    if path is None:
        return (f"The board started with the most recent saved {what}."
                if startup_file(directory) is not None else
                f"No saved {what} in {shown(directory)} to load.")
    try:
        line = read_calibration(path, imu)
    except (ValueError, OSError) as error:
        return f"The board started with {built_in}. Not loaded: {error}."
    os.write(fd, line.encode() + b"\r")
    return f"The board started with {built_in}, so the most recent saved {what} was sent: {shown(path)}."


def load(fd, directory, answer, out):
    """Sends the calibration the answer names to the board."""
    if not answer.strip():
        say(out, "Not loaded.")
        return
    try:
        path = find_calibration(directory, answer)
        line = read_calibration(path)
    except (ValueError, OSError) as error:
        say(out, f"Not loaded: {error}. Press l to see the list.")
        return
    os.write(fd, line.encode() + b"\r")
    say(out, f"Sent {shown(path)} to the board.")


def run(port, directory, stdin_fd, out, save=True, load_newest=True, imu_directory=None):
    """The terminal. Returns when a quit key is typed or stdin ends. IMU
    calibrations go to imu_directory, by default calibration/imu/ beside directory."""
    imu_directory = Path(imu_directory) if imu_directory is not None else imu_directory_for(directory)
    lines = Lines()
    prompt = LoadPrompt()
    held = b""                      # board output while the user types a name
    fd = None
    waiting = False
    try:
        while True:
            if fd is None:
                try:
                    fd = open_port(port)
                    lines = Lines()
                    say(out, f"Glove terminal on {port}. Ctrl+C or Ctrl+] quits. l = load a saved calibration."
                        + (f" New calibrations are saved in {shown(directory)}." if save else "")
                        + (" When the board starts, the most recent one is loaded." if load_newest else ""))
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
                        notes = []
                        for line in lines.feed(data):
                            built_in = built_in_calibration(line)
                            if load_newest and built_in is not None:
                                notes.append(auto_load(fd, directory, built_in))
                            built_in = built_in_calibration(line, IMU_STARTUP)
                            if load_newest and built_in is not None:
                                notes.append(auto_load(fd, imu_directory, built_in, imu=True))
                            if save and line.startswith(IMU_DEFINE):
                                try:
                                    path = save_calibration(imu_directory, line, imu=True)
                                    notes.append(f"Saved the IMU calibration as {shown(path)}. The glove uses it now"
                                                 + (", and loads it when it restarts while this terminal runs"
                                                    if load_newest else "")
                                                 + " (built in from the next F5).")
                                except (ValueError, OSError) as error:
                                    notes.append(f"IMU calibration not saved: {error}")
                            if save and line.startswith(DEFINE):
                                try:
                                    path = save_calibration(directory, line)
                                    start = startup_file(directory)
                                    notes.append(f"Saved as {shown(path)}." + (
                                        (" The board uses it now, and loads it when it restarts"
                                         " while this terminal runs (built in from the next F5)."
                                         if load_newest else
                                         " The board starts with it from the next build (F5).")
                                        if path == start else
                                        f" The most recent is still {start.name}, which is newer."))
                                except (ValueError, OSError) as error:
                                    notes.append(f"Not saved: {error}")
                        if prompt.active:
                            held += data
                        else:
                            out.write(data)
                            out.flush()
                        for note in notes:
                            say(out, note)
                if stdin_fd in ready:
                    data = os.read(stdin_fd, 64)
                    if not data or any(k in data for k in QUIT_KEYS):
                        return 0
                    while data:
                        if prompt.active:
                            answer = prompt.feed(data, out)
                            data = b""
                            if answer is not None:
                                out.write(held)
                                held = b""
                                load(fd, directory, answer, out)
                        elif data[:1] in LOAD_KEYS:
                            prompt.start(out, directory)
                            data = data[1:]
                        else:
                            # Up to the next l, Enter as screen sends it
                            cut = min((i for i in (data.find(b"l"), data.find(b"L")) if i >= 0), default=len(data))
                            os.write(fd, data[:cut].replace(b"\n", b"\r"))
                            data = data[cut:]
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
    parser.add_argument("--dir", type=Path, default=DEFAULT_DIR, help="where calibrations are saved and loaded")
    parser.add_argument("--imu-dir", type=Path, help="where IMU calibrations go (default: calibration/imu/)")
    parser.add_argument("--no-save", action="store_true", help="do not save new calibrations (l still loads)")
    parser.add_argument("--no-auto-load", action="store_true",
                        help="when the board starts, keep its built-in calibration even if a newer one is saved")
    args = parser.parse_args()

    stdin_fd = sys.stdin.fileno()
    tty_settings = termios.tcgetattr(stdin_fd) if os.isatty(stdin_fd) else None
    try:
        if tty_settings is not None:
            tty.setcbreak(stdin_fd)     # keys go out as typed; Ctrl+C still quits
        return run(args.port, args.dir, stdin_fd, sys.stdout.buffer, save=not args.no_save,
                   load_newest=not args.no_auto_load, imu_directory=args.imu_dir)
    except KeyboardInterrupt:
        return 0
    finally:
        if tty_settings is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, tty_settings)


if __name__ == "__main__":
    sys.exit(main())
