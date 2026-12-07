#!/usr/bin/env python3
"""Glove board terminal that keeps every calibration.

  python3 scripts/glove-terminal.py
  python3 scripts/glove-terminal.py --port /dev/cu.usbmodem0005912152481

Use it instead of screen for the glove board (115200 baud). What you type goes
to the board (Enter, c, 1-5, b, a, s, u), except l. Ctrl+C or Ctrl+] quits.

Saving: whenever the board prints its "#define FLEX_CALIBRATION { ... }" line
(after every calibration, all fingers or one), the line is saved as a new file
in calibration/glove/, named by the time, such as 2026-12-07_15-42-10.h. The
first one, when the folder has no calibration yet, is named main.h instead.

Startup: the glove firmware is built with calibration/glove/main.h (or, without
it, the first file there by name) and follows it from the start. To start with
another calibration, copy that file over main.h and press F5.

Loading: press l, then type a file's name (or its number in the list) and Enter.
The terminal sends that calibration to the board, which uses it and follows.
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
DEFAULT_PORT = "/dev/cu.usbmodem0005912152481"
DEFAULT_DIR = ROOT / "calibration/glove"
MAIN_NAME = "main.h"                # the calibration the firmware starts with
DEFINE = "#define FLEX_CALIBRATION"
NUMBER = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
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


def calibration_files(directory):
    """The saved calibrations, by name."""
    return sorted(p for p in Path(directory).glob("*.h") if p.is_file())


def startup_file(directory):
    """The calibration the firmware is built with (as in flexsensor/Makefile):
    main.h, or else the first file by name. None if there is none."""
    main = Path(directory) / MAIN_NAME
    if main.is_file():
        return main
    files = calibration_files(directory)
    return files[0] if files else None


def save_calibration(directory, line, now=None):
    """Saves the line as a new file and returns its path: main.h if the folder has
    no calibration yet, otherwise named by the time (never replacing a file)."""
    if parse_calibration(line) is None:
        raise ValueError("not a complete calibration line")
    now = now or datetime.datetime.now()
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    if not calibration_files(directory):
        path = directory / MAIN_NAME
    else:
        stem = f"{now:%Y-%m-%d_%H-%M-%S}"
        path = directory / f"{stem}.h"
        n = 2
        while path.exists():
            path = directory / f"{stem}_{n}.h"
            n += 1
    text = (f"/* Glove calibration, saved by scripts/glove-terminal.py on {now:%Y-%m-%d %H:%M:%S}.\n"
            f"   The glove board starts with {MAIN_NAME} here (or else the first file by name);\n"
            f"   press l in the glove terminal to load another. */\n"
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


def read_calibration(path):
    """The calibration line saved in a file. Raises ValueError if it has none."""
    for line in Path(path).read_text().splitlines():
        if line.startswith(DEFINE) and parse_calibration(line) is not None:
            return line.strip()
    raise ValueError(f"{Path(path).name} has no complete calibration line")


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


def run(port, directory, stdin_fd, out, save=True):
    """The terminal. Returns when a quit key is typed or stdin ends."""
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
                        + (f" New calibrations are saved in {shown(directory)}." if save else ""))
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
                            if save and line.startswith(DEFINE):
                                try:
                                    path = save_calibration(directory, line)
                                    notes.append(f"Saved as {shown(path)}." + (
                                        " The board starts with it from the next build (F5)."
                                        if path.name == MAIN_NAME else
                                        f" The board still starts with {MAIN_NAME}; press l to load this one."))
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
    parser.add_argument("--no-save", action="store_true", help="only a terminal")
    args = parser.parse_args()

    stdin_fd = sys.stdin.fileno()
    tty_settings = termios.tcgetattr(stdin_fd) if os.isatty(stdin_fd) else None
    try:
        if tty_settings is not None:
            tty.setcbreak(stdin_fd)     # keys go out as typed; Ctrl+C still quits
        return run(args.port, args.dir, stdin_fd, sys.stdout.buffer, save=not args.no_save)
    except KeyboardInterrupt:
        return 0
    finally:
        if tty_settings is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, tty_settings)


if __name__ == "__main__":
    sys.exit(main())
