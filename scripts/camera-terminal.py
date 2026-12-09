#!/usr/bin/env python3
"""Camera board terminal that keeps every calibration.

  python3 scripts/camera-terminal.py
  python3 scripts/camera-terminal.py --port /dev/cu.usbmodem0005912143691

Use it instead of screen for the Pixy camera board (115200 baud). What you type
goes to the board (Enter, c, p, o, b, a, s, u), except l. Ctrl+C or Ctrl+] quits.

Saving: after every calibration run that changes the calibration (c: position
and orientation, p: position only, o: orientation only), the board prints the
whole calibration in use: a "#define TRACK_CALIBRATION { ... }" line, a
"#define TRACK_ORIENT_CALIBRATION { ... }" line once the orientation is
calibrated, then "#define TRACK_CALIBRATION_END". That is saved as a new file in
calibration/arm/, named by the time, such as 2026-12-07_15-42-10.h.

Startup: the camera firmware is built with the most recent file in
calibration/arm/. Each time the board starts it prints which one ("Built-in
calibration: ..."), and waits a second before following. If a newer file has
been saved since that build, this terminal sends it then, so every restart uses
the most recent calibration without F5 (--no-auto-load turns that off). If the
terminal was not running when the board started, press l. To go back to an
older calibration, delete (or move away) the newer files.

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
DEFAULT_PORT = "/dev/cu.usbmodem0005912143691"
DEFAULT_DIR = ROOT / "calibration/arm"
DEFINE = "#define TRACK_CALIBRATION"               # the camera models (position)
ORIENT_DEFINE = "#define TRACK_ORIENT_CALIBRATION"  # the hand's roll and pitch
END = "#define TRACK_CALIBRATION_END"              # after the lines of one calibration
ORIENT_NUMBERS = 14
NUMBER = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
STARTUP = re.compile(r"Built-in calibration: (.+)")    # printed by the board at every start
QUIT_KEYS = (b"\x1d", b"\x03")  # Ctrl+], Ctrl+C
LOAD_KEYS = (b"l", b"L")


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


def calibration_files(directory):
    """The saved calibrations, by name."""
    return sorted(p for p in Path(directory).glob("*.h") if p.is_file())


def startup_file(directory):
    """The calibration the firmware is built with (as in camera/Makefile): the
    most recent, the last of the files named by the time (they sort by time);
    without any, the first file by name. None if there is none."""
    files = calibration_files(directory)
    timed = [p for p in files if p.name[:1].isdigit()]
    return timed[-1] if timed else (files[0] if files else None)


def built_in_calibration(line):
    """What the board says it started with, from its "Built-in calibration:" line
    (such as "calibration/arm/2026-12-08_03-28-17.h", or "none"); None for any other line."""
    match = STARTUP.fullmatch(line.strip())
    return match.group(1).strip() if match else None


def calibration_to_load(directory, built_in):
    """The most recent saved calibration if the board started with another one, else None."""
    newest = startup_file(directory)
    if newest is None or Path(built_in).name == newest.name:
        return None
    return newest


def save_calibration(directory, lines, now=None, what="calibration"):
    """Saves one calibration (its camera line and, if any, its orientation line)
    as a new file named by the time (never replacing a file) and returns its path."""
    kinds = [define_of(line) for line in lines]
    if DEFINE not in kinds or None in kinds or len(set(kinds)) != len(kinds):
        raise ValueError("not a complete calibration (it needs one camera line, and at most one orientation line)")
    now = now or datetime.datetime.now()
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    stem = f"{now:%Y-%m-%d_%H-%M-%S}"
    path = directory / f"{stem}.h"
    n = 2
    while path.exists():
        path = directory / f"{stem}_{n}.h"
        n += 1
    ordered = sorted(lines, key=lambda line: define_of(line) != DEFINE)    # camera line first
    text = (f"/* Camera board {what}, saved by scripts/camera-terminal.py on {now:%Y-%m-%d %H:%M:%S}.\n"
            f"   The camera board is built with the most recent file here;\n"
            f"   press l in the camera terminal to load another. */\n"
            + "".join(line.strip() + "\n" for line in ordered))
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
    """The lines saved in a file: the camera line, then the orientation line if it
    has one. Raises ValueError without a complete camera line."""
    found = {}
    for line in Path(path).read_text().splitlines():
        kind = define_of(line)
        if kind is not None and kind not in found:
            found[kind] = line.strip()
    if DEFINE not in found:
        raise ValueError(f"{Path(path).name} has no complete camera calibration line")
    return [found[DEFINE]] + ([found[ORIENT_DEFINE]] if ORIENT_DEFINE in found else [])


class Lines:
    """Collects received bytes into complete text lines."""

    def __init__(self):
        self.pending = b""

    def feed(self, data):
        self.pending += data
        *complete, self.pending = self.pending.split(b"\n")
        return [l.rstrip(b"\r").decode("utf-8", "replace") for l in complete]


class Collector:
    """Gathers the lines of one printed calibration, up to its END line."""

    def __init__(self):
        self.lines = {}

    def feed(self, line):
        """Returns the calibration's lines once its END line arrives, else None."""
        line = line.strip()
        if line == END:
            lines, self.lines = self.lines, {}
            return [lines[k] for k in (DEFINE, ORIENT_DEFINE) if k in lines] if DEFINE in lines else None
        kind = define_of(line)
        if kind == DEFINE:
            self.lines = {DEFINE: line}         # a new calibration starts with its camera line
        elif kind == ORIENT_DEFINE and DEFINE in self.lines:
            self.lines[ORIENT_DEFINE] = line
        return None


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
    rows = []
    for i, path in enumerate(files, 1):
        try:
            parts = "position and orientation" if len(read_calibration(path)) == 2 else "position only"
        except (ValueError, OSError):
            parts = "no calibration"
        rows.append(f"  {i}. {path.name}   ({parts})"
                    + ("   builds start with this one" if path == start else ""))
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
        """Returns (the answer, the keys typed after it) once Enter is typed (answer ""
        if cancelled), else (None, b"")."""
        for i, byte in enumerate(data):
            char = bytes([byte])
            if char in (b"\r", b"\n", b"\x1b"):
                answer, self.typed = ("" if char == b"\x1b" else self.typed), None
                out.write(b"\r\n")
                out.flush()
                rest = data[i + 1:]
                if char == b"\r" and rest[:1] == b"\n":
                    rest = rest[1:]                 # one Enter sent as CR LF
                return answer, rest
            if char in (b"\x7f", b"\x08"):
                if self.typed:
                    self.typed = self.typed[:-1]
                    out.write(b"\b \b")
            elif 32 <= byte < 127:
                self.typed += char.decode()
                out.write(char)
        out.flush()
        return None, b""


def load(fd, directory, answer, out):
    """Sends the calibration the answer names to the board: its camera line, then
    its orientation line if it has one."""
    if not answer.strip():
        say(out, "Not loaded.")
        return
    try:
        path = find_calibration(directory, answer)
        lines = read_calibration(path)
    except (ValueError, OSError) as error:
        say(out, f"Not loaded: {error}. Press l to see the list.")
        return
    send(fd, lines)
    say(out, f"Sent {shown(path)} to the board ({parts(lines)}).")


def send(fd, lines):
    """Sends saved lines to the board, each ended as Enter ends it."""
    os.write(fd, b"".join(line.encode() + b"\r" for line in lines))


def parts(lines):
    return "position and orientation" if len(lines) == 2 else "position only"


def auto_load(fd, directory, built_in):
    """After the board's "Built-in calibration:" line: sends the most recent saved
    calibration if it is another one. Returns a note for the user."""
    path = calibration_to_load(directory, built_in)
    if path is None:
        return ("The board started with the most recent saved calibration."
                if startup_file(directory) is not None else
                f"No saved calibration in {shown(directory)} to load.")
    try:
        lines = read_calibration(path)
    except (ValueError, OSError) as error:
        return f"The board started with {built_in}. Not loaded: {error}."
    send(fd, lines)
    return (f"The board started with {built_in}, so the most recent saved calibration was sent: "
            f"{shown(path)} ({parts(lines)}).")


def run(port, directory, stdin_fd, out, save=True, load_newest=True):
    """The terminal. Returns when a quit key is typed or stdin ends."""
    lines = Lines()
    collector = Collector()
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
                    collector = Collector()
                    say(out, f"Camera terminal on {port}. Ctrl+C or Ctrl+] quits. l = load a saved calibration."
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
                            calibration = collector.feed(line)
                            if save and calibration is not None:
                                what = ("calibration (position and orientation)" if len(calibration) == 2
                                        else "calibration (position only)")
                                try:
                                    path = save_calibration(directory, calibration, what=what)
                                    start = startup_file(directory)
                                    notes.append(f"Saved the {what} as {shown(path)}." + (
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
                            answer, data = prompt.feed(data, out)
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
    parser.add_argument("--dir", type=Path, default=DEFAULT_DIR, help="where calibrations are saved and loaded from")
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
                   load_newest=not args.no_auto_load)
    except KeyboardInterrupt:
        return 0
    finally:
        if tty_settings is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, tty_settings)


if __name__ == "__main__":
    sys.exit(main())
