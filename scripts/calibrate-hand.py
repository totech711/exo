#!/usr/bin/env python3
"""Record human flex-sensor matches to robot finger poses, using Enter to advance."""

import argparse
import csv
from datetime import datetime, timezone
import importlib.util
from pathlib import Path
import re
import sys
import time

spec = importlib.util.spec_from_file_location("flex_capture", Path(__file__).with_name("calibrate-flex.py"))
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)
FIELDS = capture.FIELDS + ["point", "method", "match_wait_s"]


def wait_for_enter(prompt):
    while True:
        answer = input(prompt).strip()
        if answer.lower() == "q":
            raise KeyboardInterrupt
        if not answer:
            return
        print("Press Enter to confirm, or type q and Enter to stop.")


def send(hand, command):
    hand.write((command + "\r").encode("ascii"))
    hand.flush()


def hand_response(hand, predicate, stage):
    def check(line):
        if line.startswith(("RAW,", "SAMPLE,", "Flex calibration:")):
            raise RuntimeError("Robot port is receiving flex sensor output; check whether the COM ports are swapped")
        if line == "READY,hand-cal" or line.startswith("Hand calibration:"):
            raise RuntimeError("Robot runs automatic hand-cal firmware. Flash root DEMO=calibration-hand for human matching")
        if line.startswith("Arm inverse kinematics"):
            raise RuntimeError("Robot runs ik firmware. Flash root DEMO=calibration-hand for human matching")
        return predicate(line)

    return capture.read_matching(hand, check,
        context=f"Robot board ({getattr(hand, 'port', 'hand UART')}), {stage}")


def read_pose(hand, kind, point, finger):
    line = hand_response(hand, lambda text: text.startswith(kind + ","), f"{kind} for point {point}")
    parts = line.split(",")
    if len(parts) != 5:
        raise RuntimeError(f"Invalid pose response: {line}")
    _, actual_point, actual_finger, pulse, direction = parts
    pulse = int(pulse)
    limits = capture.LIMITS[finger]
    if (int(actual_point) != point or int(actual_finger) != finger or
            not min(limits) <= pulse <= max(limits) or direction not in ("closing", "opening")):
        raise RuntimeError(f"Unexpected pose response: {line}")
    return pulse, direction


def record_matches(hand, flex, args, writer, output):
    hand.reset_input_buffer()
    flex.reset_input_buffer()
    print(f"Checking robot firmware on {args.hand_port} (requires DEMO=calibration-hand)...", flush=True)
    send(hand, "?")
    line = hand_response(hand, lambda text: text.startswith("READY,human-cal,"), "human calibration handshake")
    match = re.fullmatch(r"READY,human-cal,finger=(\d+),step_us=(\d+),points=(\d+)", line)
    if not match:
        raise RuntimeError(f"Invalid handshake: {line}")
    finger, step, total = map(int, match.groups())
    if finger != args.finger:
        raise RuntimeError(f"Robot firmware selects finger {finger}; expected {args.finger}. "
                           "Change HAND_CAL_FINGER in Makefile and rebuild.")
    if not 1 <= step <= 100 or not 2 <= total <= 3002:
        raise RuntimeError(f"Invalid sweep settings: {line}")
    print(f"Robot responded. Checking flex ADC on {args.flex_port} (requires DEMO=flex-cal)...", flush=True)
    last_sequence = capture.fresh_sample(flex, args.finger)[0]
    send(hand, "begin")
    hand_response(hand, lambda text: text == "BEGIN,human-cal", "begin session")
    print(f"Finger {finger}: {total} positions, {step} us steps. Sensor belongs on your human finger.")
    print("First Enter moves the robot; next Enter records your matched pose. q stops.")
    for point in range(total):
        wait_for_enter(f"[{point + 1}/{total}] Enter to move robot to the next position: ")
        send(hand, "")
        pulse, direction = read_pose(hand, "POSE", point, finger)
        start = time.monotonic()
        wait_for_enter(f"Robot holds {pulse} us ({direction}). Match your finger, then Enter to SAVE: ")
        match_wait = time.monotonic() - start
        send(hand, "")
        if read_pose(hand, "CAPTURE", point, finger) != (pulse, direction):
            raise RuntimeError("Robot pose changed before capture")
        flex.reset_input_buffer()
        print("Sampling; keep your human finger still...", flush=True)
        samples = []
        for _ in range(args.repeats):
            sample = capture.fresh_sample(flex, finger)
            if sample[0] <= last_sequence:
                raise RuntimeError("Flex board reset or repeated sample sequence")
            last_sequence = sample[0]
            samples.append(sample)
        count = sum(sample[5] for sample in samples)
        mean = sum(sample[2] * sample[5] for sample in samples) / count
        row = dict(zip(FIELDS, [
            datetime.now(timezone.utc).isoformat(), finger, finger, direction, pulse,
            f"{mean:.2f}", min(s[3] for s in samples), max(s[4] for s in samples),
            samples[-1][1], count, samples[0][0], samples[-1][0], "",
            point, "human_match", f"{match_wait:.3f}",
        ]))
        writer.writerow(row)
        output.flush()
        send(hand, f"saved {point}")
        hand_response(hand, lambda text: text == f"SAVED,{point}", f"saved point {point}")
        print(f"Saved point {point + 1}: ADC {mean:.2f} -> {pulse} us. Robot stays here until Enter.")
    hand_response(hand, lambda text: text == "DONE,human-cal", "session completion")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand-port", required=True)
    parser.add_argument("--flex-port", required=True)
    parser.add_argument("--finger", required=True, type=int, choices=range(1, 6))
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args(argv)
    if args.hand_port.casefold() == args.flex_port.casefold():
        parser.error("hand and flex must use different serial ports")
    if not 1 <= args.repeats <= 100 or args.baud <= 0:
        parser.error("repeats must be 1..100 and baud must be positive")
    return args


def main():
    args = parse_args()
    try:
        import serial
    except ImportError:
        sys.exit("Install the serial dependency: python -m pip install pyserial")
    try:
        with args.output.open("x", newline="") as output:
            writer = csv.DictWriter(output, fieldnames=FIELDS)
            writer.writeheader()
            output.flush()
            with serial.Serial(args.hand_port, args.baud, timeout=0.1, write_timeout=2) as hand, \
                    serial.Serial(args.flex_port, args.baud, timeout=0.1, write_timeout=2) as flex:
                time.sleep(2)
                record_matches(hand, flex, args, writer, output)
        print(f"Saved {args.output}. Robot holds its last position.")
    except (OSError, ValueError, RuntimeError, serial.SerialException) as error:
        sys.exit(f"Stopped: {error}. Completed CSV rows remain saved; no further movement commanded.")
    except (KeyboardInterrupt, EOFError):
        sys.exit("Stopped. Completed CSV rows remain saved; robot holds its last position.")


if __name__ == "__main__":
    main()
