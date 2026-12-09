#!/usr/bin/env python3
"""Sweep a hand finger and record fresh flex-board ADC readings to CSV."""

import argparse
import csv
from datetime import datetime, timezone
from pathlib import Path
import sys
import time

LIMITS = {1: (1100, 2400), 2: (2100, 600), 3: (2100, 600),
          4: (2100, 600), 5: (2100, 600)}
FIELDS = ["time_utc", "finger_id", "sensor_id", "direction", "pulse_us",
          "adc_mean", "adc_min", "adc_max", "adc_last", "sample_count",
          "first_sequence", "last_sequence", "settle_s"]


def sweep_points(start, end, step):
    if step <= 0:
        raise ValueError("step must be positive")
    direction = 1 if end >= start else -1
    points = list(range(start, end, direction * step))
    return points + [end]


def read_matching(port, predicate, timeout=5.0, context="Serial response"):
    deadline = time.monotonic() + timeout
    pending = bytearray()
    recent = []
    while time.monotonic() < deadline:
        chunk = port.read(1)
        if not chunk:
            continue
        if chunk == b"\n":
            line = pending.decode("ascii", errors="replace").strip()
            pending.clear()
            if line:
                recent.append(line[:160])
                recent = recent[-3:]
            if line.startswith("ERROR,") or "rejected:" in line:
                raise RuntimeError(line)
            if predicate(line):
                return line
        else:
            pending.extend(chunk)
            if len(pending) > 512:
                raise RuntimeError("Invalid serial data; check firmware and baud rate")
    if pending:
        recent.append(pending.decode("ascii", errors="replace")[:160])
    received = repr(recent) if recent else "no serial data"
    raise TimeoutError(f"{context}: no expected response; received {received}. "
                       "Check board, serial port, firmware and Continue/F5")


def fresh_sample(port, sensor_id):
    port.write(b"s")
    port.flush()
    line = read_matching(port, lambda text: text.startswith("SAMPLE,"),
                         context=f"Flex board ({getattr(port, 'port', 'flex UART')}), fresh ADC sample")
    parts = line.split(",")
    if len(parts) != 8:
        raise RuntimeError(f"Malformed sample: {line}")
    sequence, sensor, raw, mean, minimum, maximum, count = map(int, parts[1:])
    if sensor != sensor_id:
        raise RuntimeError(f"Flex board labels this sensor {sensor}; expected {sensor_id}. "
                           "Set FLEX_SENSOR_ID in flexsensor/Makefile and rebuild.")
    if not (0 <= minimum <= raw <= maximum <= 4095 and
            minimum <= mean <= maximum and 1 <= count <= 256):
        raise RuntimeError(f"Invalid 12-bit ADC sample (check right alignment): {line}")
    return sequence, raw, mean, minimum, maximum, count


def move_hand(port, finger, pulse):
    port.write(f"{finger} {pulse}\r".encode("ascii"))
    port.flush()
    line = read_matching(port, lambda text: text.startswith("SET,"))
    expected = (pulse * 9 + 2) // 4
    if line != f"SET,finger={finger},pulse_us={pulse},compare={expected}":
        raise RuntimeError(f"Unexpected movement acknowledgement: {line}")


def record_sweep(hand, flex, args, writer, output):
    hand.reset_input_buffer()
    flex.reset_input_buffer()
    hand.write(b"?\r")
    hand.flush()
    read_matching(hand, lambda text: text == "READY,hand-cal")
    last_sequence = fresh_sample(flex, args.finger)[0]

    points = sweep_points(args.start_us, args.end_us, args.step_us)
    routes = [("closing", points)]
    if args.direction == "both":
        routes.append(("opening", list(reversed(points))))
    for direction, route in routes:
        for pulse in route:
            move_hand(hand, args.finger, pulse)
            time.sleep(args.settle_s)
            samples = []
            for _ in range(args.repeats):
                sample = fresh_sample(flex, args.finger)
                if sample[0] <= last_sequence:
                    raise RuntimeError("Flex board reset or repeated sample sequence")
                last_sequence = sample[0]
                samples.append(sample)
            count = sum(sample[5] for sample in samples)
            mean = sum(sample[2] * sample[5] for sample in samples) / count
            row = dict(zip(FIELDS, [
                datetime.now(timezone.utc).isoformat(), args.finger, args.finger,
                direction, pulse, f"{mean:.2f}", min(s[3] for s in samples),
                max(s[4] for s in samples), samples[-1][1], count,
                samples[0][0], samples[-1][0], args.settle_s,
            ]))
            writer.writerow(row)
            output.flush()
            print(f"{direction:7s} finger {args.finger}: {pulse:4d} us -> "
                  f"ADC {mean:.2f} [{row['adc_min']}..{row['adc_max']}]", flush=True)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand-port", required=True, help="Hand board COM port or /dev/cu.*")
    parser.add_argument("--flex-port", required=True, help="Flex board COM port or /dev/cu.*")
    parser.add_argument("--finger", required=True, type=int, choices=range(1, 6))
    parser.add_argument("--output", type=Path, required=True, help="New CSV file; never overwritten")
    parser.add_argument("--step-us", type=int, default=25)
    parser.add_argument("--settle-s", type=float, default=1.0)
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--direction", choices=["closing", "both"], default="both")
    parser.add_argument("--start-us", type=int, help="Open end of sweep; default calibrated open pulse")
    parser.add_argument("--end-us", type=int, help="Closed end of sweep; default calibrated closed pulse")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args(argv)
    opened, closed = LIMITS[args.finger]
    if args.start_us is None:
        args.start_us = opened
    if args.end_us is None:
        args.end_us = closed
    if args.hand_port.casefold() == args.flex_port.casefold():
        parser.error("hand and flex must use different serial ports")
    if not (1 <= args.step_us <= 100 and 0.1 <= args.settle_s <= 60 and 1 <= args.repeats <= 100):
        parser.error("use step-us 1..100, settle-s 0.1..60, repeats 1..100")
    if not all(min(opened, closed) <= value <= max(opened, closed)
               for value in [args.start_us, args.end_us]):
        parser.error("sweep endpoints exceed this finger's calibrated pulse limits")
    if (args.end_us - args.start_us) * (closed - opened) <= 0:
        parser.error("start-us must be more open than end-us")
    if args.baud <= 0:
        parser.error("baud must be positive")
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
                record_sweep(hand, flex, args, writer, output)
        print(f"Saved {args.output}. Finger is holding its last commanded position.")
    except (OSError, ValueError, RuntimeError, serial.SerialException) as error:
        sys.exit(f"Stopped: {error}. Existing CSV rows are retained; no further motion commanded.")
    except KeyboardInterrupt:
        sys.exit("Stopped. Existing CSV rows are retained; finger holds its last commanded position.")


if __name__ == "__main__":
    main()
