import contextlib
import csv
import importlib.util
import io
from pathlib import Path
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location(
    "capture", Path(__file__).resolve().parents[1] / "scripts/calibrate-flex.py")
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)


class Port:
    def __init__(self, role, sensor=2):
        self.role = role
        self.sensor = sensor
        self.buffer = bytearray()
        self.commands = []
        self.sequence = 0
        self.fail = False

    def write(self, data):
        self.commands.append(data)
        if self.role == "hand":
            if data == b"?\r":
                response = "?\r\nHand calibration: pulse widths\r\nREADY,hand-cal\r\n"
            else:
                finger, pulse = map(int, data.decode().split())
                response = f"SET,finger={finger},pulse_us={pulse},compare={(pulse * 9 + 2) // 4}\r\n"
                if self.fail:
                    response = "rejected: bad pulse\n"
        else:
            self.sequence += 1
            response = ("RAW,0,2,1000,1000,1000,1000,16\n" +
                        f"SAMPLE,{self.sequence},{self.sensor},2010,2000,1990,2010,16\r\n")
        self.buffer.extend(response.encode())

    def read(self, count):
        data = self.buffer[:count]
        del self.buffer[:count]
        return bytes(data)

    def reset_input_buffer(self):
        self.buffer.clear()

    def flush(self):
        pass


class CaptureTests(unittest.TestCase):
    def args(self, *extra):
        return capture.parse_args(["--hand-port", "COM3", "--flex-port", "COM4",
                                   "--finger", "2", "--output", "test.csv", *extra])

    def test_sweep_direction_endpoints_and_step(self):
        self.assertEqual(capture.sweep_points(2100, 2050, 30), [2100, 2070, 2050])
        self.assertEqual(capture.sweep_points(1100, 1150, 30), [1100, 1130, 1150])
        self.assertEqual(capture.sweep_points(600, 600, 25), [600])
        for finger, (opened, closed) in capture.LIMITS.items():
            points = capture.sweep_points(opened, closed, 25)
            self.assertEqual((points[0], points[-1]), (opened, closed))
            self.assertTrue(all(abs(b - a) <= 25 for a, b in zip(points, points[1:])))

    def test_two_board_capture_ignores_stream_and_records_both_directions(self):
        args = self.args("--end-us", "2050", "--step-us", "30", "--repeats", "2")
        hand, flex = Port("hand"), Port("flex")
        output = io.StringIO()
        writer = csv.DictWriter(output, fieldnames=capture.FIELDS)
        writer.writeheader()
        with patch.object(capture.time, "sleep") as sleep, contextlib.redirect_stdout(io.StringIO()):
            capture.record_sweep(hand, flex, args, writer, output)
        output.seek(0)
        rows = list(csv.DictReader(output))
        self.assertEqual([int(row["pulse_us"]) for row in rows], [2100, 2070, 2050, 2050, 2070, 2100])
        self.assertEqual([row["direction"] for row in rows], ["closing"] * 3 + ["opening"] * 3)
        self.assertTrue(all(row["adc_mean"] == "2000.00" and row["sample_count"] == "32" for row in rows))
        self.assertEqual(len(flex.commands), 13)
        self.assertEqual(sleep.call_count, 6)

    def test_sensor_mismatch_prevents_motion(self):
        hand, flex = Port("hand"), Port("flex", sensor=3)
        with self.assertRaisesRegex(RuntimeError, "expected 2"):
            capture.record_sweep(hand, flex, self.args(), None, None)
        self.assertEqual(hand.commands, [b"?\r"])

    def test_invalid_settings(self):
        for extra in [("--step-us", "0"), ("--step-us", "101"), ("--settle-s", "nan"),
                      ("--start-us", "500"), ("--end-us", "2200"),
                      ("--start-us", "600", "--end-us", "2100"),
                      ("--hand-port", "com4")]:
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.args(*extra)

    def test_wrong_ack_and_firmware_error(self):
        hand = Port("hand")
        hand.fail = True
        with self.assertRaisesRegex(RuntimeError, "rejected"):
            capture.move_hand(hand, 2, 1500)
        hand.fail = False
        hand.buffer.extend(b"SET,finger=1,pulse_us=1500,compare=3375\n")
        with self.assertRaisesRegex(RuntimeError, "Unexpected"):
            capture.move_hand(hand, 2, 1500)

    def test_no_response_times_out(self):
        with self.assertRaises(TimeoutError):
            capture.read_matching(Port("hand"), lambda _: True, timeout=0.001)

    def test_timeout_identifies_stage_and_received_output(self):
        port = Port("hand")
        port.buffer.extend(b"unexpected firmware output\n")
        with self.assertRaisesRegex(TimeoutError, "Robot COM8 handshake.*unexpected firmware output"):
            capture.read_matching(port, lambda _: False, timeout=0.001, context="Robot COM8 handshake")


if __name__ == "__main__":
    unittest.main()
