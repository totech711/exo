import contextlib
import csv
import importlib.util
import io
from pathlib import Path
import unittest
from unittest.mock import patch
from test_flex_capture import Port

spec = importlib.util.spec_from_file_location(
    "human", Path(__file__).resolve().parents[1] / "scripts/calibrate-hand.py")
human = importlib.util.module_from_spec(spec)
spec.loader.exec_module(human)


class Hand(Port):
    def __init__(self, output, finger=2):
        super().__init__("hand")
        self.output = output
        self.finger = finger
        self.state = "move"
        self.point = 0

    def write(self, data):
        self.commands.append(data)
        if data == b"?\r":
            response = f"READY,human-cal,finger={self.finger},step_us=50,points=2\n"
        elif data == b"begin\r":
            response = "BEGIN,human-cal\n"
        elif data == b"\r":
            if self.state == "move":
                response = f"POSE,{self.point},2,{2100 - self.point * 50},closing\n"
                self.state = "match"
            elif self.state == "match":
                response = f"CAPTURE,{self.point},2,{2100 - self.point * 50},closing\n"
                self.state = "save"
            else:
                raise AssertionError("Moved before CSV saved")
        elif data == f"saved {self.point}\r".encode():
            assert self.state == "save"
            assert len(list(csv.DictReader(io.StringIO(self.output.getvalue())))) == self.point + 1
            response = f"SAVED,{self.point}\n"
            self.point += 1
            self.state = "move"
            if self.point == 2:
                response += "DONE,human-cal\n"
        else:
            raise AssertionError(data)
        self.buffer.extend(response.encode())


class HumanTests(unittest.TestCase):
    def args(self):
        return human.parse_args(["--hand-port", "COM3", "--flex-port", "COM4", "--finger", "2", "--output", "test.csv"])

    def setup_capture(self):
        output = io.StringIO()
        writer = csv.DictWriter(output, fieldnames=human.FIELDS)
        writer.writeheader()
        return output, writer, Hand(output), Port("flex")

    def test_each_enter_has_one_action_and_save_precedes_next_move(self):
        output, writer, hand, flex = self.setup_capture()
        requests = []

        def enter(prompt):
            requests.append(prompt)
            if len(requests) % 2 == 0:
                self.assertEqual(hand.state, "match")
                self.assertEqual(len(flex.commands), 1 + 3 * hand.point)
            else:
                self.assertEqual(hand.state, "move")
            return ""

        with patch("builtins.input", side_effect=enter), contextlib.redirect_stdout(io.StringIO()):
            human.record_matches(hand, flex, self.args(), writer, output)
        rows = list(csv.DictReader(io.StringIO(output.getvalue())))
        self.assertEqual(len(requests), 4)
        self.assertEqual([r["pulse_us"] for r in rows], ["2100", "2050"])
        self.assertTrue(all(r["method"] == "human_match" and r["sample_count"] == "48" for r in rows))
        self.assertEqual(hand.commands, [b"?\r", b"begin\r", b"\r", b"\r", b"saved 0\r", b"\r", b"\r", b"saved 1\r"])

    def test_quit_while_matching_does_not_capture_or_advance(self):
        output, writer, hand, flex = self.setup_capture()
        with patch("builtins.input", side_effect=["", "q"]), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt):
                human.record_matches(hand, flex, self.args(), writer, output)
        self.assertEqual(hand.state, "match")
        self.assertEqual(len(flex.commands), 1)
        self.assertEqual(list(csv.DictReader(io.StringIO(output.getvalue()))), [])

    def test_wrong_robot_finger_prevents_motion(self):
        output, writer, _, flex = self.setup_capture()
        hand = Hand(output, finger=1)
        with self.assertRaisesRegex(RuntimeError, "Robot firmware selects finger 1"):
            human.record_matches(hand, flex, self.args(), writer, output)
        self.assertEqual(hand.commands, [b"?\r"])

    def test_wrong_firmware_and_swapped_ports_are_identified(self):
        for response, message in [
            ("READY,hand-cal\n", "automatic hand-cal"),
            ("Arm inverse kinematics (servos 6 base)\n", "ik firmware"),
            ("RAW,0,2,2000,2000,2000,2000,16\n", "COM ports are swapped"),
        ]:
            port = Port("hand")
            port.buffer.extend(response.encode())
            with self.assertRaisesRegex(RuntimeError, message):
                human.hand_response(port, lambda _: False, "handshake")


if __name__ == "__main__":
    unittest.main()
