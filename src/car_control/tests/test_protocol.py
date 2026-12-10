"""Wire compatibility and stream corruption checks, independent of ROS/hardware."""

import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from car_control.protocol import request, velocity, Parser, decode_velocity_feedback


class ProtocolTests(unittest.TestCase):
    def test_known_original_requests(self):
        for code, last in (
            (0xF1, 0xD7),
            (0xF3, 0x46),
            (0x21, 0x8F),
            (0x11, 0xA2),
            (7, 0xE4),
        ):
            self.assertEqual(request(code), bytes([0x5A, 6, 1, code, 0, last]))

    def test_signed_motion_matches_original(self):
        for values, expected in [
            ((0.0, 0.0, 0.0), "5a0c010100000000000000c5"),
            ((0.035, -0.03, 0.07), "5a0c01010023ffe20046009c"),
            ((-0.04, 0.03, -0.08), "5a0c0101ffd8001effb0005b"),
        ]:
            self.assertEqual(velocity(*values), bytes.fromhex(expected))

    def test_actual_feedback_layout_and_corruption(self):
        frame = bytes.fromhex("5a 0e 01 12 2b 36 d4 ca 00 00 5a 9a 00 0c")
        decoded = decode_velocity_feedback(frame)
        self.assertEqual(decoded["raw_fields"], [11062, -11062, 0, 23194])
        self.assertEqual(decoded["decoded_velocity"], [11.062, -11.062, 23.194])
        for bad in (frame[:-1], bytes([0]) + frame[1:], frame[:-1] + b"\x00"):
            with self.assertRaises(ValueError):
                decode_velocity_feedback(bad)

    def test_fragment_and_corruption_resync(self):
        p = Parser()
        good = request(0x11)
        bad = bytearray(good)
        bad[-1] ^= 1
        self.assertEqual(p.feed(b"noise" + bytes(bad) + good[:3]), [])
        self.assertEqual(p.feed(good[3:] + good), [good, good])
        self.assertEqual(p.bad_crc, 1)


if __name__ == "__main__":
    unittest.main()
