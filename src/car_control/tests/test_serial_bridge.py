"""Master framing/remapping and fake serial watchdog; no real serial device."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch
from car_control.protocol import velocity, request
from car_control.master_protocol import MasterParser, canonical_command


class MasterProtocolTest(unittest.TestCase):
    def test_split_noise_corrupt_and_recovery(self):
        parser = MasterParser()
        good = velocity(0.1, -0.2, 0.3)
        bad = bytearray(good)
        bad[-1] ^= 1
        self.assertEqual(parser.feed(b"garbage\x5a\x7f" + good[:5]), [])
        self.assertEqual(parser.feed(good[5:] + bytes(bad) + good),
                         [(0.1, -0.2, 0.3), (0.1, -0.2, 0.3)])
        self.assertEqual(parser.bad_crc, 1)

    def test_other_frames_and_wrong_device_are_not_commands(self):
        parser = MasterParser()
        wrong = bytearray(velocity(0.1, 0, 0))
        wrong[2] = 2
        from car_control.protocol import crc
        wrong[-1] = crc(wrong[:-1])
        self.assertEqual(parser.feed(request(0x11) + wrong), [])

    def test_crc_ff_requires_explicit_compatibility(self):
        frame = velocity(0.123, 0.234, 0.345)
        self.assertNotEqual(frame[-1], 0xFF)
        frame = frame[:-1] + b"\xff"
        self.assertEqual(MasterParser().feed(frame), [])
        self.assertEqual(MasterParser(True).feed(frame), [(0.123, 0.234, 0.345)])

    def test_ros1_mapping_and_deadband(self):
        self.assertEqual(canonical_command((0.1, 0.2, 0.3)), (0.1, -0.3, 0))
        self.assertEqual(canonical_command((0.1, 0.2, 0.3), z_as_lateral=False,
                                          invert_angular_z=True), (0.1, 0.2, -0.3))
        self.assertEqual(canonical_command((0.01, 0, 0.02), cmd_deadband=0.03), (0, 0, 0))
        with self.assertRaises(ValueError):
            canonical_command((0, 0, 0), cmd_deadband=float("nan"))


class FakeSerial:
    def __init__(self):
        self.data = b""
        self.resets = 0

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, size):
        value, self.data = self.data[:size], self.data[size:]
        return value

    def reset_input_buffer(self):
        self.data = b""
        self.resets += 1


class SerialWatchdogTest(unittest.TestCase):
    def test_valid_frames_renew_but_stale_corrupt_and_backlog_do_not(self):
        # ROS is needed only for the message class; the driver constructor is
        # never called and no serial port or DDS graph is opened.
        from car_control.serial_bridge import SerialBridge
        output, leases = [], []
        fake = SimpleNamespace(
            ser=FakeSerial(), parser=MasterParser(), mapping={}, timeout=0.25,
            last_input=None, publish_command=output.append,
            lease=SimpleNamespace(publish=leases.append),
            get_logger=lambda: SimpleNamespace(warn=lambda _: None),
        )
        with patch("car_control.serial_bridge.time.monotonic", return_value=10.0):
            fake.ser.data = velocity(0.1, 0, 0.2)
            SerialBridge.tick(fake)
        self.assertEqual(output[-1], (0.1, -0.2, 0))
        self.assertEqual([message.data for message in leases], ["serial"])
        with patch("car_control.serial_bridge.time.monotonic", return_value=10.3):
            fake.ser.data = b"\x5a\x0c\x01\x01" + b"\x00" * 8
            SerialBridge.tick(fake)
        self.assertEqual(output[-1], (0, 0, 0))
        self.assertEqual(len(leases), 1)
        with patch("car_control.serial_bridge.time.monotonic", return_value=10.4):
            fake.ser.data = velocity(0.1, 0, 0) * 400
            SerialBridge.tick(fake)
        self.assertEqual(fake.ser.resets, 1)
        self.assertIsNone(fake.last_input)
        self.assertEqual(len(leases), 1)


if __name__ == "__main__":
    unittest.main()
