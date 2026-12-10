"""External controller velocity input, independent of ROS and serial devices.

The master uses the ROS 1 serial bridge's 12-byte Bingda 0x01 frame.  Wire
axis remapping belongs here; downstream commands always use ROS x/y/yaw.
"""

import math
import struct
from .protocol import crc

COMMAND_HEADER = b"\x5a\x0c\x01\x01"
COMMAND_SIZE = 12


class MasterParser:
    def __init__(self, accept_crc_ff=False):
        self.accept_crc_ff = accept_crc_ff
        self.buffer = bytearray()
        self.bad_crc = 0
        self.accepted = 0

    def feed(self, data):
        self.buffer.extend(data)
        commands = []
        while len(self.buffer) >= len(COMMAND_HEADER):
            # Fixed command size prevents a garbage length byte holding a
            # later valid command indefinitely. Other controller frames are
            # not movement commands and never renew the lease.
            if self.buffer[: len(COMMAND_HEADER)] != COMMAND_HEADER:
                del self.buffer[0]
                continue
            if len(self.buffer) < COMMAND_SIZE:
                break
            frame = bytes(self.buffer[:COMMAND_SIZE])
            if crc(frame[:-1]) != frame[-1] and not (
                self.accept_crc_ff and frame[-1] == 0xFF
            ):
                self.bad_crc += 1
                del self.buffer[0]
                continue
            del self.buffer[:COMMAND_SIZE]
            self.accepted += 1
            raw_velocity = struct.unpack(">hhh", frame[4:10])
            commands.append(tuple(v / 1000.0 for v in raw_velocity))
        return commands


def canonical_command(
    command,
    *,
    invert_angular_z=False,
    z_as_lateral=True,
    invert_lateral_from_z=True,
    cmd_deadband=0.0,
):
    """Match ROS 1's input mapping, then apply deadband in canonical axes."""
    if not math.isfinite(cmd_deadband) or cmd_deadband < 0:
        raise ValueError("cmd_deadband must be finite and nonnegative")
    vx, vy, wz = command
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        raise ValueError("master command must be finite")
    if invert_angular_z:
        wz = -wz
    if z_as_lateral:
        vy, wz = (-wz if invert_lateral_from_z else wz), 0.0
    return tuple(0.0 if abs(v) < cmd_deadband else v for v in (vx, vy, wz))
