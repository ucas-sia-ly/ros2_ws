"""Bingda serial protocol derived from the original Apache-2.0 base_control.
Original copyright 2019 Wechange Tech., FuZhi Liu. No ROS dependency.
"""

import struct


def crc(data):
    value = 0
    for b in data:
        x = 0
        b ^= value
        for _ in range(8):
            if (x ^ b) & 1:
                x = ((x ^ 0x18) >> 1) | 0x80
            else:
                x >>= 1
            b >>= 1
        value = x
    return value


def request(code):
    data = bytes([0x5A, 6, 1, code, 0])
    return data + bytes([crc(data)])


def velocity(x, y, w):
    """将 m/s 和 rad/s 转换为控制板使用的千分之一单位。"""
    values = [max(-32768, min(32767, int(v * 1000))) for v in (x, y, w)]
    data = bytes([0x5A, 12, 1, 1]) + struct.pack(">hhh", *values) + b"\x00"
    return data + bytes([crc(data)])


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = 0

    def feed(self, data):
        """从任意分片字节流提取完整帧，并在 CRC 错误后重新同步。"""
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 2:
            if self.buffer[0] != 0x5A or not 6 <= self.buffer[1] <= 128:
                del self.buffer[0]
                continue
            n = self.buffer[1]
            if len(self.buffer) < n:
                break
            frame = bytes(self.buffer[:n])
            if crc(frame[:-1]) != frame[-1]:
                self.bad_crc += 1
                del self.buffer[0]
                continue
            del self.buffer[:n]
            frames.append(frame)
        return frames


def decode_velocity_feedback(frame):
    """Legacy 0x12 layout; decoded values are board reports, not ground truth."""
    if (
        len(frame) != 14
        or frame[:4] != bytes([0x5A, 14, 1, 0x12])
        or crc(frame[:-1]) != frame[-1]
    ):
        raise ValueError("invalid velocity feedback frame")
    vx, vy, yaw, wz = struct.unpack(">hhhh", frame[4:12])
    return {
        "raw_hex": frame.hex(" "),
        "raw_fields": [vx, vy, yaw, wz],
        "decoded_velocity": [vx / 1000.0, vy / 1000.0, wz / 1000.0],
        "yaw_radians": yaw / 100.0 * 3.141592653589793 / 180.0,
        "encoding": "legacy_0x12_be_i16",
        "crc_valid": True,
    }
