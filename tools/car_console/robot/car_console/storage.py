"""Bounded file access and PNG encoding, independent of ROS."""

import json
import math
import re
import struct
import zlib
from pathlib import Path

NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")


def clean(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    return value


def finite_pose(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("需要位置 [x, y, 朝向弧度]")
    if any(
        isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v)
        for v in value
    ):
        raise ValueError("位置必须是有限数值")
    if max(abs(value[0]), abs(value[1])) > 10000:
        raise ValueError("坐标超出范围")
    return [
        float(value[0]),
        float(value[1]),
        math.atan2(math.sin(value[2]), math.cos(value[2])),
    ]


def png(width, height, pixels, channels=1):
    if (
        not 0 < width <= 4096
        or not 0 < height <= 4096
        or len(pixels) != width * height * channels
    ):
        raise ValueError("地图尺寸无效或超过 4096×4096")

    def chunk(kind, data):
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
        )

    rows = b"".join(
        b"\0" + pixels[y * width * channels : (y + 1) * width * channels]
        for y in range(height)
    )
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(
            b"IHDR",
            struct.pack(
                ">IIBBBBB", width, height, 8, 6 if channels == 4 else 0, 0, 0, 0
            ),
        )
        + chunk(b"IDAT", zlib.compress(rows, 3))
        + chunk(b"IEND", b"")
    )


def grid_png(width, height, data):
    # OccupancyGrid starts at bottom-left; PNG starts at top-left.
    pixels = bytearray(width * height)
    for row in range(height):
        for col in range(width):
            v = data[(height - row - 1) * width + col]
            pixels[row * width + col] = 205 if v < 0 else (250 if v < 50 else 43)
    return png(width, height, pixels)


def pgm(path):
    data = Path(path).read_bytes()
    offset = 0

    def token():
        nonlocal offset
        while offset < len(data):
            if data[offset : offset + 1] == b"#":
                offset = data.find(b"\n", offset)
                if offset < 0:
                    raise ValueError("PGM 注释未结束")
            elif data[offset : offset + 1].isspace():
                offset += 1
            else:
                break
        start = offset
        while offset < len(data) and not data[offset : offset + 1].isspace():
            offset += 1
        return data[start:offset]

    kind = token()
    w, h, maximum = int(token()), int(token()), int(token())
    if not 0 < w <= 4096 or not 0 < h <= 4096 or not 0 < maximum <= 255:
        raise ValueError("仅支持最大 4096×4096、8 位 PGM")
    if kind == b"P5":
        # Consume only the required separator; a pixel may itself be whitespace.
        offset += 2 if data[offset : offset + 2] == b"\r\n" else 1
        raw = data[offset : offset + w * h]
        if len(raw) != w * h:
            raise ValueError("PGM 像素不完整")
    elif kind == b"P2":
        raw = bytes(int(token()) for _ in range(w * h))
    else:
        raise ValueError("地图必须为 PGM P5/P2")
    if maximum != 255:
        raw = bytes(round(v * 255 / maximum) for v in raw)
    return w, h, raw


class MapStore:
    def __init__(self, root):
        self.root = Path(root).resolve()

    def resolve(self, name):
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ValueError("地图名称仅支持英文字母、数字、短横线和下划线")
        p = (self.root / (name + ".yaml")).resolve()
        if p.parent != self.root or not p.is_file():
            raise ValueError("地图不存在")
        return p

    def assets(self, name):
        import yaml  # Already installed with the robot's ROS package.

        p = self.resolve(name)
        meta = yaml.safe_load(p.read_text())
        image = (p.parent / meta["image"]).resolve()
        if image.parent != self.root or not image.is_file():
            raise ValueError("地图图片必须位于地图目录内")
        w, h, raw = pgm(image)
        resolution = float(meta["resolution"])
        origin = finite_pose(meta["origin"])
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError("地图分辨率无效")
        info = dict(
            name=name,
            width=w,
            height=h,
            resolution=resolution,
            origin=origin,
            state_available=p.with_suffix(".pbstream").is_file(),
            version=str(p.stat().st_mtime_ns) + "-" + str(image.stat().st_mtime_ns),
        )
        return info, png(w, h, raw)

    def list(self):
        result = []
        for p in sorted(self.root.glob("*.yaml")):
            try:
                result.append(self.assets(p.stem)[0])
            except (ValueError, OSError, KeyError, TypeError):
                continue
        return result


def tail(path, limit=18000):
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            length = f.tell()
            f.seek(max(0, length - limit))
            return f.read().decode("utf-8", errors="replace")
    except FileNotFoundError:
        return "暂无日志"


def sessions(log_dir):
    result = {}
    for name in ("hardware", "map", "nav", "explore", "record"):
        row = {"running": False, "command": []}
        try:
            saved = json.loads(
                (Path(log_dir) / ("session_" + name + ".json")).read_text()
            )
            pid = int(saved["pid"])
            if pid < 2:
                raise ValueError("Invalid PID")
            stat = Path("/proc/%d/stat" % pid).read_text().split(") ", 1)[1].split()
            row = dict(
                running=stat[0] != "Z" and stat[19] == saved["startticks"],
                command=saved["command"],
                pid=pid,
            )
        except (OSError, ValueError, KeyError, IndexError):
            pass
        result[name] = row
    return result


def costmap_png(width, height, data):
    pixels = bytearray(width * height * 4)
    for row in range(height):
        for col in range(width):
            value = data[(height - row - 1) * width + col]
            offset = (row * width + col) * 4
            if value > 0:
                weight = min(1.0, value / 100.0)
                pixels[offset : offset + 4] = bytes(
                    [
                        int(255 * weight),
                        int(190 * (1 - weight)),
                        220 if weight < 0.7 else 40,
                        int(60 + 160 * weight),
                    ]
                )
    return png(width, height, pixels, channels=4)
