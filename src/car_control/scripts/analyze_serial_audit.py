#!/usr/bin/env python3
"""Offline decode of bounded base serial audit; does not open serial devices."""
import argparse, importlib.util, json, math, struct, sys
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument("audit")
p.add_argument("--output", required=True)
a = p.parse_args()
root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(root))
from car_control.motion import load_settings, feedback_outlier_reason

settings = load_settings(root)
spec = importlib.util.spec_from_file_location(
    "wire_protocol", root / "car_control/protocol.py"
)
protocol = importlib.util.module_from_spec(spec)
spec.loader.exec_module(protocol)
parsers = {k: protocol.Parser() for k in ("rx", "tx")}
frames = []
odom = []
commands = []
for line in Path(a.audit).read_text().splitlines():
    row = json.loads(line)
    direction = row["direction"]
    for f in parsers[direction].feed(bytes.fromhex(row["hex"])):
        d = {
            "time": row["time"],
            "direction": direction,
            "raw": f.hex(" "),
            "code": f[3],
        }
        frames.append(d)
        if direction == "rx" and f[3] == 0x12 and len(f) >= 13:
            vx, vy, yaw, w = struct.unpack(">hhhh", f[4:12])
            d.update(vx=vx * 0.001, vy=vy * 0.001, yaw_deg=yaw * 0.01, wz=w * 0.001)
            odom.append(d)
        if direction == "tx" and f[3] == 1 and len(f) == 12:
            vx, vy, w = struct.unpack(">hhh", f[4:10])
            d.update(vx=vx * 0.001, vy=vy * 0.001, wz=w * 0.001)
            commands.append(d)
faults = [
    d for d in odom if feedback_outlier_reason((d["vx"], d["vy"], d["wz"]), settings)
]
result = {
    "crc_errors": {k: v.bad_crc for k, v in parsers.items()},
    "odom_frames": len(odom),
    "command_frames": len(commands),
    "nonzero_commands": sum(
        max(abs(v[k]) for k in ("vx", "vy", "wz")) > 0 for v in commands
    ),
    "max_feedback_linear": max((math.hypot(v["vx"], v["vy"]) for v in odom), default=0),
    "max_feedback_angular": max((abs(v["wz"]) for v in odom), default=0),
    "software_outlier_frames": faults,
    "physically_calibrated": False,
    "software_outlier_ratio": settings["feedback_outlier_ratio"],
    "nonzero_command_examples": [
        v for v in commands if max(abs(v[k]) for k in ("vx", "vy", "wz")) > 0
    ][:12],
    "limitation": "Serial feedback alone does not prove physical motion or identify the fault origin.",
}
if faults:
    t = faults[0]["time"]
    result["first_fault_context"] = [
        d for d in frames if t - 0.15 <= d["time"] <= t + 0.15
    ]
Path(a.output).write_text(json.dumps(result, indent=2))
print(
    json.dumps(
        {k: v for k, v in result.items() if k != "first_fault_context"}, indent=2
    )
)
