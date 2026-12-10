#!/usr/bin/env python3
"""Optional background sessions: reset inherited SIGINT, stop whole process group."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent.parent
LOGS = Path(os.environ.get("CAR_LOG_DIR", str(ROOT.parents[1] / "runtime/car/logs")))
action, name, *rest = sys.argv[1:]
if name not in ("hardware", "map", "nav", "explore", "record", "rviz"):
    raise SystemExit("unknown session name")
record = LOGS / ("session_" + name + ".json")
record.parent.mkdir(parents=True, exist_ok=True)


def startticks(pid):
    try:
        return Path("/proc/%d/stat" % pid).read_text().split(") ", 1)[1].split()[19]
    except FileNotFoundError:
        return None


old = json.loads(record.read_text()) if record.exists() else None
running = old and startticks(old["pid"]) == old["startticks"]
if action == "start":
    if running:
        raise SystemExit("Session already running: " + str(old))
    log = open(LOGS / ("session_" + name + ".log"), "a")

    def reset():
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    p = subprocess.Popen(
        [str(ROOT / "car"), name, *rest],
        stdin=subprocess.DEVNULL,
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        preexec_fn=reset,
    )
    data = {"pid": p.pid, "startticks": startticks(p.pid), "command": [name, *rest]}
    record.write_text(json.dumps(data))
    print(json.dumps(data))
elif action == "stop":
    if not running:
        print("Session not running")
        raise SystemExit(0)
    # The process was created by this script in its own session.
    os.killpg(old["pid"], signal.SIGINT)
    end = time.monotonic() + 5
    while startticks(old["pid"]) and time.monotonic() < end:
        time.sleep(0.1)
    if startticks(old["pid"]):
        try:
            os.killpg(old["pid"], signal.SIGTERM)
        except ProcessLookupError:
            pass
    print("Stopped " + name)
else:
    raise SystemExit(
        "session.py start|stop hardware|map|nav|explore|record|rviz [args]"
    )
