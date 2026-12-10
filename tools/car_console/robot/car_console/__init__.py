"""ROS 2 car console; writable data stays outside the source tree."""

from pathlib import Path

DATA_DIR = Path(__file__).resolve().parents[3] / "runtime/car/console"
__version__ = "0.1.0"
