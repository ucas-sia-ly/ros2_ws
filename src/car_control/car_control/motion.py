"""Shared motion settings for the driver, command router and Nav2."""

import math
from pathlib import Path
import yaml
from .paths import project_root

GATE_SETTLE_SECONDS = 0.75
FIELDS = (
    "max_x",
    "max_y",
    "max_linear",
    "max_angular",
    "teleop_linear",
    "teleop_lateral",
    "teleop_angular",
    "key_timeout",
    "pulse_max_duration",
    "feedback_outlier_ratio",
)


def load_settings(root=None):
    root = Path(root) if root is not None else project_root()
    settings = yaml.safe_load((root / "config/motion.yaml").read_text())
    if not isinstance(settings, dict) or set(settings) != set(FIELDS):
        raise ValueError("Motion settings have missing or unknown fields")
    for key, value in settings.items():
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError("Invalid motion setting: " + key)
    if max(settings["max_x"], settings["max_y"]) > settings["max_linear"]:
        raise ValueError("Axis speed exceeds max_linear")
    # These are representation limits of the int16 wire command, not chassis limits.
    if max(settings["max_linear"], settings["max_angular"]) > 32.767:
        raise ValueError("Command exceeds int16 protocol range")
    if settings["feedback_outlier_ratio"] < 1:
        raise ValueError("feedback_outlier_ratio must be >= 1")
    for key, cap in (
        ("teleop_linear", "max_x"),
        ("teleop_lateral", "max_y"),
        ("teleop_angular", "max_angular"),
    ):
        if settings[key] > settings[cap]:
            raise ValueError(key + " exceeds " + cap)
    return settings


def clamp_command(x, y, w, settings):
    if not all(math.isfinite(v) for v in (x, y, w)):
        raise ValueError("Non-finite velocity command")
    x = max(-settings["max_x"], min(settings["max_x"], x))
    y = max(-settings["max_y"], min(settings["max_y"], y))
    scale = min(1.0, settings["max_linear"] / max(math.hypot(x, y), 1e-12))
    return (
        x * scale,
        y * scale,
        max(-settings["max_angular"], min(settings["max_angular"], w)),
    )


def nav2_overrides(settings):
    return {
        # Foxy's SimpleProgressChecker measures translation only. Allow a
        # cautious full turn, including collision slowdown, before declaring
        # no progress. Sensor/lease timeouts remain independent and immediate.
        "progress_checker.movement_time_allowance": max(
            20.0, 4.0 * math.pi / settings["max_angular"] + 10.0
        ),
        "FollowPath.min_vel_x": -settings["max_x"],
        "FollowPath.min_vel_y": -settings["max_y"],
        "FollowPath.max_vel_x": settings["max_x"],
        "FollowPath.max_vel_y": settings["max_y"],
        "FollowPath.max_speed_xy": settings["max_linear"],
        "FollowPath.max_vel_theta": settings["max_angular"],
        "FollowPath.min_speed_xy": 0.0,
        "FollowPath.min_speed_theta": 0.0,
    }


def feedback_outlier_reason(velocity, settings):
    """Broad software anomaly envelope, NOT a measured physical speed limit.

    The ratio tolerates feedback/control mismatch and manual pushing. Values
    outside it remain untrusted until the protocol/measurements are checked.
    """
    ratio = settings["feedback_outlier_ratio"]
    linear = math.hypot(velocity[0], velocity[1])
    angular = abs(velocity[2])
    if (
        linear > ratio * settings["max_linear"]
        or angular > ratio * settings["max_angular"]
    ):
        return (
            "decoded feedback outside software anomaly envelope "
            "(not calibrated hardware limits): linear=%.3f angular=%.3f; envelope=%.3f/%.3f"
            % (
                linear,
                angular,
                ratio * settings["max_linear"],
                ratio * settings["max_angular"],
            )
        )
    return None
