"""Exercise autonomous job ownership with an isolated, device-free adapter."""

import threading
import time
import pytest
from car_console.control import Control

OWNER = "exploration_browser_0123456789"
OTHER = "different_browser_0123456789"


@pytest.fixture
def control(tmp_path):
    c = Control(tmp_path / "robot", tmp_path / "data", demo=True)
    c.runtime.active.update(hardware=True, explore=True)
    c.runtime.pose = [0, 0, 0]
    yield c
    c.close()


def enable(c):
    c.heartbeat(OWNER)
    c.enable(OWNER, True)


def test_exploration_requires_explicit_owner(control):
    with pytest.raises(RuntimeError, match="租约"):
        control.exploration("start", OWNER)
    enable(control)
    with pytest.raises(RuntimeError, match="租约"):
        control.exploration("start", OTHER)
    control.exploration("start", OWNER)
    assert control.bridge.exploration_active
    with pytest.raises(RuntimeError, match="遥控"):
        control.manual("start", OWNER)
    with pytest.raises(RuntimeError, match="暂停探索"):
        control.start_job("save", dict(name="room"), OWNER)


def test_exploration_job_keeps_browser_lease_until_pause(control):
    enable(control)
    control.start_job("exploration", dict(action="start"), OWNER)
    control.worker.join(2)
    assert control.job["error"] is None
    assert control.owner == OWNER and control.bridge.exploration_active
    control.exploration("pause", OWNER)
    assert control.owner is None
    assert not control.bridge.motion_enabled and not control.bridge.exploration_active
    assert control.session_state()["explore"]["running"]
    with pytest.raises(RuntimeError, match="租约"):
        control.exploration("start", OWNER)


def test_exploration_browser_loss_stops_without_auto_resume(control):
    enable(control)
    control.exploration("start", OWNER)
    control.clients[OWNER] = time.monotonic() - 3
    deadline = time.monotonic() + 1
    while control.owner is not None and time.monotonic() < deadline:
        time.sleep(0.01)
    assert control.owner is None
    assert not control.bridge.exploration_active and not control.bridge.motion_enabled
    control.heartbeat(OWNER)
    with pytest.raises(RuntimeError, match="租约"):
        control.exploration("start", OWNER)


def test_late_exploration_start_cannot_outlive_stop(control):
    enable(control)
    entered, release = threading.Event(), threading.Event()
    original = control.bridge.exploration

    def delayed(action):
        if action == "start":
            entered.set()
            release.wait(2)
        return original(action)

    control.bridge.exploration = delayed
    errors = []

    def start():
        try:
            control.exploration("start", OWNER)
        except RuntimeError as error:
            errors.append(str(error))

    a = threading.Thread(target=start)
    a.start()
    assert entered.wait(1)
    b = threading.Thread(target=control.stop)
    b.start()
    release.set()
    a.join(2)
    b.join(2)
    assert not a.is_alive() and not b.is_alive()
    assert errors
    assert not control.bridge.exploration_active and not control.bridge.motion_enabled
    assert control.owner is None


def test_exploration_session_is_exclusive_with_saved_map_navigation(control):
    with pytest.raises(RuntimeError, match="结束建图"):
        control.session("start", "nav", "demo_room")
    with pytest.raises(RuntimeError, match="已有建图"):
        control.session("start", "map")
    control.session("stop", "explore")
    control.session("start", "map")
    with pytest.raises(RuntimeError, match="已有建图"):
        control.session("start", "explore")


def test_ready_is_available_before_browser_motion_lease(control):
    state = control.bridge.snapshot()
    assert state["exploration_ready"]
    assert not control.owner and not control.bridge.motion_enabled
    assert not control.bridge.exploration_active
    with pytest.raises(RuntimeError, match="租约"):
        control.exploration("start", OWNER)


def test_demo_uses_supervisor_state_and_upstream_phase(control):
    enable(control)
    control.exploration("start", OWNER)
    state = control.bridge.snapshot()["exploration"]
    assert state["state"] == "starting"
    assert state["backend_state"] == "planning"
    assert state["frontier_count"] == 4
    control.bridge.exploration_started -= 1.0
    state = control.bridge.snapshot()["exploration"]
    assert state["state"] == "running" and state["running"]
    assert state["backend_state"] == "navigating"
    control.exploration("pause", OWNER)
    state = control.bridge.snapshot()["exploration"]
    assert state["state"] == "paused" and not state["running"]
