"""Exercise permission boundaries without importing ROS or opening a device."""

import threading
import time
import pytest
from car_console.control import Control

OWNER = "browser_owner_0123456789"
OTHER = "browser_other_0123456789"


@pytest.fixture
def control(tmp_path):
    c = Control(tmp_path / "resources", tmp_path / "data", demo=True)
    c.runtime.active.update(hardware=True, nav=True)
    c.runtime.pose = [0, 0, 0]
    yield c
    c.close()


def enable(c):
    c.heartbeat(OWNER)
    c.enable(OWNER, True)


def test_explicit_enable_and_single_owner(control):
    control.heartbeat(OWNER)
    with pytest.raises(ValueError):
        control.enable(OWNER, False)
    assert not control.bridge.motion_enabled
    enable(control)
    control.heartbeat(OTHER)
    with pytest.raises(RuntimeError):
        control.enable(OTHER, True)
    with pytest.raises(RuntimeError):
        control.manual("start", OTHER)
    assert control.owner == OWNER


def test_lease_loss_disables_output(control):
    enable(control)
    control.manual("start", OWNER)
    control.clients[OWNER] = time.monotonic() - 3
    deadline = time.monotonic() + 1
    while control.owner is not None and time.monotonic() < deadline:
        time.sleep(0.02)
    assert control.owner is None
    assert not control.bridge.motion_enabled
    assert not control.bridge.manual_active
    with pytest.raises(RuntimeError):
        control.manual("command", OWNER, [1, 0, 0])


def test_late_manual_arm_cannot_outlive_stop(control):
    enable(control)
    entered, release = threading.Event(), threading.Event()

    def late_arm():
        entered.set()
        release.wait(2)
        control.bridge.manual_active = True

    control.bridge.manual_begin = late_arm
    arm = threading.Thread(target=control.manual, args=("start", OWNER))
    arm.start()
    assert entered.wait(1)
    park = threading.Thread(target=control.stop)
    park.start()
    release.set()
    arm.join(2)
    park.join(2)
    assert not arm.is_alive() and not park.is_alive()
    assert control.owner is None
    assert not control.bridge.motion_enabled and not control.bridge.manual_active


def test_observer_exit_does_not_stop_external_controller(control):
    called = []
    control.bridge.stop = lambda: called.append("stop") or []
    control.runtime.close = lambda: None
    control.close()
    assert called == []


def test_route_requires_current_map_and_enable(control):
    control.heartbeat(OWNER)
    with pytest.raises(RuntimeError):
        control.start_job("route", dict(poses=[[1, 0, 0]], map="demo_room"), OWNER)
    enable(control)
    with pytest.raises(RuntimeError):
        control.start_job("navigate", dict(pose=[1, 0, 0], map="different"), OWNER)
    control.start_job(
        "route", dict(poses=[[1, 0, 0], [1, 1, 0]], map="demo_room"), OWNER
    )
    control.worker.join(3)
    assert control.job["error"] is None
    assert control.job["result"]["message"] == "航点任务已完成"
    assert control.runtime.pose == [1, 1, 0]
    assert control.owner is None and not control.bridge.motion_enabled


def test_exit_rejects_new_actions(control):
    enable(control)
    control.closing.set()
    with pytest.raises(RuntimeError):
        control.manual("start", OWNER)
    with pytest.raises(RuntimeError):
        control.enable(OWNER, True)
    with pytest.raises(RuntimeError):
        control.start_job("session", {}, OWNER)


@pytest.mark.parametrize("mode", [True, False])
def test_new_mapping_keeps_base_disabled_and_matches_odometry(
    control, monkeypatch, mode
):
    import car_console.control as module

    state = {
        name: dict(running=False, command=[])
        for name in ("hardware", "map", "nav", "record")
    }
    calls = []

    def run(command, **kwargs):
        calls.append(command)
        if command[2] == "start":
            state[command[3]]["running"] = True
        return type("Result", (), {"returncode": 0, "stdout": "started"})()

    control.demo = False
    control.bridge.get_node_names = lambda: []
    monkeypatch.setattr(module, "sessions", lambda _: state)
    monkeypatch.setattr(module.subprocess, "run", run)
    monkeypatch.setattr(module.time, "sleep", lambda _: None)
    result = control.session("start", "map", use_odometry=mode)
    assert result["message"] == "started"
    hardware = calls[0]
    assert hardware[2:] == [
        "start",
        "hardware",
        "motion_enabled:=false",
        "odom_tf:=" + str(mode).lower(),
    ]
    assert calls[1][2:] == ["start", "map", "use_odometry:=" + str(mode).lower()]
    assert not control.bridge.motion_enabled


def test_legacy_navigation_listener_cannot_execute_console_goal(control):
    enable(control)
    control.demo = False
    control.session_state = lambda: {
        "nav": dict(running=True, command=["nav", "demo_room"])
    }
    with pytest.raises(RuntimeError, match="目标监听者"):
        control.start_job("navigate", dict(pose=[1, 0, 0], map="demo_room"), OWNER)


def test_late_enable_cannot_restore_owner_or_clear_stop(control):
    control.heartbeat(OWNER)
    entered, release = threading.Event(), threading.Event()
    original = control.bridge.set_motion
    errors = []

    def delayed(enabled):
        if enabled:
            entered.set()
            assert release.wait(2)
        original(enabled)

    def enable_late():
        try:
            control.enable(OWNER, True)
        except RuntimeError as error:
            errors.append(str(error))

    control.bridge.set_motion = delayed
    arm = threading.Thread(target=enable_late)
    arm.start()
    assert entered.wait(1)
    park = threading.Thread(target=control.stop)
    park.start()
    deadline = time.monotonic() + 1
    while not control.abort.is_set() and time.monotonic() < deadline:
        time.sleep(.005)
    assert control.abort.is_set()
    release.set()
    arm.join(2)
    park.join(2)
    assert not arm.is_alive() and not park.is_alive()
    assert errors
    assert control.owner is None and control.abort.is_set()
    assert not control.bridge.motion_enabled
    with pytest.raises(RuntimeError):
        control.manual("start", OWNER)


def test_pending_stop_rejects_enable_until_explicit_fresh_request(control):
    enable(control)
    entered, release = threading.Event(), threading.Event()
    original = control.bridge.stop

    def delayed_stop():
        entered.set()
        assert release.wait(2)
        return original()

    control.bridge.stop = delayed_stop
    park = threading.Thread(target=control.stop)
    park.start()
    assert entered.wait(1)
    with pytest.raises(RuntimeError, match="正在停车"):
        control.enable(OWNER, True)
    release.set()
    park.join(2)
    assert not park.is_alive()
    assert control.owner is None and control.abort.is_set()
    control.bridge.stop = original
    enable(control)
    assert control.owner == OWNER and control.bridge.motion_enabled


def test_stop_error_still_revokes_owner_and_latches_abort(control):
    enable(control)
    original = control.bridge.stop

    def failed_stop():
        raise RuntimeError("simulated stop transport failure")

    control.bridge.stop = failed_stop
    try:
        with pytest.raises(RuntimeError, match="transport failure"):
            control.stop()
        assert control.owner is None and control.abort.is_set()
        assert control.stops_pending == 0
        with pytest.raises(RuntimeError):
            control.manual("start", OWNER)
    finally:
        control.bridge.stop = original
        original()
