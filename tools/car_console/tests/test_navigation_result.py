"""Failed navigation keeps evidence and cannot become success near a goal."""

import json
import pytest
from car_console.control import Control, navigation_summary, navigation_failure

OWNER = "failure_test_browser_012345"


def failed_record():
    return dict(
        result="STOPPED",
        error="Nav2 ABORTED (6): controller_server: Failed to make progress",
        remaining_distance=0.098168678,
        remaining_yaw_error=1.302756843,
        nav2_errors=[dict(node="controller_server", message="Failed to make progress")],
        samples=[dict(raw=True)],
        plan=[[0, 0], [1, 1]],
    )


def test_progress_explanation_keeps_exact_evidence():
    record = failed_record()
    result = navigation_summary(record)
    assert result["remaining_distance"] == record["remaining_distance"]
    assert result["remaining_yaw_error"] == record["remaining_yaw_error"]
    assert result["nav2_errors"] == record["nav2_errors"]
    assert "samples" not in result and "plan" not in result
    message = navigation_failure(result)
    assert "未取得足够位置进展" in message and "当前任务未成功" in message
    assert "0.098 米" in message and "74.6°" in message


def test_unavailable_remaining_values_do_not_invent_numbers():
    result = navigation_summary(
        dict(
            result="STOPPED",
            error="cancelled",
            remaining_distance=float("nan"),
            remaining_yaw_error=float("inf"),
        )
    )
    assert (
        result["remaining_distance"] is None and result["remaining_yaw_error"] is None
    )
    assert "剩余位置" not in navigation_failure(result)
    assert "朝向差" not in navigation_failure(result)


@pytest.mark.parametrize("kind", ["navigate", "route"])
def test_aborted_worker_retains_summary_and_disables_motion(tmp_path, kind):
    control = Control(tmp_path / "resources", tmp_path / "data", demo=True)
    try:
        control.runtime.active.update(hardware=True, nav=True)
        control.runtime.pose = [0, 0, 0]
        control.heartbeat(OWNER)
        control.enable(OWNER, True)
        control.runtime.navigate = lambda *_: failed_record()
        data = (
            {"map": "demo_room", "pose": [1, 1, 0]}
            if kind == "navigate"
            else {"map": "demo_room", "poses": [[1, 1, 0], [2, 1, 0]]}
        )
        control.start_job(kind, data, OWNER)
        control.worker.join(2)
        assert not control.job["running"]
        assert "当前任务未成功" in control.job["error"]
        assert control.job["result"]["result"] == "STOPPED"
        assert (
            control.job["result"]["remaining_distance"]
            == failed_record()["remaining_distance"]
        )
        assert control.owner is None and not control.bridge.motion_enabled
        raw = (
            tmp_path
            / "data"
            / (control.job["id"] + (".json" if kind == "navigate" else "_0.json"))
        )
        assert json.loads(raw.read_text())["samples"] == [dict(raw=True)]
        if kind == "route":
            assert control.job["result"]["failed_waypoint"] == 1
            assert control.job["result"]["completed_waypoints"] == 0
    finally:
        control.close()
