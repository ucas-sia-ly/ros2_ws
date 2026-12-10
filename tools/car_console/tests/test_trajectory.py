"""No ROS runtime: marker snapshots must replace corrected historical poses."""

import math
from types import SimpleNamespace as NS
import pytest
from car_console.trajectory import optimized_segments


def marker(
    identity=0,
    points=((0, 0), (1, 0)),
    *,
    action=0,
    typ=4,
    frame="map",
    ns="Trajectory 0",
    shift=(0, 0),
    angle=0,
):
    return NS(
        ns=ns,
        id=identity,
        action=action,
        type=typ,
        header=NS(frame_id=frame),
        pose=NS(
            position=NS(x=shift[0], y=shift[1], z=0),
            orientation=NS(x=0, y=0, z=math.sin(angle / 2), w=math.cos(angle / 2)),
        ),
        points=[NS(x=x, y=y, z=0) for x, y in points],
    )


def test_optimization_replaces_old_points_and_preserves_disconnected_segments():
    before = optimized_segments([marker(), marker(1, ((9, 9), (10, 9)))])
    after = optimized_segments([marker(points=((2, 3), (3, 3)))])
    assert len(before) == 2
    assert after == [dict(key="Trajectory 0/0", points=[[2, 3], [3, 3]])]
    assert (
        optimized_segments([]) == []
    )  # Empty/new trajectory has no old browser trail.


def test_marker_identity_actions_type_and_frame_are_respected():
    graph = optimized_segments(
        [
            marker(),
            marker(1),
            marker(action=2),
            marker(2, typ=8),
            marker(3, frame="odom"),
        ]
    )
    assert [row["key"] for row in graph] == ["Trajectory 0/1"]
    graph = optimized_segments(
        [marker(), marker(action=3), marker(2, ns="Trajectory 1")]
    )
    assert [row["key"] for row in graph] == ["Trajectory 1/2"]


def test_marker_pose_is_applied_before_xy_projection():
    graph = optimized_segments([marker(shift=(10, 20), angle=math.pi / 2)])
    assert graph[0]["points"][0] == pytest.approx([10, 20])
    assert graph[0]["points"][1] == pytest.approx([10, 21])


def test_invalid_points_do_not_join_across_a_gap():
    assert (
        optimized_segments([marker(points=((0, 0), (float("nan"), 0), (2, 0)))]) == []
    )
