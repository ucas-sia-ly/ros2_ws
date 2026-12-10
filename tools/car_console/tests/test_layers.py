import math
import time
from types import SimpleNamespace
import pytest
from agent import dispatch


def test_local_costmap_is_transformed_from_odom_to_display_map():
    layer = dict(
        frame="odom",
        origin=[1, 2, 0.2],
        image=b"png",
        received=time.monotonic(),
        version=1,
    )
    bridge = SimpleNamespace(
        layers={"local_costmap": layer},
        transform=lambda target, source: ([10, 20, math.pi / 2], 0),
    )
    row = dispatch(
        SimpleNamespace(bridge=bridge), "layer", dict(name="local_costmap", frame="map")
    )
    assert row["frame"] == "map"
    assert row["origin"] == pytest.approx([8, 21, math.pi / 2 + 0.2])
    assert row["image"] == "cG5n"
    assert layer["frame"] == "odom" and layer["origin"] == [1, 2, 0.2]


def test_stale_costmap_is_not_presented_as_live():
    bridge = SimpleNamespace(
        layers={"local_costmap": dict(received=time.monotonic() - 4)}
    )
    assert (
        dispatch(SimpleNamespace(bridge=bridge), "layer", dict(name="local_costmap"))
        is None
    )
