import struct
import zlib
import pytest
from car_console.storage import pgm, grid_png, MapStore, finite_pose
from console.transport import validate_profile, DEFAULT_PROFILE


def test_pgm_first_pixel_may_be_whitespace(tmp_path):
    p = tmp_path / "map.pgm"
    p.write_bytes(b"P5\n# map\n2 2\n255\n" + bytes([10, 32, 205, 254]))
    assert pgm(p) == (2, 2, bytes([10, 32, 205, 254]))


def test_grid_origin_is_bottom_left():
    png = grid_png(2, 2, [0, 100, -1, 0])
    offset, compressed = 8, b""
    while offset < len(png):
        size = struct.unpack(">I", png[offset : offset + 4])[0]
        if png[offset + 4 : offset + 8] == b"IDAT":
            compressed += png[offset + 8 : offset + 8 + size]
        offset += size + 12
    assert zlib.decompress(compressed) == bytes([0, 205, 250, 0, 250, 43])


def test_map_image_cannot_escape_root(tmp_path):
    maps = tmp_path / "maps"
    maps.mkdir()
    (tmp_path / "private.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
    (maps / "escape.yaml").write_text(
        "image: ../private.pgm\nresolution: 0.05\norigin: [0,0,0]\n"
    )
    store = MapStore(maps)
    with pytest.raises(ValueError):
        store.assets("escape")
    with pytest.raises(ValueError):
        store.resolve("../private")
    assert store.list() == []


@pytest.mark.parametrize(
    "value",
    [[True, 0, 0], [float("nan"), 0, 0], [0, 0, float("inf")], [0, 0], [10001, 0, 0]],
)
def test_non_finite_or_malformed_pose_rejected(value):
    with pytest.raises(ValueError):
        finite_pose(value)


@pytest.mark.parametrize(
    "change",
    [
        {"alias": "-oProxyCommand=touch bad"},
        {"workspace": "/tmp/../etc"},
        {"workspace": "/tmp/$(whoami)"},
        {"speed_scale": True},
        {"speed_scale": 1.1},
    ],
)
def test_ssh_profile_cannot_inject_options_or_shell(change):
    with pytest.raises(ValueError):
        validate_profile({**DEFAULT_PROFILE, **change})
