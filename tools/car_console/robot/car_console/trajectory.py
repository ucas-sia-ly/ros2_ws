"""Read Cartographer's complete, optimized MarkerArray without joining segments."""

import math


def optimized_segments(markers):
    # Cartographer republishes all graph nodes in every message. Replacing the
    # snapshot also discards markers left over from a restarted trajectory.
    segments = {}
    for marker in markers:
        key = (marker.ns, marker.id)
        if marker.action == 3:  # DELETEALL
            segments.clear()
            continue
        if marker.action == 2:  # DELETE
            segments.pop(key, None)
            continue
        if marker.action != 0:
            continue
        segments.pop(key, None)
        if marker.type != 4:  # LINE_STRIP
            continue
        if marker.header.frame_id.lstrip("/") != "map":
            continue
        p, q = marker.pose.position, marker.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(value) for value in values):
            continue
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if norm < 1e-12:
            continue
        x, y, z, w = [value / norm for value in values[3:]]
        points = []
        for point in marker.points:
            if not all(math.isfinite(value) for value in (point.x, point.y, point.z)):
                points = []
                break
            points.append(
                [
                    p.x
                    + (1 - 2 * y * y - 2 * z * z) * point.x
                    + 2 * (x * y - z * w) * point.y
                    + 2 * (x * z + y * w) * point.z,
                    p.y
                    + 2 * (x * y + z * w) * point.x
                    + (1 - 2 * x * x - 2 * z * z) * point.y
                    + 2 * (y * z - x * w) * point.z,
                ]
            )
        if len(points) > 1:
            segments[key] = points
    return [
        {"key": "%s/%s" % key, "points": points}
        for key, points in sorted(segments.items())
    ]
