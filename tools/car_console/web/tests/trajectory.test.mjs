import test from "node:test";
import assert from "node:assert/strict";
import { trajectoryView } from "../src/lib/trajectory.js";

const mapping = { frame: "map", sessions: { map: { running: true } } };
test("mapping replaces browser pose history with the latest whole optimized graph", () => {
  const segments = [
    {
      key: "a",
      points: [
        [1, 2],
        [3, 4],
      ],
    },
    {
      key: "b",
      points: [
        [8, 9],
        [9, 9],
      ],
    },
  ];
  const view = trajectoryView(
    {
      ...mapping,
      slam_trajectory: { frame: "map", status: "ready", segments },
    },
    [[999, 999]],
  );
  assert.deepEqual(view.segments, segments);
  assert.equal(view.source, "cartographer");
});
test("mapping never invents a historical path while optimized graph is missing or stale", () => {
  for (const graph of [
    null,
    {
      frame: "map",
      status: "waiting",
      segments: [
        {
          points: [
            [1, 2],
            [3, 4],
          ],
        },
      ],
    },
    { frame: "odom", status: "ready", segments: [] },
  ]) {
    const view = trajectoryView({ ...mapping, slam_trajectory: graph }, [
      [0, 0],
      [1, 0],
    ]);
    assert.equal(view.status, "waiting");
    assert.deepEqual(view.segments, []);
  }
});
test("a map correction transforms the whole odometry history together", () => {
  const history = [
    [0, 0],
    [1, 0],
    [0, 0],
  ];
  const view = trajectoryView(
    { frame: "map", map_to_odom: [2, 3, Math.PI / 2] },
    history,
  );
  assert.equal(view.source, "odometry");
  assert.deepEqual(view.segments[0].points, [
    [2, 3],
    [2, 4],
    [2, 3],
  ]);
  assert.deepEqual(history, [
    [0, 0],
    [1, 0],
    [0, 0],
  ]);
});
test("no transform means no odometry overlay in map coordinates", () => {
  assert.deepEqual(
    trajectoryView({ frame: "map" }, [
      [0, 0],
      [1, 0],
    ]).segments,
    [],
  );
});
