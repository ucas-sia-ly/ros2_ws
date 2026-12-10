import test from "node:test";
import assert from "node:assert/strict";
import { explorationMoving, explorationLabel } from "../src/lib/exploration.js";

test("supervisor startup and running states keep manual control and saving locked", () => {
  for (const state of ["starting", "running", "planning", "waiting", "navigating", "stopping"]) {
    assert.equal(explorationMoving({ state }), true, state);
  }
  assert.equal(explorationMoving({ state: "running", backend_state: "paused" }), true);
});

test("paused and terminal states release only the exploration movement lock", () => {
  for (const state of ["idle", "paused", "complete", "blocked", "error"]) {
    assert.equal(explorationMoving({ state }), false, state);
  }
  assert.equal(explorationMoving(), false);
});

test("running supervisor uses the upstream phase for the displayed activity", () => {
  assert.equal(explorationLabel({ state: "starting" }), "正在启动");
  assert.equal(explorationLabel({ state: "running", backend_state: "planning" }), "验证探索路径");
  assert.equal(explorationLabel({ state: "running", backend_state: "navigating" }), "前往探索目标");
  assert.equal(explorationLabel({ state: "running", backend_state: "waiting" }), "等待可达目标");
  assert.equal(explorationLabel({ state: "running" }), "自主探索中");
  assert.equal(explorationLabel({ state: "paused", backend_state: "navigating" }), "已暂停");
});
