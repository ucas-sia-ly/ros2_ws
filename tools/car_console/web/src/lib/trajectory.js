// Mapping uses the whole optimized graph; odometry history has separate semantics.
export function trajectoryView(state, odomHistory) {
  if (state.sessions?.map?.running || state.sessions?.explore?.running) {
    const graph = state.slam_trajectory;
    const usable = graph?.status === "ready" && graph.frame === "map";
    return {
      frame: "map",
      source: "cartographer",
      label: "优化后轨迹",
      status: usable ? "ready" : "waiting",
      segments: usable ? graph.segments : [],
    };
  }
  let points = odomHistory;
  if (state.frame === "map") {
    const t = state.map_to_odom;
    if (!t) points = [];
    else {
      const c = Math.cos(t[2]),
        s = Math.sin(t[2]);
      points = odomHistory.map(([x, y]) => [
        t[0] + c * x - s * y,
        t[1] + s * x + c * y,
      ]);
    }
  } else if (state.frame !== "odom") points = [];
  return {
    frame: state.frame,
    source: "odometry",
    label: "里程计轨迹",
    status: points.length > 1 ? "ready" : "waiting",
    segments: points.length > 1 ? [{ key: "odometry", points }] : [],
  };
}
