// The supervisor owns execution; explore_lite reports its current phase separately.
export function explorationMoving(status = {}) {
  return (
    status.running === true ||
    ["starting", "running", "planning", "waiting", "navigating", "stopping"].includes(
      status.state,
    )
  );
}

export function explorationLabel(status = {}) {
  const phase = status.state === "running" ? status.backend_state : status.state;
  return (
    {
      idle: "待开始",
      starting: "正在启动",
      planning: "验证探索路径",
      waiting: "等待可达目标",
      navigating: "前往探索目标",
      paused: "已暂停",
      complete: "探索结束",
      blocked: "暂无可达目标",
      error: "探索异常",
      stopping: "正在停车",
    }[phase] || (status.state === "running" ? "自主探索中" : "等待探索节点")
  );
}
