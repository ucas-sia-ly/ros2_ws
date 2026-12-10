// Adapted from Leonhart999/slam-autonav-console, MIT. See third_party/.
type Grid = {
  width: number;
  height: number;
  resolution: number;
  origin: number[];
};
type Point = { x: number; y: number };
type PickedPose = Point & { yaw: number };
export function gridExtent(grid: Grid) {
  const [ox, oy, yaw] = grid.origin;
  const w = grid.width * grid.resolution;
  const h = grid.height * grid.resolution;
  const c = Math.cos(yaw),
    s = Math.sin(yaw);
  return {
    cx: ox + (w * c - h * s) / 2,
    cy: oy + (w * s + h * c) / 2,
    width: w * Math.abs(c) + h * Math.abs(s),
    height: w * Math.abs(s) + h * Math.abs(c),
  };
}

export function containsPoint(grid: Grid, { x, y }: Point) {
  const [ox, oy, yaw] = grid.origin;
  const c = Math.cos(yaw),
    s = Math.sin(yaw);
  const u = (x - ox) * c + (y - oy) * s;
  const v = -(x - ox) * s + (y - oy) * c;
  return (
    u >= 0 &&
    v >= 0 &&
    u <= grid.width * grid.resolution &&
    v <= grid.height * grid.resolution
  );
}

export function initialHeading(
  point: Point,
  robot: PickedPose | null | undefined,
  faceTarget: boolean,
) {
  if (!robot) return 0;
  const dx = point.x - robot.x,
    dy = point.y - robot.y;
  return faceTarget && Math.hypot(dx, dy) > 0.05
    ? Math.atan2(dy, dx)
    : robot.yaw;
}

export function headingFromDrag(
  start: Point,
  end: Point,
  scale: number,
  fallback: number,
) {
  const dx = end.x - start.x,
    dy = end.y - start.y;
  return Math.hypot(dx, dy) * scale > 6 ? Math.atan2(dy, dx) : fallback;
}

/** Convert visual pixels back to layout pixels, including the console's CSS zoom setting. */
export function viewportPoint(
  client: Point,
  rect: Pick<DOMRect, "left" | "top" | "width" | "height">,
  w: number,
  h: number,
) {
  return {
    x: ((client.x - rect.left) * w) / rect.width,
    y: ((client.y - rect.top) * h) / rect.height,
  };
}
