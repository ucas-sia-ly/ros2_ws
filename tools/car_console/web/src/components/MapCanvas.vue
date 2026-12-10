<script setup>
import { ref, computed, watch, onMounted, onBeforeUnmount } from "vue";
import {
  gridExtent,
  containsPoint,
  headingFromDrag,
  viewportPoint,
} from "../lib/geometry";
const props = defineProps({
  meta: Object,
  image: String,
  state: Object,
  mode: { default: "pan" },
  layers: Object,
  trajectory: Object,
  waypoints: Array,
  selected: Array,
  costmaps: Object,
});
const emit = defineEmits(["pick", "cursor", "error"]);
const canvas = ref(),
  container = ref();
let fittedMapKey = null;
let width = 900,
  height = 560,
  scale = 65,
  center = [0, 0],
  image,
  observer,
  pointer,
  animation;
const follow = ref(false),
  scaleLabel = ref("1 m");
const layerImages = {};
// A frame named "map" belongs to one environment; different saved maps must not share overlays.
const mapAligned = computed(
  () =>
    !props.meta ||
    props.meta.name === "实时地图" ||
    props.meta.name === props.state?.active_map ||
    props.state?.demo,
);
const frame = () =>
  props.meta ? "map" : props.state?.frame || "base_footprint";
function point(x, y) {
  return {
    x: center[0] + (x - width / 2) / scale,
    y: center[1] - (y - height / 2) / scale,
  };
}
function pixel(p) {
  return [
    width / 2 + (p[0] - center[0]) * scale,
    height / 2 - (p[1] - center[1]) * scale,
  ];
}
function local(event) {
  return viewportPoint(
    { x: event.clientX, y: event.clientY },
    canvas.value.getBoundingClientRect(),
    width,
    height,
  );
}
function fit() {
  if (props.meta) {
    const e = gridExtent(props.meta);
    center = [e.cx, e.cy];
    scale = Math.max(
      0.5,
      Math.min((width - 100) / (e.width + 1), (height - 80) / (e.height + 1)),
    );
  } else {
    center = props.state?.pose?.slice(0, 2) || [0, 0];
    scale = Math.min(width / 10, height / 8);
  }
  schedule();
}
function schedule() {
  if (!animation)
    animation = requestAnimationFrame(() => {
      animation = 0;
      draw();
    });
}
function paintMap(ctx, meta, img, opacity = 1) {
  if (!img || !meta || !img.complete) return;
  ctx.save();
  ctx.globalAlpha = opacity;
  ctx.translate(meta.origin[0], meta.origin[1]);
  ctx.rotate(meta.origin[2]);
  ctx.translate(0, meta.height * meta.resolution);
  ctx.scale(meta.resolution, -meta.resolution);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(img, 0, 0, meta.width, meta.height);
  ctx.restore();
}
function draw() {
  const el = canvas.value;
  if (!el) return;
  const ctx = el.getContext("2d"),
    dpr = Math.min(devicePixelRatio || 1, 2);
  if (
    el.width !== Math.round(width * dpr) ||
    el.height !== Math.round(height * dpr)
  ) {
    el.width = Math.round(width * dpr);
    el.height = Math.round(height * dpr);
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const dark = document.documentElement.dataset.theme === "dark";
  ctx.fillStyle = dark ? "#111e2f" : "#edf3f9";
  ctx.fillRect(0, 0, width, height);
  ctx.save();
  ctx.translate(width / 2, height / 2);
  ctx.scale(scale, -scale);
  ctx.translate(-center[0], -center[1]);
  const step = scale > 65 ? 0.5 : 1,
    left = center[0] - width / (2 * scale),
    bottom = center[1] - height / (2 * scale);
  ctx.strokeStyle = dark ? "#23354a" : "#d6e2ed";
  ctx.lineWidth = 1 / scale;
  ctx.beginPath();
  for (
    let x = Math.floor(left / step) * step;
    x < left + width / scale;
    x += step
  ) {
    ctx.moveTo(x, bottom);
    ctx.lineTo(x, bottom + height / scale);
  }
  for (
    let y = Math.floor(bottom / step) * step;
    y < bottom + height / scale;
    y += step
  ) {
    ctx.moveTo(left, y);
    ctx.lineTo(left + width / scale, y);
  }
  ctx.stroke();
  if (props.layers?.map !== false) paintMap(ctx, props.meta, image);
  for (const key of ["global_costmap", "local_costmap"]) {
    const row = props.costmaps?.[key];
    if (mapAligned.value && props.layers?.[key] && row?.frame === frame())
      paintMap(ctx, row, layerImages[key], 0.7);
  }
  const sameFrame = props.state?.frame === frame() && mapAligned.value;
  function line(points, color, widthPx, dashed = false) {
    if (!points?.length) return;
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = widthPx / scale;
    ctx.setLineDash(dashed ? [5 / scale, 4 / scale] : []);
    points.forEach((p, i) =>
      i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1]),
    );
    ctx.stroke();
    ctx.setLineDash([]);
  }
  if (
    mapAligned.value &&
    props.layers?.trajectory !== false &&
    props.trajectory?.frame === frame()
  )
    for (const segment of props.trajectory.segments || [])
      line(segment.points, "#6c71dc", 2);
  if (sameFrame && props.layers?.path !== false && frame() === "map")
    line(props.state?.path, "#059669", 3);
  if (props.waypoints?.length)
    line(
      props.waypoints.map((p) => p.slice(0, 2)),
      "#d18a27",
      1.5,
      true,
    );
  if (sameFrame && props.layers?.laser !== false) {
    ctx.fillStyle = "#089fca";
    for (const [x, y] of props.state?.laser || []) {
      ctx.beginPath();
      ctx.arc(x, y, 1.6 / scale, 0, Math.PI * 2);
      ctx.fill();
    }
  }
  function poseGlyph(p, color, filled = false) {
    if (!p) return;
    ctx.save();
    ctx.translate(p[0], p[1]);
    ctx.rotate(p[2]);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 2 / scale;
    ctx.beginPath();
    ctx.moveTo(0.23, 0);
    ctx.lineTo(-0.13, 0.13);
    ctx.lineTo(-0.08, 0);
    ctx.lineTo(-0.13, -0.13);
    ctx.closePath();
    filled ? ctx.fill() : ctx.stroke();
    ctx.beginPath();
    ctx.arc(0, 0, 0.3, 0, Math.PI * 2);
    ctx.globalAlpha = 0.14;
    ctx.fill();
    ctx.restore();
  }
  if (sameFrame && props.state?.pose) {
    const p = props.state.pose,
      foot = props.state.footprint;
    if (foot) {
      ctx.save();
      ctx.translate(p[0], p[1]);
      ctx.rotate(p[2]);
      ctx.beginPath();
      foot.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
      ctx.closePath();
      ctx.strokeStyle = "#1688b0";
      ctx.lineWidth = 1.5 / scale;
      ctx.stroke();
      ctx.restore();
    }
    poseGlyph(p, "#087aab", true);
  }
  const explorationGoal = props.state?.exploration?.goal;
  if (
    sameFrame &&
    props.state?.sessions?.explore?.running &&
    Array.isArray(explorationGoal) &&
    explorationGoal.length >= 2 &&
    explorationGoal.slice(0, 2).every(Number.isFinite)
  ) {
    ctx.strokeStyle = "#d78c26";
    ctx.lineWidth = 2 / scale;
    ctx.beginPath();
    ctx.arc(explorationGoal[0], explorationGoal[1], 0.13, 0, Math.PI * 2);
    ctx.stroke();
    if (Number.isFinite(explorationGoal[2]))
      poseGlyph(explorationGoal, "#d78c26");
  }
  const current = pointer?.pick || props.selected;
  if (current)
    poseGlyph(current, props.mode === "pose" ? "#9b59b6" : "#d78c26");
  ctx.restore();
  for (const [i, p] of (props.waypoints || []).entries()) {
    const [x, y] = pixel(p);
    ctx.beginPath();
    ctx.arc(x, y, 12, 0, Math.PI * 2);
    ctx.fillStyle = "#fff";
    ctx.fill();
    ctx.strokeStyle = "#cd8d31";
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.fillStyle = "#9e651c";
    ctx.font = "600 12px system-ui";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(String(i + 1), x, y);
  }
  const origin = pixel([0, 0]);
  ctx.strokeStyle = "#869ab0";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(origin[0] - 5, origin[1]);
  ctx.lineTo(origin[0] + 5, origin[1]);
  ctx.moveTo(origin[0], origin[1] - 5);
  ctx.lineTo(origin[0], origin[1] + 5);
  ctx.stroke();
  ctx.fillStyle = "#708298";
  ctx.font = "12px monospace";
  ctx.textAlign = "left";
  ctx.fillText("O", origin[0] + 9, origin[1] - 8);
  const bar = scale > 100 ? 0.5 : 1;
  ctx.strokeStyle = "#657b92";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(width - 32 - bar * scale, height - 28);
  ctx.lineTo(width - 32, height - 28);
  ctx.stroke();
  ctx.font = "12px monospace";
  ctx.textAlign = "center";
  ctx.fillText(bar + " m", width - 32 - (bar * scale) / 2, height - 40);
  scaleLabel.value = `${Math.round(scale)} px/m`;
}
function down(event) {
  if (event.button !== 0) return;
  canvas.value.setPointerCapture(event.pointerId);
  const p = local(event),
    world = point(p.x, p.y);
  pointer = { start: p, center: [...center], world, moved: false };
  if (props.mode !== "pan") {
    if (!props.meta || !containsPoint(props.meta, world)) {
      emit("error", "请在地图范围内选择位置");
      pointer = null;
      return;
    }
    const angle = props.state?.pose?.[2] || 0;
    pointer.pick = [world.x, world.y, angle];
  } else follow.value = false;
  schedule();
}
function move(event) {
  const p = local(event),
    world = point(p.x, p.y);
  emit("cursor", [world.x, world.y]);
  if (!pointer) return;
  if (props.mode === "pan")
    center = [
      pointer.center[0] - (p.x - pointer.start.x) / scale,
      pointer.center[1] + (p.y - pointer.start.y) / scale,
    ];
  else
    pointer.pick[2] = headingFromDrag(
      pointer.world,
      world,
      scale,
      pointer.pick[2],
    );
  schedule();
}
function up() {
  if (pointer?.pick) emit("pick", [...pointer.pick]);
  pointer = null;
  schedule();
}
function wheel(event) {
  event.preventDefault();
  const p = local(event),
    before = point(p.x, p.y);
  scale = Math.max(0.5, Math.min(500, scale * Math.exp(-event.deltaY * 0.001)));
  const after = point(p.x, p.y);
  center[0] += before.x - after.x;
  center[1] += before.y - after.y;
  follow.value = false;
  schedule();
}
function zoom(factor) {
  scale = Math.max(0.5, Math.min(500, scale * factor));
  schedule();
}
function toggleFollow() {
  follow.value = !follow.value;
  schedule();
}
watch(
  () => props.image,
  (source) => {
    if (!source) {
      image = null;
      fittedMapKey = null;
      schedule();
      return;
    }
    image = new Image();
    image.onload = () => {
      const key = props.meta?.name || "map";
      if (fittedMapKey !== key) {
        fittedMapKey = key;
        fit();
      } else schedule();
    };
    image.src = source;
  },
  { immediate: true },
);
watch(
  () => [
    props.state,
    props.layers,
    props.selected,
    props.trajectory,
    props.waypoints,
  ],
  () => {
    if (follow.value && props.state?.pose && props.state.frame === frame())
      center = props.state.pose.slice(0, 2);
    schedule();
  },
  { deep: true },
);
watch(
  () => props.costmaps,
  (rows) => {
    for (const key of ["global_costmap", "local_costmap"])
      if (rows?.[key]?.image) {
        const img = new Image();
        img.onload = schedule;
        img.src = "data:image/png;base64," + rows[key].image;
        layerImages[key] = img;
      }
  },
  { deep: true },
);
onMounted(() => {
  observer = new ResizeObserver(() => {
    width = container.value.clientWidth;
    height = container.value.clientHeight;
    schedule();
  });
  observer.observe(container.value);
});
onBeforeUnmount(() => {
  observer?.disconnect();
  cancelAnimationFrame(animation);
});
defineExpose({ fit, zoom, toggleFollow });
</script>
<template>
  <div ref="container" class="map-canvas" :class="{ picking: mode !== 'pan' }">
    <canvas
      ref="canvas"
      @pointerdown="down"
      @pointermove="move"
      @pointerup="up"
      @pointercancel="up"
      @wheel.prevent="wheel"
      aria-label="地图与实时雷达，支持平移、缩放和拖拽设定朝向"
    />
    <div class="canvas-coordinate">
      <span class="coordinate-tag">{{
        meta ? "MAP" : (state?.frame || "base_footprint").toUpperCase()
      }}</span
      ><span>{{ scaleLabel }}</span>
    </div>
    <div v-if="!meta && !state?.laser?.length" class="canvas-empty">
      <span class="empty-radar">◎</span><strong>等待小车数据</strong>
      <p>连接 SSH 后启动硬件，雷达扫描将在这里实时显示。</p>
      <small>没有传感器数据时不绘制虚构位置</small>
    </div>
    <div v-if="meta && !mapAligned" class="map-frame-note">
      历史地图预览 · 当前未在此图定位
    </div>
    <div v-if="mode !== 'pan'" class="pick-instruction">
      {{
        mode === "pose"
          ? "点击实际位置，拖拽指定朝向"
          : mode === "waypoint"
            ? "点击添加航点，拖拽指定到达朝向"
            : "点击目标位置，拖拽指定到达朝向"
      }}
    </div>
  </div>
</template>
