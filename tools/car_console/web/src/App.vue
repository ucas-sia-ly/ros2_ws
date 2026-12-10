<script setup>
import {
  ref,
  reactive,
  computed,
  watch,
  onMounted,
  onBeforeUnmount,
} from "vue";
import {
  Radar,
  Map,
  Route,
  Activity,
  Settings,
  FolderOpen,
  ShieldCheck,
  Server,
  Power,
  Square,
  Play,
  Pause,
  Download,
  Save,
  Layers,
  Clock,
  Keyboard,
  Battery,
  X,
  CircleDot,
  ListChecks,
  Radio,
  Crosshair,
  Hand,
  Plus,
  Minus,
  Maximize,
  LocateFixed,
  Video,
  Moon,
  Sun,
  RefreshCw,
  ExternalLink,
  ChevronDown,
  CheckCircle2,
  AlertCircle,
  LoaderCircle,
  HardDrive,
  RotateCcw,
  RotateCw,
  Wifi,
  Cable,
} from "lucide-vue-next";
import TeleopPad from "./components/TeleopPad.vue";
import RadarMark from "./components/RadarMark.vue";
import MapCanvas from "./components/MapCanvas.vue";
import Sparkline from "./components/Sparkline.vue";
import { useTeleop } from "./lib/teleop";
import { trajectoryView } from "./lib/trajectory";
import {
  explorationMoving as isExplorationMoving,
  explorationLabel as labelExploration,
} from "./lib/exploration";
import {
  state,
  ready,
  demo,
  client,
  initialize,
  bootstrap,
  call,
  job,
  mapUrl,
} from "./lib/api";
const s = computed(() => state.value);
const page = ref(location.hash.slice(1) || "overview");
const pages = [
  { id: "overview", label: "工作总览", icon: Radar, caption: "OVERVIEW" },
  { id: "mapping", label: "实时建图", icon: Map, caption: "MAPPING" },
  { id: "maps", label: "地图管理", icon: FolderOpen, caption: "MAP LIBRARY" },
  { id: "navigation", label: "定位与导航", icon: Route, caption: "NAVIGATION" },
  { id: "records", label: "数据与任务", icon: ListChecks, caption: "RECORDS" },
  { id: "monitor", label: "运行监视", icon: Activity, caption: "MONITOR" },
];
const title = computed(
  () => pages.find((p) => p.id === page.value)?.label || "工作台设置",
);
const subtitle = computed(
  () =>
    ({
      overview: "从连接到执行，所有状态在同一处。",
      mapping: "Cartographer · 二维子图与回环建图",
      maps: "保存、查看并下载你的环境地图。",
      navigation: "设置初始位置，规划路径，执行航点任务。",
      records: "真实录包和控制任务的运行记录。",
      monitor: "查看传感器、节点、坐标变换与日志。",
      settings: "本地 SSH 配置与小车当前参数。",
    })[page.value],
);
const connected = computed(() => !!s.value.connection?.connected);
const ours = computed(() => s.value.control_owner === client);
const running = (name) => !!s.value.sessions?.[name]?.running;
const mappingRunning = computed(() => running("map") || running("explore"));
const exploration = computed(() => s.value.exploration || {});
const explorationMoving = computed(() => isExplorationMoving(exploration.value));
const explorationLabel = computed(() => labelExploration(exploration.value));
const busy = ref(false),
  tasksOpen = ref(false),
  layersOpen = ref(false),
  remoteLogs = ref(""),
  logKind = ref("hardware");
const maps = ref([]),
  selectedMap = ref("__scan__"),
  mapMeta = ref(null),
  mapImage = ref(""),
  mapLoading = ref(false),
  canvas = ref();
const interaction = ref("pan"),
  selected = ref(null),
  cursor = ref([0, 0]),
  waypoints = ref([]),
  odometryTrace = ref([]),
  costmaps = ref({});
const trajectory = computed(() => trajectoryView(s.value, odometryTrace.value));
const layers = reactive({
  map: true,
  laser: true,
  path: true,
  trajectory: true,
  local_costmap: false,
  global_costmap: false,
});
const resumeMap = ref("");
const odometry = ref(localStorage.getItem("car-odometry") !== "false"),
  speedScale = ref(0.4);
const form = reactive({
  alias: "car-190754118",
  workspace: "/home/epic/ros2_ws",
  speed_scale: 0.4,
});
const saveOpen = ref(false),
  saveName = ref(""),
  messages = ref([]),
  recordings = ref([]),
  runs = ref([]),
  theme = ref(localStorage.getItem("car-console-theme") || "light");
const scanHistory = ref([]),
  odomHistory = ref([]),
  speedHistory = ref([]),
  loadHistory = ref([]);
const clock = ref(""),
  ownerLabel = computed(() =>
    ours.value
      ? "运动已启用"
      : s.value.control_owner
        ? "其他窗口控制中"
        : "运动未启用",
  );
const canOperate = computed(
  () => connected.value && ready.value && !busy.value && !s.value.job?.running,
);
const canDrive = computed(
  () => canOperate.value && ours.value && !explorationMoving.value,
);
const executionBlockers = computed(() => {
  const reasons = [];
  if (!connected.value || !ready.value) reasons.push("连接尚未就绪");
  if (busy.value || s.value.job?.running) reasons.push("请等待当前任务结束");
  if (!running("nav")) reasons.push("请先启动定位导航");
  else if (selectedMap.value !== s.value.active_map)
    reasons.push("显示地图与导航地图不一致");
  if (!ours.value)
    reasons.push(
      s.value.control_owner
        ? "运动权限由其他窗口持有"
        : "请先点击右侧“启用运动”",
    );
  if (!s.value.ready)
    reasons.push(
      ...(s.value.blockers?.length ? s.value.blockers : ["等待导航就绪检查"]),
    );
  return [...new Set(reasons)];
});
const sensor = (key) => s.value.sensors?.[key] || {};
const limits = computed(() => s.value.meta?.limits || {});
const hardwareIssues = computed(() => {
  const issues = [];
  if (!connected.value)
    issues.push(s.value.connection?.error || "尚未连接小车");
  if (!sensor("scan").healthy) issues.push("等待雷达扫描");
  if (!sensor("odom").healthy) issues.push("等待底盘反馈");
  const fault = (s.value.base || "").split(" fault=")[1];
  if (fault && fault !== "none") issues.push("底盘反馈异常");
  return issues;
});
const phaseIssues = computed(() =>
  page.value === "navigation" ? s.value.blockers || [] : hardwareIssues.value,
);
const mapOptions = computed(() => [
  { name: "__scan__", label: "雷达坐标视图" },
  ...(s.value.map ? [{ name: "live", label: "实时地图" }] : []),
  ...maps.value.map((m) => ({ name: m.name, label: m.name })),
]);
const currentTask = computed(() => s.value.job);
const coordinate = (p) => (p ? `${fmt(p[0], 2)}, ${fmt(p[1], 2)}` : "—");
function fmt(value, digits = 1) {
  return Number.isFinite(value) ? value.toFixed(digits) : "—";
}
function elapsed(seconds) {
  if (!Number.isFinite(seconds)) return "—";
  return seconds < 60
    ? `${seconds.toFixed(1)} s`
    : `${Math.floor(seconds / 60)} min ${Math.floor(seconds % 60)} s`;
}
function bytes(value) {
  return Number.isFinite(value)
    ? value > 1024 ** 3
      ? (value / 1024 ** 3).toFixed(1) + " GB"
      : (value / 1024 ** 2).toFixed(1) + " MB"
    : "—";
}
function notify(text, tone = "info") {
  const id = crypto.randomUUID();
  messages.value = [...messages.value, { id, text, tone }].slice(-3);
  setTimeout(
    () => (messages.value = messages.value.filter((m) => m.id !== id)),
    6500,
  );
}
async function perform(action, label = "操作已提交") {
  busy.value = true;
  try {
    const result = await action();
    notify(result?.message || label, "ok");
    return result;
  } catch (error) {
    notify(error.message, "error");
    return null;
  } finally {
    busy.value = false;
  }
}
async function refreshMaps() {
  try {
    maps.value = await call("maps");
  } catch {}
}
async function loadMap(name) {
  if (name === "__scan__") {
    mapMeta.value = null;
    mapImage.value = "";
    selected.value = null;
    return;
  }
  mapLoading.value = true;
  try {
    const result = await call("map", { name });
    if (selectedMap.value !== name) return;
    mapMeta.value = result.info;
    mapImage.value = "data:image/png;base64," + result.image;
  } catch (error) {
    if (name !== "live") notify(error.message, "error");
  } finally {
    mapLoading.value = false;
  }
}
async function session(name, action) {
  if (name === "explore" && action === "start") odometry.value = true;
  const mapName = name === "nav" ? selectedMap.value : null;
  if (name === "nav" && !maps.value.some((m) => m.name === mapName)) {
    notify("请先选择一张已保存的地图", "error");
    return;
  }
  const result = await perform(
    () =>
      job("session", {
        name,
        action,
        map: mapName,
        use_odometry: odometry.value,
        state: ["map", "explore"].includes(name) ? resumeMap.value : undefined,
      }),
    action === "start" ? "启动任务已提交" : "停止任务已提交",
  );
  if (result) tasksOpen.value = true;
}
async function explore(action) {
  await perform(
    () => job("exploration", { action }),
    {
      start: "探索启动请求已提交",
      pause: "自主探索已暂停",
      stop: "自主探索已停止",
    }[action],
  );
}
async function enable() {
  if (ours.value) {
    await stop();
    return;
  }
  await perform(
    () => call("enable", { client, acknowledged: true }),
    "运动已启用，按住方向键或摇杆控制",
  );
}
async function stop() {
  clearManualLocal();
  try {
    const result = await call("stop");
    notify(
      result?.errors?.length
        ? "停车请求已发送，部分状态未能确认：" + result.errors.join("；")
        : "运动已禁止，控制门已解除",
      result?.errors?.length ? "error" : "ok",
    );
  } catch (error) {
    notify(
      "停车请求未确认：" + error.message + "。请确认小车已停止。",
      "error",
    );
  }
}
function pick(pose) {
  selected.value = pose;
  if (interaction.value === "waypoint") {
    if (waypoints.value.length >= 24) {
      notify("最多24个航点", "error");
      return;
    }
    waypoints.value.push(pose);
  }
}
async function setPose() {
  if (!selected.value) return;
  await perform(
    () => job("pose", { pose: selected.value, map: selectedMap.value }),
    "初始位置已发送",
  );
}
async function navigate(execute = false) {
  if (!selected.value) {
    interaction.value = "goal";
    notify("请在地图上点击目标并拖拽指定朝向");
    return;
  }
  if (execute && !ours.value) {
    notify("请先显式启用运动", "error");
    return;
  }
  await perform(
    () =>
      job(execute ? "navigate" : "plan", {
        pose: selected.value,
        map: selectedMap.value,
      }),
    execute ? "导航任务已提交" : "正在计算路径",
  );
  tasksOpen.value = true;
}
async function runRoute() {
  if (!waypoints.value.length) return;
  await perform(
    () => job("route", { poses: waypoints.value, map: selectedMap.value }),
    "航点任务已提交",
  );
  tasksOpen.value = true;
}
async function saveMap() {
  if (!/^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$/.test(saveName.value)) {
    notify("地图名请以字母或数字开头，仅使用字母、数字、_、-", "error");
    return;
  }
  const result = await perform(
    () => job("save", { name: saveName.value }),
    "正在保存栅格地图与 Cartographer 状态",
  );
  if (result) {
    saveOpen.value = false;
    tasksOpen.value = true;
  }
}
async function chooseMap(name, nav = false) {
  selectedMap.value = name;
  if (nav) page.value = "navigation";
  else if (page.value === "maps") page.value = "overview";
  await loadMap(name);
}
async function connect() {
  await perform(() => call("connect"), "SSH已连接");
  await refreshMaps();
}
async function applyProfile() {
  form.speed_scale = Number(speedScale.value);
  const result = await perform(
    () => call("profile", form),
    "设置已保存，请重新连接",
  );
  if (result) await connect();
}
async function refreshRecords() {
  try {
    [recordings.value, runs.value] = await Promise.all([
      call("recordings"),
      call("runs"),
    ]);
  } catch {}
}
async function refreshLogs() {
  try {
    remoteLogs.value = await call(
      logKind.value === "ssh" ? "ssh-log" : "logs",
      { name: logKind.value },
    );
  } catch (error) {
    remoteLogs.value = error.message;
  }
}
function changeTheme() {
  theme.value = theme.value === "light" ? "dark" : "light";
}
let interval,
  heartbeatPlot,
  lastFrame,
  lastLiveVersion,
  wasConnected = false;
const { joystick, finishManual, clearManualLocal, turn, tick } = useTeleop({
  canDrive,
  ours,
  connected,
  limits,
  speedScale,
  notify,
  call,
  client,
  park: stop,
});
watch(page, (value) => {
  location.hash = value;
  interaction.value = "pan";
  selected.value = null;
  finishManual();
  if (value === "maps") refreshMaps();
  if (value === "records") refreshRecords();
  if (value === "monitor") refreshLogs();
  if (
    value === "navigation" &&
    !maps.value.some((m) => m.name === selectedMap.value) &&
    maps.value.length
  )
    selectedMap.value = maps.value[0].name;
});
watch(selectedMap, (name) => {
  waypoints.value = [];
  selected.value = null;
  loadMap(name);
});
watch(
  theme,
  (value) => {
    document.documentElement.dataset.theme = value;
    localStorage.setItem("car-console-theme", value);
  },
  { immediate: true },
);
watch(odometry, (value) => localStorage.setItem("car-odometry", String(value)));
watch(
  () => s.value.job?.running,
  (value, old) => {
    if (old && !value) {
      refreshMaps();
      refreshRecords();
      if (s.value.job?.kind === "pose") odometryTrace.value = [];
      if (s.value.job?.error) notify(s.value.job.error, "error");
      else if (s.value.job?.result?.message)
        notify(s.value.job.result.message, "ok");
    }
  },
);
watch(state, (value) => {
  const alive = !!value.connection?.connected;
  if (alive && !wasConnected) refreshMaps();
  wasConnected = alive;
  const frame = `${value.sessions?.hardware?.pid}:${value.active_map}:${value.sessions?.nav?.pid}:${value.sessions?.map?.running}:${value.sessions?.explore?.pid}`;
  if (frame !== lastFrame) {
    odometryTrace.value = [];
    lastFrame = frame;
  }
  // Store one continuous odom frame, never snapshots of a changing map frame.
  const pose = value.odom_pose || (value.frame === "odom" ? value.pose : null);
  const last = odometryTrace.value.at(-1);
  if (
    !value.sessions?.map?.running &&
    !value.sessions?.explore?.running &&
    pose &&
    (!last || Math.hypot(pose[0] - last[0], pose[1] - last[1]) > 0.015)
  ) {
    odometryTrace.value.push(pose.slice(0, 2));
    if (odometryTrace.value.length > 2000) odometryTrace.value.shift();
  }
  if (
    value.map &&
    (value.sessions?.map?.running || value.sessions?.explore?.running) &&
    ["overview", "mapping"].includes(page.value) &&
    selectedMap.value === "__scan__"
  )
    selectedMap.value = "live";
  if (selectedMap.value === "live" && value.map?.version !== lastLiveVersion) {
    lastLiveVersion = value.map?.version;
    if (value.map) loadMap("live");
  }
});
onMounted(async () => {
  try {
    await initialize();
    Object.assign(form, bootstrap.profile);
    speedScale.value = form.speed_scale;
  } catch (error) {
    notify(error.message, "error");
  }
  interval = setInterval(async () => {
    clock.value = new Date().toLocaleTimeString("zh-CN", {
      hour12: false,
      timeZone: "Asia/Shanghai",
    });
    await tick();
  }, 100);
  heartbeatPlot = setInterval(async () => {
    for (const [history, value] of [
      [scanHistory, sensor("scan").healthy ? sensor("scan").hz : null],
      [odomHistory, sensor("odom").healthy ? sensor("odom").hz : null],
      [
        speedHistory,
        connected.value
          ? Math.hypot(...(s.value.velocity || [0, 0]).slice(0, 2))
          : null,
      ],
      [loadHistory, s.value.meta?.load],
    ]) {
      history.value.push(value);
      if (history.value.length > 120) history.value.shift();
    }
    if (connected.value && (layers.local_costmap || layers.global_costmap))
      for (const name of ["local_costmap", "global_costmap"])
        if (layers[name])
          try {
            const row = await call("layer", {
              name,
              frame: mapMeta.value ? "map" : s.value.frame || "base_footprint",
            });
            costmaps.value = { ...costmaps.value, [name]: row };
          } catch {}
  }, 500);
});
onBeforeUnmount(() => {
  finishManual();
  clearInterval(interval);
  clearInterval(heartbeatPlot);
});
</script>

<template>
  <div class="app-shell">
    <aside class="sidebar">
      <div class="brand">
        <RadarMark :size="42" />
        <div>
          <strong>小车远程工作台</strong><span>CARTOGRAPHER CONSOLE</span>
        </div>
      </div>
      <div class="workspace-label">
        机器人工作空间 <span class="tiny-pill">LOCAL</span>
      </div>
      <nav>
        <button
          v-for="item in pages"
          :key="item.id"
          :class="['nav-item', { active: page === item.id }]"
          @click="page = item.id"
        >
          <component :is="item.icon" :size="19" /><span>{{ item.label }}</span
          ><small v-if="item.id === 'mapping' && mappingRunning">运行</small>
        </button>
      </nav>
      <div class="sidebar-device">
        <div class="device-icon"><Server :size="23" /></div>
        <div>
          <strong>{{ s.meta?.hostname || "EPIC 小车" }}</strong
          ><span>{{ demo ? "虚拟数据 · 隔离预览" : form.alias }}</span>
        </div>
        <span class="connection-led" :class="{ online: connected }" />
      </div>
      <div class="side-system">
        <div>
          <span>ROS 2 Foxy</span><span>DOMAIN {{ s.meta?.domain || 19 }}</span>
        </div>
        <div><span>SLAM</span><strong>Cartographer</strong></div>
        <div>
          <span>雷达安装高度</span
          ><strong>{{ fmt(s.meta?.sensors?.laser?.xyz?.[2], 2) }} m</strong>
        </div>
      </div>
      <div class="sidebar-bottom">
        <button
          class="nav-item"
          :class="{ active: page === 'settings' }"
          @click="page = 'settings'"
        >
          <Settings :size="19" /><span>工作台设置</span>
        </button>
        <div class="sidebar-foot">SSH 本地连接 <span>v1.0.0</span></div>
      </div>
    </aside>
    <div class="main-shell">
      <header class="topbar">
        <div class="breadcrumbs">
          <span>EPIC</span><span class="crumb-divider">/</span
          ><strong>{{ title }}</strong
          ><span v-if="demo" class="badge amber">演示模式 · 不控制实车</span>
        </div>
        <div class="header-actions">
          <span class="link-status" :class="{ online: connected }"
            ><Wifi :size="15" />{{ connected ? "SSH 已连接" : "SSH 未连接"
            }}<span v-if="connected && !demo" class="mono"
              >{{ fmt(s.connection?.latency_ms, 0) }} ms</span
            ></span
          ><span class="clock mono">{{ clock }}</span
          ><button
            class="icon-button"
            @click="changeTheme"
            title="切换明暗主题"
          >
            <component
              :is="theme === 'light' ? Moon : Sun"
              :size="18"
            /></button
          ><button
            class="icon-button task-icon"
            @click="tasksOpen = !tasksOpen"
            title="后台任务"
          >
            <ListChecks :size="19" /><i v-if="currentTask?.running" /></button
          ><button class="stop-button" @click="stop" data-testid="stop">
            <Square :size="16" fill="currentColor" />停车<span>SPACE</span>
          </button>
        </div>
      </header>
      <main>
        <div class="page-heading">
          <div>
            <div class="eyebrow">
              {{
                page === "settings"
                  ? "PREFERENCES"
                  : pages.find((p) => p.id === page)?.caption
              }}
            </div>
            <h1>{{ title }}</h1>
            <p>{{ subtitle }}</p>
          </div>
          <div class="page-actions">
            <button
              v-if="!connected"
              class="button primary"
              @click="connect"
              :disabled="busy"
            >
              <Cable :size="16" />连接小车</button
            ><span v-else class="badge cyan"
              ><Radio :size="13" />{{
                demo
                  ? "虚拟小车"
                  : s.meta?.robot_version
                    ? "小车 v" + s.meta.robot_version
                    : "正在读取状态"
              }}</span
            ><a
              v-if="!demo"
              href="/?demo=1"
              target="_blank"
              class="button subtle"
              ><ExternalLink :size="15" />界面演示</a
            ><a v-else href="/" class="button subtle">返回实车工作台</a>
          </div>
        </div>

        <div v-if="s.gate?.collision_enabled === false" class="collision-note">
          底盘避障减速已暂停 · Nav2 障碍检测仍启用
        </div>
        <template v-if="['overview', 'mapping', 'navigation'].includes(page)">
          <div class="metric-grid">
            <div class="metric-card">
              <div class="metric-label">雷达扫描<Radar :size="17" /></div>
              <div class="metric-value mono">
                {{ sensor("scan").healthy ? fmt(sensor("scan").hz) : "—"
                }}<small>Hz</small>
              </div>
              <div class="metric-sub">
                <span
                  class="status-dot"
                  :class="sensor('scan').healthy ? 'ok' : 'idle'"
                />{{
                  sensor("scan").healthy
                    ? `${s.valid_points || 0} 个有效点 · ` +
                      fmt(sensor("scan").age * 1000, 0) +
                      " ms"
                    : "等待 /scan 数据"
                }}
              </div>
              <Sparkline :values="scanHistory" />
            </div>
            <div class="metric-card">
              <div class="metric-label">底盘里程计<Activity :size="17" /></div>
              <div class="metric-value mono">
                {{ sensor("odom").healthy ? fmt(sensor("odom").hz) : "—"
                }}<small>Hz</small>
              </div>
              <div class="metric-sub">
                <span
                  class="status-dot"
                  :class="sensor('odom').healthy ? 'ok' : 'idle'"
                />{{
                  sensor("odom").healthy
                    ? "反馈连续 · " + fmt(sensor("odom").age * 1000, 0) + " ms"
                    : "等待 /odom 数据"
                }}
              </div>
              <Sparkline :values="odomHistory" color="#7774d7" />
            </div>
            <div class="metric-card">
              <div class="metric-label">
                实测合成速度<CircleDot :size="17" />
              </div>
              <div class="metric-value mono">
                {{
                  sensor("odom").healthy
                    ? fmt(Math.hypot(...(s.velocity || [0, 0]).slice(0, 2)), 3)
                    : "—"
                }}<small>m/s</small>
              </div>
              <div class="metric-sub">
                ω
                {{ sensor("odom").healthy ? fmt(s.velocity?.[2], 3) : "—" }}
                rad/s <span class="dot-separator">·</span> {{ ownerLabel }}
              </div>
              <Sparkline :values="speedHistory" color="#32a58a" />
            </div>
            <div class="metric-card">
              <div class="metric-label">底盘电池<Battery :size="18" /></div>
              <div class="metric-value mono">
                {{ fmt(s.battery?.voltage, 2) }}<small>V</small>
              </div>
              <div class="metric-sub">
                {{
                  Number.isFinite(s.battery?.current)
                    ? "电流 " + fmt(s.battery.current, 2) + " A"
                    : "等待真实电压反馈"
                }}
              </div>
              <div class="metric-footnote">电量百分比未由底盘提供</div>
            </div>
          </div>
          <div class="workspace-grid">
            <section class="panel map-panel">
              <div class="panel-header">
                <div>
                  <h2>
                    {{
                      page === "navigation"
                        ? "导航地图"
                        : page === "mapping"
                          ? "实时建图视图"
                          : "环境与实时数据"
                    }}
                  </h2>
                  <span>{{
                    selectedMap === "live"
                      ? "实时栅格地图"
                      : selectedMap === "__scan__"
                        ? "激光与车体坐标"
                        : selectedMap
                  }}</span>
                </div>
                <div class="inline-actions">
                  <label class="select-wrap"
                    ><select v-model="selectedMap" aria-label="显示地图">
                      <option
                        v-for="m in mapOptions"
                        :key="m.name"
                        :value="m.name"
                      >
                        {{ m.label }}
                      </option></select
                    ><ChevronDown :size="14" /></label
                  ><button
                    class="icon-button"
                    @click="layersOpen = !layersOpen"
                    title="地图图层"
                  >
                    <Layers :size="18" />
                  </button>
                </div>
              </div>
              <div class="map-tools">
                <div class="segmented">
                  <button
                    :class="{ active: interaction === 'pan' }"
                    @click="interaction = 'pan'"
                    title="平移地图"
                  >
                    <Hand :size="16" />平移</button
                  ><button
                    v-if="page === 'navigation'"
                    :class="{ active: interaction === 'pose' }"
                    @click="interaction = 'pose'"
                  >
                    <Crosshair :size="16" />初始位置</button
                  ><button
                    v-if="page === 'navigation'"
                    :class="{ active: interaction === 'goal' }"
                    @click="interaction = 'goal'"
                  >
                    <LocateFixed :size="16" />目标</button
                  ><button
                    v-if="page === 'navigation'"
                    :class="{ active: interaction === 'waypoint' }"
                    @click="interaction = 'waypoint'"
                  >
                    <Route :size="16" />航点
                  </button>
                </div>
                <div class="inline-actions">
                  <button
                    class="icon-button"
                    @click="canvas?.zoom(1.25)"
                    title="放大"
                  >
                    <Plus :size="16" /></button
                  ><button
                    class="icon-button"
                    @click="canvas?.zoom(0.8)"
                    title="缩小"
                  >
                    <Minus :size="16" /></button
                  ><button
                    class="icon-button"
                    @click="canvas?.fit()"
                    title="适应地图"
                  >
                    <Maximize :size="16" /></button
                  ><button
                    class="icon-button"
                    @click="canvas?.toggleFollow()"
                    title="跟随小车"
                  >
                    <Crosshair :size="16" />
                  </button>
                </div>
              </div>
              <div class="canvas-wrap">
                <MapCanvas
                  ref="canvas"
                  :meta="mapMeta"
                  :image="mapImage"
                  :state="s"
                  :mode="interaction"
                  :layers="layers"
                  :trajectory="trajectory"
                  :waypoints="waypoints"
                  :selected="selected"
                  :costmaps="costmaps"
                  @pick="pick"
                  @cursor="cursor = $event"
                  @error="notify($event, 'error')"
                />
                <div v-if="mapLoading" class="map-loading">
                  <LoaderCircle class="spin" :size="16" />加载地图
                </div>
                <div v-if="layersOpen" class="layer-menu">
                  <strong>显示图层</strong
                  ><label
                    v-for="(label, key) in {
                      map: '栅格地图',
                      laser: '实时激光',
                      path: '规划路径',
                      trajectory: trajectory.label,
                      global_costmap: '全局代价地图',
                      local_costmap: '局部代价地图',
                    }"
                    :key="key"
                    ><input type="checkbox" v-model="layers[key]" />{{
                      label
                    }}</label
                  >
                </div>
                <div class="map-legend">
                  <span><i class="legend laser" />实时激光</span
                  ><span><i class="legend path" />规划路径</span
                  ><span><i class="legend trace" />{{ trajectory.label }}</span>
                </div>
              </div>
              <div class="map-status">
                <span class="mono"
                  >X {{ fmt(cursor[0], 2) }} <span class="unit">m</span
                  ><span class="dot-separator">/</span>Y
                  {{ fmt(cursor[1], 2) }} <span class="unit">m</span></span
                ><span v-if="mapMeta"
                  >{{ mapMeta.width }} × {{ mapMeta.height
                  }}<span class="dot-separator">·</span
                  >{{ fmt(mapMeta.resolution, 2) }} m/格</span
                ><span v-else>滚轮缩放 · 拖动平移</span
                ><span v-if="mappingRunning && trajectory.status !== 'ready'"
                  >等待建图轨迹</span
                ><span
                  class="map-reception"
                  :class="{ active: s.mapping?.state === 'tracking' }"
                  >{{
                    s.mapping?.state === "tracking"
                      ? "正在接收扫描"
                      : s.mapping?.reason || "等待建图进程"
                  }}</span
                >
              </div>
              <div
                v-if="selected && page === 'navigation'"
                class="selection-bar"
              >
                <div>
                  <span>已选位置</span
                  ><strong class="mono"
                    >{{ coordinate(selected) }} m <span>·</span>
                    {{ fmt((selected[2] * 180) / Math.PI, 1) }}°</strong
                  >
                </div>
                <button
                  v-if="interaction === 'pose'"
                  class="button primary"
                  @click="setPose"
                  :disabled="!canOperate || !running('nav')"
                >
                  设为初始位姿</button
                ><template v-else
                  ><button
                    class="button"
                    @click="navigate(false)"
                    :disabled="!canOperate || !running('nav')"
                  >
                    仅规划</button
                  ><button
                    class="button primary"
                    @click="navigate(true)"
                    :disabled="executionBlockers.length > 0"
                    :title="executionBlockers.join('；')"
                  >
                    执行目标
                  </button></template
                >
              </div>
              <p
                v-if="
                  selected && page === 'navigation' && executionBlockers.length
                "
                class="execution-hint"
              >
                暂不能执行：{{ executionBlockers.join("；") }}
              </p>
            </section>
            <aside class="right-stack">
              <section class="panel operations">
                <div class="panel-header">
                  <h2>{{ page === "navigation" ? "导航控制" : "运行控制" }}</h2>
                  <span
                    class="badge"
                    :class="mappingRunning || running('nav') ? 'cyan' : ''"
                    >{{
                      mappingRunning
                        ? running("explore")
                          ? "探索建图"
                          : "建图中"
                        : running("nav")
                          ? "导航就绪"
                          : "待启动"
                    }}</span
                  >
                </div>
                <div class="operations-body">
                  <div class="stack-row">
                    <div class="stack-icon"><Server :size="18" /></div>
                    <div>
                      <strong>底盘与雷达</strong
                      ><small>{{
                        running("hardware")
                          ? "硬件会话运行中"
                          : "启动后保持运动关闭"
                      }}</small>
                    </div>
                    <button
                      class="button small"
                      @click="
                        session(
                          'hardware',
                          running('hardware') ? 'stop' : 'start',
                        )
                      "
                      :disabled="!canOperate"
                    >
                      <Square v-if="running('hardware')" :size="13" /><Power
                        v-else
                        :size="14"
                      />{{ running("hardware") ? "停止" : "启动" }}
                    </button>
                  </div>
                  <template v-if="page !== 'navigation'"
                    ><label class="mode-label"
                      >里程计模式<label class="select-wrap compact"
                        ><select
                          v-model="odometry"
                          :disabled="mappingRunning || running('nav')"
                        >
                          <option :value="true">轮式里程计辅助</option>
                          <option :value="false">纯激光建图</option></select
                        ><ChevronDown :size="13" /></label></label
                    ><label v-if="!mappingRunning" class="mode-label"
                      >建图起点<label class="select-wrap compact"
                        ><select v-model="resumeMap">
                          <option value="">新建地图</option>
                          <option
                            v-for="m in maps.filter((m) => m.state_available)"
                            :key="m.name"
                            :value="m.name"
                          >
                            续建 {{ m.name }}
                          </option></select
                        ><ChevronDown :size="13" /></label></label
                    ><button
                      class="button primary full"
                      @click="session('map', running('map') ? 'stop' : 'start')"
                      :disabled="
                        !canOperate || running('explore') || running('nav')
                      "
                    >
                      <Square v-if="running('map')" :size="15" /><Play
                        v-else
                        :size="15"
                      />{{
                        running("map") ? "结束建图" : "开始 Cartographer 建图"
                      }}
                    </button>
                    <div class="exploration-controls">
                      <div class="exploration-heading">
                        <strong>自主探索建图</strong
                        ><span
                          class="badge"
                          :class="explorationMoving ? 'cyan' : ''"
                          >{{
                            running("explore") ? explorationLabel : "未启动"
                          }}</span
                        >
                      </div>
                      <p class="helper">
                        自动选择未知区域附近的可达目标，使用 Cartographer 建图。
                      </p>
                      <button
                        class="button full"
                        @click="
                          session(
                            'explore',
                            running('explore') ? 'stop' : 'start',
                          )
                        "
                        :disabled="
                          !canOperate || running('map') || running('nav')
                        "
                      >
                        <Square v-if="running('explore')" :size="14" /><Radar
                          v-else
                          :size="14"
                        />{{
                          running("explore")
                            ? "结束探索建图会话"
                            : "启动探索建图会话"
                        }}
                      </button>
                      <template v-if="running('explore')">
                        <p class="helper">
                          {{ exploration.message || "等待地图和规划器就绪" }}
                        </p>
                        <div class="exploration-actions">
                          <button
                            class="button primary"
                            @click="explore('start')"
                            :disabled="
                              !canDrive ||
                              !s.exploration_ready ||
                              explorationMoving
                            "
                          >
                            <Play :size="14" />{{
                              exploration.state === "paused"
                                ? "继续探索"
                                : "开始探索"
                            }}
                          </button>
                          <button
                            class="button"
                            @click="explore('pause')"
                            :disabled="!canOperate || !explorationMoving"
                          >
                            <Pause :size="14" />暂停
                          </button>
                          <button
                            class="button"
                            @click="explore('stop')"
                            :disabled="!canOperate"
                          >
                            <Square :size="14" />停止
                          </button>
                        </div>
                        <p v-if="!ours" class="execution-hint">
                          开始或继续探索前，请先点击“启用运动”。
                        </p>
                        <div class="exploration-counts">
                          <span
                            >前沿 {{ exploration.frontier_count ?? 0 }}</span
                          ><span
                            >已到达 {{ exploration.visited_count ?? 0 }}</span
                          ><span
                            >失败 {{ exploration.failed_count ?? 0 }}</span
                          ><span
                            >暂缓 {{ exploration.deferred_count ?? 0 }}</span
                          >
                        </div>
                        <p
                          v-if="exploration.blockers?.length"
                          class="execution-hint"
                        >
                          {{ exploration.blockers.join("；") }}
                        </p>
                      </template>
                    </div>
                    <button
                      class="button full"
                      @click="saveOpen = true"
                      :disabled="
                        !canOperate || !mappingRunning || explorationMoving
                      "
                    >
                      <Save :size="15" />保存地图与续建状态
                    </button>
                    <div class="mapping-progress">
                      <div>
                        <span>已接收扫描</span
                        ><strong class="mono"
                          >{{ s.mapping?.accepted ?? "—"
                          }}<small v-if="s.mapping?.received">
                            / {{ s.mapping.received }}</small
                          ></strong
                        >
                      </div>
                      <div class="progress-track">
                        <i
                          :style="{
                            width: s.mapping?.received
                              ? (s.mapping.accepted / s.mapping.received) *
                                  100 +
                                '%'
                              : '0%',
                          }"
                        />
                      </div></div
                  ></template>
                  <template v-else
                    ><p class="helper">
                      先选择已保存的地图，再启动定位导航。在地图上设置真实初始位姿。
                    </p>
                    <button
                      class="button primary full"
                      @click="session('nav', running('nav') ? 'stop' : 'start')"
                      :disabled="!canOperate"
                    >
                      <Square v-if="running('nav')" :size="15" /><Play
                        v-else
                        :size="15"
                      />{{
                        running("nav") ? "结束导航会话" : "启动当前地图定位"
                      }}
                    </button>
                    <div class="nav-readiness">
                      <CheckCircle2 v-if="s.ready" :size="17" /><AlertCircle
                        v-else
                        :size="17"
                      /><span>{{
                        s.ready ? "定位与导航数据已就绪" : "等待定位与导航数据"
                      }}</span>
                    </div>
                    <div class="pose-values">
                      <span
                        >X
                        <b class="mono">{{
                          fmt(s.map_pose?.[0] ?? s.pose?.[0], 2)
                        }}</b></span
                      ><span
                        >Y
                        <b class="mono">{{
                          fmt(s.map_pose?.[1] ?? s.pose?.[1], 2)
                        }}</b></span
                      ><span
                        >朝向
                        <b class="mono"
                          >{{
                            fmt(
                              ((s.map_pose?.[2] ?? s.pose?.[2]) * 180) /
                                Math.PI,
                              1,
                            )
                          }}°</b
                        ></span
                      >
                    </div></template
                  >
                </div>
              </section>
              <section class="panel teleop">
                <div class="panel-header">
                  <h2>手动控制</h2>
                  <Keyboard :size="17" />
                </div>
                <div class="teleop-body">
                  <div class="control-permission" :class="{ enabled: ours }">
                    <ShieldCheck :size="15" /><span>{{ ownerLabel }}</span
                    ><button
                      @click="enable"
                      :disabled="
                        !canOperate || (!ours && hardwareIssues.length > 0)
                      "
                    >
                      {{ ours ? "结束" : "启用运动" }}
                    </button>
                  </div>
                  <div class="joystick-row">
                    <button
                      class="rotation-button"
                      @pointerdown.prevent="turn(1)"
                      @pointerup="finishManual"
                      @pointerleave="finishManual"
                      @pointercancel="finishManual"
                      :disabled="!canDrive"
                      title="逆时针旋转"
                    >
                      <RotateCcw :size="19" /><kbd>Q</kbd></button
                    ><TeleopPad
                      v-model="joystick"
                      :size="142"
                      :disabled="!canDrive"
                    /><button
                      class="rotation-button"
                      @pointerdown.prevent="turn(-1)"
                      @pointerup="finishManual"
                      @pointerleave="finishManual"
                      @pointercancel="finishManual"
                      :disabled="!canDrive"
                      title="顺时针旋转"
                    >
                      <RotateCw :size="19" /><kbd>E</kbd>
                    </button>
                  </div>
                  <div class="keyboard-hint">
                    <kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd
                    ><span>按住移动 · 松开停止</span>
                  </div>
                  <label class="speed-control"
                    ><span>遥控速度</span
                    ><input
                      type="range"
                      min="0.1"
                      max="1"
                      step="0.05"
                      v-model.number="speedScale"
                      aria-label="遥控速度比例"
                    /><strong class="mono"
                      >{{ Math.round(speedScale * 100) }}%</strong
                    ></label
                  >
                  <p class="subtle-note">
                    指令经过小车限速与雷达避障，失联后不自动恢复运动。
                  </p>
                </div>
              </section>
            </aside>
          </div>
          <div class="bottom-grid">
            <section class="panel">
              <div class="panel-header">
                <h2>{{ page === "navigation" ? "航点任务" : "运行状态" }}</h2>
                <span v-if="page === 'navigation'" class="mono"
                  >{{ waypoints.length }} / 24</span
                ><span v-else class="subtle">{{
                  phaseIssues.length ? "待就绪" : "数据连续"
                }}</span>
              </div>
              <div v-if="page === 'navigation'" class="waypoints">
                <div v-if="!waypoints.length" class="empty-inline">
                  <Route :size="24" /><span
                    >选择“航点”工具，在地图上添加任务点。</span
                  >
                </div>
                <div v-for="(p, i) in waypoints" :key="i" class="waypoint-row">
                  <span class="waypoint-index">{{ i + 1 }}</span
                  ><span class="mono">{{ coordinate(p) }} m</span
                  ><span class="subtle mono"
                    >{{ fmt((p[2] * 180) / Math.PI, 0) }}°</span
                  ><button
                    class="icon-button"
                    @click="waypoints.splice(i, 1)"
                    title="移除航点"
                  >
                    <X :size="14" />
                  </button>
                </div>
                <div v-if="waypoints.length" class="route-actions">
                  <button class="button" @click="waypoints = []">清空</button
                  ><button
                    class="button primary"
                    @click="runRoute"
                    :disabled="executionBlockers.length > 0"
                    :title="executionBlockers.join('；')"
                  >
                    <Play :size="14" />执行航点任务
                  </button>
                </div>
              </div>
              <div v-else class="status-list">
                <div
                  v-for="(row, name) in {
                    hardware: '硬件驱动',
                    map: 'Cartographer',
                    nav: '定位导航',
                    explore: '探索建图',
                    record: '数据录制',
                  }"
                  :key="name"
                >
                  <span
                    ><i
                      class="status-dot"
                      :class="
                        (name === 'map' ? mappingRunning : running(name))
                          ? 'ok'
                          : 'idle'
                      "
                    />{{ row }}</span
                  ><span>{{
                    (name === "map" ? mappingRunning : running(name))
                      ? "运行中"
                      : "未启动"
                  }}</span>
                </div>
              </div>
            </section>
            <section class="panel">
              <div class="panel-header">
                <h2>状态与提示</h2>
                <span
                  class="badge"
                  :class="phaseIssues.length ? 'amber' : 'green'"
                  >{{
                    phaseIssues.length
                      ? phaseIssues.length + " 项待就绪"
                      : "正常"
                  }}</span
                >
              </div>
              <div class="issues-list">
                <p v-for="text in phaseIssues.slice(0, 4)" :key="text">
                  <AlertCircle :size="14" />{{ text }}
                </p>
                <p v-if="!phaseIssues.length">
                  <CheckCircle2 :size="15" />{{
                    page === "navigation"
                      ? "可规划路径；执行前请确认现场并启用运动。"
                      : "雷达与底盘数据连续，可以开始建图。"
                  }}
                </p>
                <p
                  v-if="s.meta?.sensors?.laser?.measured === false"
                  class="calibration-note"
                >
                  雷达高度 {{ fmt(s.meta.sensors.laser.xyz[2], 2) }}m
                  为近似值，水平偏移和朝向仍待核对。
                </p>
              </div>
            </section>
          </div>
        </template>

        <template v-else-if="page === 'maps'">
          <div class="section-toolbar">
            <div>
              <strong>{{ maps.length }}</strong> 张已保存地图<span
                class="dot-separator"
                >·</span
              >来自小车真实工作空间
            </div>
            <button class="button" @click="refreshMaps" :disabled="!connected">
              <RefreshCw :size="15" />刷新列表
            </button>
          </div>
          <div v-if="!maps.length" class="panel empty-library">
            <Map :size="42" />
            <h2>还没有可用地图</h2>
            <p>连接小车后读取地图列表，或完成一次建图并保存。</p>
            <button class="button primary" @click="page = 'mapping'">
              进入建图
            </button>
          </div>
          <div class="map-library">
            <article v-for="m in maps" :key="m.name" class="panel map-card">
              <div class="map-thumbnail">
                <img
                  :src="mapUrl(m.name, m.version)"
                  :alt="m.name + '地图预览'"
                /><span class="badge">{{
                  m.state_available ? "二维栅格 · 可续建" : "二维栅格"
                }}</span>
              </div>
              <div class="map-card-body">
                <h2>{{ m.name }}</h2>
                <p class="mono">
                  {{ fmt(m.width * m.resolution, 1) }} ×
                  {{ fmt(m.height * m.resolution, 1) }} m <span>·</span>
                  {{ fmt(m.resolution, 2) }} m/格
                </p>
                <div class="map-card-actions">
                  <button
                    class="button primary"
                    @click="chooseMap(m.name, true)"
                  >
                    <Route :size="14" />用于导航</button
                  ><button class="button" @click="chooseMap(m.name)">
                    查看</button
                  ><a
                    v-if="!demo"
                    :href="
                      '/api/maps/' + encodeURIComponent(m.name) + '/download'
                    "
                    class="icon-button"
                    title="下载原始地图与续建状态"
                    ><Download :size="17"
                  /></a>
                </div>
              </div>
            </article>
          </div>
        </template>

        <template v-else-if="page === 'monitor'">
          <div class="monitor-summary">
            <div class="panel system-card">
              <div class="metric-label">小车负载<Server :size="17" /></div>
              <strong class="metric-value mono">{{
                fmt(s.meta?.load, 2)
              }}</strong
              ><Sparkline :values="loadHistory" />
            </div>
            <div class="panel system-card">
              <div class="metric-label">系统内存<HardDrive :size="17" /></div>
              <strong class="metric-value smaller mono"
                >{{
                  bytes(
                    Number.isFinite(s.meta?.memory_total) &&
                      Number.isFinite(s.meta?.memory_available)
                      ? s.meta.memory_total - s.meta.memory_available
                      : undefined,
                  )
                }}<small>/ {{ bytes(s.meta?.memory_total) }}</small></strong
              >
              <p>可用 {{ bytes(s.meta?.memory_available) }}</p>
            </div>
            <div class="panel system-card">
              <div class="metric-label">SSH 往返<Wifi :size="17" /></div>
              <strong class="metric-value mono"
                >{{ fmt(s.connection?.latency_ms, 0) }}<small>ms</small></strong
              >
              <p>{{ form.alias }}</p>
            </div>
            <div class="panel system-card">
              <div class="metric-label">运行时长<Clock :size="17" /></div>
              <strong class="metric-value smaller mono">{{
                elapsed(s.meta?.uptime)
              }}</strong>
              <p>{{ s.meta?.hostname || "未连接" }}</p>
            </div>
          </div>
          <div class="monitor-grid">
            <section class="panel">
              <div class="panel-header">
                <h2>传感器与话题</h2>
                <Radio :size="17" />
              </div>
              <table>
                <thead>
                  <tr>
                    <th>话题</th>
                    <th>频率</th>
                    <th>接收延迟</th>
                    <th>状态</th>
                  </tr>
                </thead>
                <tbody>
                  <tr
                    v-for="(label, key) in { scan: '/scan', odom: '/odom' }"
                    :key="key"
                  >
                    <td class="mono">{{ label }}</td>
                    <td class="mono">{{ fmt(sensor(key).hz) }} Hz</td>
                    <td class="mono">
                      {{ fmt(sensor(key).age * 1000, 0) }} ms
                    </td>
                    <td>
                      <span
                        class="badge"
                        :class="sensor(key).healthy ? 'green' : 'amber'"
                        >{{ sensor(key).healthy ? "连续" : "缺失" }}</span
                      >
                    </td>
                  </tr>
                  <tr
                    v-for="(hz, key) in s.topic_rates || {}"
                    v-show="!['scan', 'odom'].includes(key)"
                    :key="key"
                  >
                    <td>{{ key }}</td>
                    <td class="mono">{{ fmt(hz) }} Hz</td>
                    <td>—</td>
                    <td>
                      <span
                        class="status-dot"
                        :class="hz > 0 ? 'ok' : 'idle'"
                      />
                    </td>
                  </tr>
                </tbody>
              </table>
            </section>
            <section class="panel">
              <div class="panel-header">
                <h2>坐标变换 TF</h2>
                <span class="badge cyan"
                  >{{ Object.keys(s.tf || {}).length }} 个坐标系</span
                >
              </div>
              <div class="tf-tree">
                <div v-for="(value, key) in s.tf || {}" :key="key">
                  <span class="mono">{{ value.parent }}</span
                  ><span class="tf-connector" /><strong class="mono">{{
                    key
                  }}</strong
                  ><small v-if="value.rate">{{ fmt(value.rate) }} Hz</small>
                </div>
                <p v-if="!Object.keys(s.tf || {}).length" class="empty-inline">
                  暂无坐标变换，启动硬件后读取实际 TF 树。
                </p>
              </div>
            </section>
          </div>
          <div class="monitor-grid">
            <section class="panel">
              <div class="panel-header">
                <h2>ROS 节点</h2>
                <span class="mono subtle">{{ s.nodes?.length || 0 }}</span>
              </div>
              <div class="node-list">
                <div v-for="node in s.nodes || []" :key="node">
                  <span class="status-dot ok" /><span class="mono">{{
                    node
                  }}</span>
                </div>
                <p v-if="!s.nodes?.length" class="empty-inline">
                  尚未读取到节点
                </p>
              </div>
            </section>
            <section class="panel">
              <div class="panel-header">
                <h2>Nav2 生命周期</h2>
                <Activity :size="17" />
              </div>
              <div class="lifecycle-list">
                <div v-for="(value, name) in s.lifecycle || {}" :key="name">
                  <span class="mono">{{ name }}</span
                  ><span
                    class="badge"
                    :class="value === 'active' ? 'green' : 'neutral'"
                    >{{ value === "unavailable" ? "未启动" : value }}</span
                  >
                </div>
              </div>
            </section>
          </div>
          <section class="panel log-panel">
            <div class="panel-header">
              <h2>运行日志</h2>
              <div class="inline-actions">
                <label class="select-wrap"
                  ><select v-model="logKind" @change="refreshLogs">
                    <option value="hardware">底盘与雷达</option>
                    <option value="map">Cartographer</option>
                    <option value="explore">自主探索</option>
                    <option value="nav">Nav2</option>
                    <option value="record">录制</option>
                    <option value="console">控制台</option>
                    <option value="ssh">SSH 连接</option></select
                  ><ChevronDown :size="14" /></label
                ><button class="button small" @click="refreshLogs">
                  <RefreshCw :size="14" />刷新
                </button>
              </div>
            </div>
            <pre class="log-view">{{
              remoteLogs || "选择日志类型，读取最近的运行输出。"
            }}</pre>
          </section>
        </template>

        <template v-else-if="page === 'records'">
          <section class="panel recording-header">
            <div>
              <div class="eyebrow">ROSBAG2</div>
              <h2>传感器数据录制</h2>
              <p>
                保存扫描、里程计、TF、地图与控制状态，数据留在小车工作空间。
              </p>
            </div>
            <div class="inline-actions">
              <span v-if="running('record')" class="badge red"
                ><span class="record-dot" />录制中</span
              ><button class="button" @click="refreshRecords">
                <RefreshCw :size="15" />刷新</button
              ><button
                class="button primary"
                @click="session('record', running('record') ? 'stop' : 'start')"
                :disabled="!canOperate"
              >
                <Square v-if="running('record')" :size="15" /><Video
                  v-else
                  :size="16"
                />{{ running("record") ? "结束录制" : "开始录制" }}
              </button>
            </div>
          </section>
          <section class="panel">
            <div class="panel-header">
              <h2>已保存录包</h2>
              <span class="subtle">{{ recordings.length }} 条记录</span>
            </div>
            <table v-if="recordings.length">
              <thead>
                <tr>
                  <th>名称</th>
                  <th>时长</th>
                  <th>消息数</th>
                  <th>大小</th>
                  <th>话题</th>
                </tr>
              </thead>
              <tbody>
                <tr v-for="row in recordings" :key="row.path">
                  <td>
                    <strong>{{ row.name }}</strong
                    ><small class="cell-sub">{{ row.path }}</small>
                  </td>
                  <td>{{ elapsed(row.duration) }}</td>
                  <td class="mono">{{ row.messages.toLocaleString() }}</td>
                  <td>{{ bytes(row.size) }}</td>
                  <td>
                    <span class="badge">{{ row.topics.length }} 个话题</span>
                    <details>
                      <summary>查看</summary>
                      <p v-for="topic in row.topics" class="mono small-text">
                        {{ topic.name }} · {{ topic.count }}
                      </p>
                    </details>
                  </td>
                </tr>
              </tbody>
            </table>
            <div v-else class="empty-inline">
              <HardDrive :size="28" /><span>{{
                demo ? "演示模式不创建实车录包。" : "暂无录包，或小车尚未连接。"
              }}</span>
            </div>
          </section>
          <section class="panel">
            <div class="panel-header">
              <h2>控制任务记录</h2>
              <span class="subtle">仅显示实际任务结果</span>
            </div>
            <table v-if="runs.length">
              <thead>
                <tr>
                  <th>任务</th>
                  <th>时间</th>
                  <th>用时</th>
                  <th>结果</th>
                </tr>
              </thead>
              <tbody>
                <tr v-for="run in runs" :key="run.id">
                  <td>
                    {{
                      {
                        exploration: "自主探索",
                        navigate: "单点导航",
                        route: "航点任务",
                        plan: "路径规划",
                        session: "会话管理",
                        save: "保存地图",
                        pose: "设置初始位置",
                      }[run.kind] || run.kind
                    }}
                  </td>
                  <td>
                    {{
                      new Date(run.started * 1000).toLocaleString("zh-CN", {
                        timeZone: "Asia/Shanghai",
                      })
                    }}
                  </td>
                  <td>
                    {{ elapsed((run.ended || run.started) - run.started) }}
                  </td>
                  <td>
                    <span class="badge" :class="run.error ? 'red' : 'green'">{{
                      run.error ? "未完成" : "已完成"
                    }}</span
                    ><small v-if="run.error" class="cell-sub">{{
                      run.error
                    }}</small>
                  </td>
                </tr>
              </tbody>
            </table>
            <div v-else class="empty-inline">
              <ListChecks :size="26" /><span
                >规划、导航和保存任务完成后，将在这里留下记录。</span
              >
            </div>
          </section>
        </template>

        <template v-else-if="page === 'settings'">
          <div class="settings-grid">
            <section class="panel">
              <div class="panel-header">
                <h2>SSH 连接</h2>
                <span class="badge cyan">服务在当前电脑</span>
              </div>
              <div class="settings-form">
                <label
                  >SSH 主机名称<input
                    v-model="form.alias"
                    placeholder="car-190754118"
                /></label>
                <p class="helper">
                  使用本机已有 SSH 配置与密钥，主机指纹由 SSH 校验。
                </p>
                <label
                  >小车 ROS2 工作空间<input
                    v-model="form.workspace"
                    placeholder="/home/epic/ros2_ws" /></label
                ><label
                  >默认遥控速度比例<span class="range-row"
                    ><input
                      type="range"
                      min=".1"
                      max="1"
                      step=".05"
                      v-model.number="speedScale"
                    /><strong class="mono"
                      >{{ Math.round(speedScale * 100) }}%</strong
                    ></span
                  ></label
                ><button
                  class="button primary"
                  @click="applyProfile"
                  :disabled="busy"
                >
                  保存并重新连接</button
                ><button
                  class="button"
                  @click="perform(() => call('disconnect'), '已断开SSH')"
                  :disabled="busy || !connected"
                >
                  断开 SSH
                </button>
                <p class="helper">
                  后台通过 SSH 临时启动 ROS
                  适配器。网页、服务和源码均位于本机，小车无需运行网页服务器。
                </p>
              </div>
            </section>
            <section class="panel">
              <div class="panel-header">
                <h2>当前小车配置</h2>
                <ShieldCheck :size="17" />
              </div>
              <div class="settings-form">
                <div class="config-row">
                  <span>SLAM</span><strong>Cartographer</strong>
                </div>
                <div class="config-row">
                  <span>ROS</span><strong>{{ s.meta?.ros || "Foxy" }}</strong>
                </div>
                <div class="config-row">
                  <span>底盘</span><strong>Bingda · 全向运动</strong>
                </div>
                <div class="config-row">
                  <span>最大合成线速度</span
                  ><strong class="mono"
                    >{{ fmt(limits.max_linear, 2) }} m/s</strong
                  >
                </div>
                <div class="config-row">
                  <span>最大角速度</span
                  ><strong class="mono"
                    >{{ fmt(limits.max_angular, 2) }} rad/s</strong
                  >
                </div>
                <div class="config-row">
                  <span>雷达高度</span
                  ><strong class="mono"
                    >{{ fmt(s.meta?.sensors?.laser?.xyz?.[2], 2) }} m</strong
                  >
                </div>
                <div class="config-row">
                  <span>安装标定</span
                  ><span
                    class="badge"
                    :class="
                      s.meta?.sensors?.laser?.measured ? 'green' : 'amber'
                    "
                    >{{
                      s.meta?.sensors?.laser?.measured
                        ? "已核对"
                        : "近似值 · 待核对"
                    }}</span
                  >
                </div>
                <div class="config-row">
                  <span>界面主题</span
                  ><button class="button small" @click="changeTheme">
                    {{ theme === "light" ? "浅色" : "深色" }}
                  </button>
                </div>
                <p class="helper">
                  参数来自小车配置；遥控速度始终受小车的限速和避障约束。
                </p>
              </div>
            </section>
          </div>
          <section class="panel about-panel">
            <RadarMark :size="43" />
            <div>
              <h2>适用于你的 Cartographer 远程工作台</h2>
              <p>
                界面流程参考 SLAM & AutoNav Console，复用 MIT
                授权的摇杆与栅格几何组件。针对 Foxy、二维 RPLIDAR、SSH
                和现有控制门重新适配。
              </p>
              <a
                href="https://github.com/Leonhart999/slam-autonav-console"
                target="_blank"
                rel="noreferrer"
                >查看参考项目</a
              ><a href="/api/project-download">下载当前项目源码</a>
            </div>
          </section>
        </template>
      </main>
      <footer class="statusbar">
        <span
          ><span class="status-dot" :class="connected ? 'ok' : 'idle'" />{{
            demo
              ? "演示数据，操作均在虚拟小车中执行"
              : connected
                ? "SSH 加密连接 · 真实小车数据"
                : "等待 SSH 连接"
          }}</span
        ><span
          >{{ s.meta?.hostname || "—" }}<span class="dot-separator">·</span>ROS
          {{ s.meta?.ros || "Foxy"
          }}<span class="dot-separator">·</span>Cartographer</span
        ><span class="mono">v1.0.0</span>
      </footer>
    </div>
    <div v-if="tasksOpen" class="drawer-scrim" @click.self="tasksOpen = false">
      <aside class="task-drawer">
        <div class="panel-header">
          <h2>任务与事件</h2>
          <button
            class="icon-button"
            @click="tasksOpen = false"
            title="关闭任务抽屉"
          >
            <X :size="20" />
          </button>
        </div>
        <div class="task-content">
          <div v-if="currentTask" class="task-card">
            <span
              class="badge"
              :class="
                currentTask.running
                  ? 'cyan'
                  : currentTask.error
                    ? 'red'
                    : 'green'
              "
              ><LoaderCircle
                v-if="currentTask.running"
                class="spin"
                :size="12"
              />{{
                currentTask.running
                  ? "运行中"
                  : currentTask.error
                    ? "未完成"
                    : "已完成"
              }}</span
            >
            <h3>
              {{
                {
                  exploration: "自主探索",
                  navigate: "单点导航",
                  route: "航点导航",
                  plan: "路径规划",
                  session: "会话管理",
                  save: "保存地图",
                  pose: "设置初始位置",
                }[currentTask.kind] || currentTask.kind
              }}
            </h3>
            <p v-if="currentTask.total">
              航点 {{ currentTask.current }} / {{ currentTask.total }}
            </p>
            <p>
              {{
                currentTask.error
                  ? currentTask.result?.message || currentTask.error
                  : currentTask.result?.message ||
                    currentTask.result?.result ||
                    "等待任务结果"
              }}
            </p>
            <p
              v-if="Number.isFinite(currentTask.result?.remaining_distance)"
              class="mono"
            >
              剩余位置 {{ fmt(currentTask.result.remaining_distance, 3) }} 米
            </p>
            <p
              v-if="Number.isFinite(currentTask.result?.remaining_yaw_error)"
              class="mono"
            >
              朝向差
              {{
                fmt(
                  (Math.abs(currentTask.result.remaining_yaw_error) * 180) /
                    Math.PI,
                  1,
                )
              }}°
            </p>
            <details
              v-if="
                currentTask.error && currentTask.result?.nav2_errors?.length
              "
            >
              <summary>Nav2 原始错误</summary>
              <p
                v-for="(entry, index) in currentTask.result.nav2_errors"
                :key="index"
              >
                {{ entry.node }}：{{ entry.message }}
              </p>
            </details>
          </div>
          <div v-else class="empty-inline">当前没有控制任务</div>
          <h3 class="event-title">最近事件</h3>
          <div
            v-for="event in [...(s.events || [])].reverse()"
            class="event-row"
          >
            <span>{{
              new Date(event.time * 1000).toLocaleTimeString("zh-CN", {
                timeZone: "Asia/Shanghai",
                hour12: false,
              })
            }}</span>
            <p>{{ event.message }}</p>
          </div>
        </div>
      </aside>
    </div>
    <div v-if="saveOpen" class="modal-scrim" @click.self="saveOpen = false">
      <section class="modal">
        <div class="panel-header">
          <h2>保存地图</h2>
          <button class="icon-button" @click="saveOpen = false">
            <X :size="19" />
          </button>
        </div>
        <div class="settings-form">
          <p>同时保存导航用栅格地图和 Cartographer 续建状态。</p>
          <label
            >地图名称<input
              v-model="saveName"
              placeholder="例如 room_20261209"
              @keydown.enter="saveMap" /></label
          ><small class="subtle"
            >使用字母、数字、下划线或短横线；同名地图不会被覆盖。</small
          ><button
            class="button primary full"
            @click="saveMap"
            :disabled="busy"
          >
            <Save :size="16" />保存
          </button>
        </div>
      </section>
    </div>
    <div class="toast-stack">
      <div
        v-for="message in messages"
        :key="message.id"
        class="toast"
        :class="message.tone"
      >
        <AlertCircle v-if="message.tone === 'error'" :size="18" /><CheckCircle2
          v-else
          :size="18"
        /><span>{{ message.text }}</span
        ><button
          @click="messages = messages.filter((m) => m.id !== message.id)"
        >
          <X :size="14" />
        </button>
      </div>
    </div>
  </div>
</template>
