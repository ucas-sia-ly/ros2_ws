import { shallowRef, ref } from "vue";
export const state = shallowRef({
  connection: { connected: false, error: "正在连接本地服务" },
  sensors: {},
  sessions: {},
  blockers: [],
});
export const ready = ref(false);
export const demo = new URLSearchParams(location.search).get("demo") === "1";
export const client =
  sessionStorage.getItem("car-console-client") ||
  crypto.randomUUID().replaceAll("-", "");
sessionStorage.setItem("car-console-client", client);
export let bootstrap = {};
let socket,
  sequence = 0,
  reconnect,
  heartbeat;
const pending = new Map();
export async function initialize() {
  bootstrap = await fetch("/api/bootstrap").then((r) => r.json());
  openSocket();
}
function openSocket() {
  socket = new WebSocket(
    `${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws?token=${encodeURIComponent(bootstrap.token)}&demo=${demo ? 1 : 0}`,
  );
  socket.onopen = () => {
    ready.value = true;
    clearInterval(heartbeat);
    heartbeat = setInterval(
      () => call("heartbeat", { client }, 2500).catch(() => {}),
      500,
    );
  };
  socket.onmessage = (event) => {
    const data = JSON.parse(event.data);
    if (data.type === "state") {
      state.value = data.data;
      return;
    }
    const item = pending.get(data.id);
    if (!item) return;
    clearTimeout(item.timer);
    pending.delete(data.id);
    data.error ? item.reject(new Error(data.error)) : item.resolve(data.result);
  };
  socket.onclose = () => {
    ready.value = false;
    state.value = {
      ...state.value,
      connection: { connected: false, error: "本地服务连接已断开" },
      sensors: {},
      laser: [],
      pose: null,
    };
    clearInterval(heartbeat);
    for (const item of pending.values()) {
      clearTimeout(item.timer);
      item.reject(new Error("本地服务连接已断开"));
    }
    pending.clear();
    clearTimeout(reconnect);
    reconnect = setTimeout(reconnectSocket, 2000);
  };
}
// A restarted local service has a new token; obtain it before reopening the socket.
async function reconnectSocket() {
  try {
    const response = await fetch("/api/bootstrap");
    if (!response.ok) throw new Error("本机服务尚未就绪");
    bootstrap = await response.json();
    openSocket();
  } catch {
    reconnect = setTimeout(reconnectSocket, 2000);
  }
}
export function call(method, params = {}, timeout = 25000) {
  return new Promise((resolve, reject) => {
    if (socket?.readyState !== WebSocket.OPEN) {
      reject(new Error("本地服务未连接"));
      return;
    }
    const id = ++sequence;
    const timer = setTimeout(() => {
      pending.delete(id);
      reject(new Error("操作等待超时"));
    }, timeout);
    pending.set(id, { resolve, reject, timer });
    socket.send(JSON.stringify({ id, method, params }));
  });
}
export function job(kind, data = {}) {
  return call("job", { kind, data, client });
}
export function mapUrl(name, version = "") {
  return `/api/maps/${encodeURIComponent(name)}/image?demo_mode=${demo}&v=${encodeURIComponent(version)}`;
}
