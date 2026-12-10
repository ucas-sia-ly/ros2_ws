// A held key / pointer owns one short manual-control lease.
import { ref, watch, onMounted, onBeforeUnmount } from "vue";

export function useTeleop({
  canDrive,
  ours,
  connected,
  limits,
  speedScale,
  notify,
  call,
  client,
  park,
}) {
  const joystick = ref({ x: 0, y: 0 });
  let manualActive = false,
    manualStarting = false,
    epoch = 0,
    desired = [0, 0, 0],
    requestBusy = false;
  const held = new Set();
  function clearManualLocal() {
    epoch++;
    desired = [0, 0, 0];
    held.clear();
    if (joystick.value.x || joystick.value.y) joystick.value = { x: 0, y: 0 };
    manualActive = false;
  }
  async function finishManual() {
    clearManualLocal();
    try {
      if (ours.value && connected.value)
        await call("manual", { client, action: "stop" }, 4000);
    } catch {}
  }
  async function requestManual(vector) {
    desired = vector;
    if (!vector.some((v) => Math.abs(v) > 0.00001)) {
      await finishManual();
      return;
    }
    if (!canDrive.value) {
      desired = [0, 0, 0];
      return;
    }
    if (!manualActive && !manualStarting) {
      const token = ++epoch;
      manualStarting = true;
      try {
        await call("manual", { client, action: "start" }, 6000);
        if (token !== epoch || !desired.some(Boolean)) {
          await call("manual", { client, action: "stop" });
          return;
        }
        manualActive = true;
      } catch (error) {
        desired = [0, 0, 0];
        notify(error.message, "error");
      } finally {
        manualStarting = false;
      }
    }
  }
  function keysVector() {
    const x = (held.has("w") ? 1 : 0) - (held.has("s") ? 1 : 0),
      y = (held.has("a") ? 1 : 0) - (held.has("d") ? 1 : 0),
      z = (held.has("q") ? 1 : 0) - (held.has("e") ? 1 : 0);
    return [
      x * (limits.value.teleop_linear || 0.1) * speedScale.value,
      y * (limits.value.teleop_lateral || 0.08) * speedScale.value,
      z * (limits.value.teleop_angular || 0.25) * speedScale.value,
    ];
  }
  function keydown(event) {
    if (
      ["INPUT", "TEXTAREA", "SELECT"].includes(event.target?.tagName) ||
      event.target?.isContentEditable
    )
      return;
    const key = event.key.toLowerCase();
    if (key === " " || key === "escape") {
      event.preventDefault();
      park();
      return;
    }
    if (!"wasdqe".includes(key) || key.length !== 1 || !canDrive.value) return;
    event.preventDefault();
    held.add(key);
    requestManual(keysVector());
  }
  function keyup(event) {
    const key = event.key.toLowerCase();
    if (held.delete(key)) {
      event.preventDefault();
      requestManual(keysVector());
    }
  }
  function turn(direction) {
    requestManual([
      0,
      0,
      direction * (limits.value.teleop_angular || 0.25) * speedScale.value,
    ]);
  }
  watch(
    joystick,
    (v) => {
      if (Math.hypot(v.x, v.y) > 0.01)
        requestManual([
          v.y * (limits.value.teleop_linear || 0.1) * speedScale.value,
          -v.x * (limits.value.teleop_lateral || 0.08) * speedScale.value,
          0,
        ]);
      else if (
        !held.size &&
        (manualActive || manualStarting || desired.some(Boolean))
      )
        finishManual();
    },
    { deep: true },
  );

  async function tick() {
    if (
      manualActive &&
      desired.some(Boolean) &&
      !requestBusy &&
      canDrive.value
    ) {
      requestBusy = true;
      try {
        await call(
          "manual",
          { client, action: "command", value: desired },
          1200,
        );
      } catch (error) {
        clearManualLocal();
        notify(error.message, "error");
      } finally {
        requestBusy = false;
      }
    }
  }
  function visibilityChanged() {
    if (document.hidden) finishManual();
  }
  onMounted(() => {
    document.addEventListener("keydown", keydown);
    document.addEventListener("keyup", keyup);
    window.addEventListener("blur", finishManual);
    document.addEventListener("visibilitychange", visibilityChanged);
  });
  onBeforeUnmount(() => {
    finishManual();
    document.removeEventListener("keydown", keydown);
    document.removeEventListener("keyup", keyup);
    window.removeEventListener("blur", finishManual);
    document.removeEventListener("visibilitychange", visibilityChanged);
  });
  return { joystick, finishManual, clearManualLocal, turn, tick };
}
