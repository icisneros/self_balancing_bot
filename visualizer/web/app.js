import { createScene } from "./scene.js";
import { createTimeline } from "./timeline.js";
import { createGuide } from "./verify.js";

const $ = id => document.getElementById(id);
const POSE = 1, FRESH = 2, JOG = 4, SHIELD = 8, FAULT = 16, UPRIGHT = 32;
const READY = POSE | FRESH | JOG | SHIELD | UPRIGHT;
const COUNTS_PER_TURN = 48 * 34.014;
const MAX_AGE_MS = 250;
const LIMIT = 30;
const SPAN = 12000;
const fmt = (x, digits = 1) => (Math.abs(x) < .5 * 10 ** -digits ? 0 : x).toFixed(digits);
let scene;
try {
  scene = createScene($("scene"), $("scene-message"));
} catch {
  $("scene-message").textContent = "WebGL 2 is required to display the CAD assembly.";
}
let token;
let state;
let lastUpdate = 0;
let previousMs = null;
let revision = null;
let traceSession = null;
let cursor = 0;
let heading = 0;
let wheelZero = [0, 0];
let wheelSnap = true;
let history = [];
let armed = false;
let sending = false;
let busyUntil = 0;
let notice = "";
let noticeUntil = 0;
const timeline = createTimeline();
const guide = createGuide(() => applyMotorState());

function euler([x, y, z, w]) {
  return [
    Math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)),
    Math.asin(Math.max(-1, Math.min(1, 2*(w*y - z*x)))),
    Math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)),
  ];
}

function rotateHeading([x, y, z, w], angle) {
  const s = Math.sin(angle/2), c = Math.cos(angle/2);
  return [c*x - s*y, c*y + s*x, c*z + s*w, c*w - s*z];
}

function degrees(value) {
  return value * 180 / Math.PI;
}

async function get(path) {
  const response = await fetch(path, { cache: "no-store" });
  if (!response.ok) throw new Error("Local bridge unavailable.");
  return response.json();
}

async function post(path, body, keepalive = false) {
  if (!token) throw new Error("Local bridge is still connecting.");
  const response = await fetch(path, {
    method: "POST", headers: { "Content-Type": "application/json", "X-Bench-Token": token },
    body: JSON.stringify(body), keepalive,
  });
  if (!response.ok) {
    const data = await response.json().catch(() => ({}));
    throw new Error(data.error || "The local bridge rejected the request.");
  }
}

async function refreshPorts(preferred = $("source").value) {
  const data = await get("/api/ports");
  token = data.token;
  const options = [new Option("Demo", "")];
  for (const { device, name } of data.ports) {
    options.push(new Option(device.replace("/dev/cu.", ""), device));
    options.at(-1).title = name;
  }
  if (state?.port && !data.ports.some(p => p.device === state.port)) {
    options.push(new Option(state.port, state.port));
  }
  $("source").replaceChildren(...options);
  $("source").value = options.some(option => option.value === preferred) ? preferred : "";
  updateConnectionButton();
  return data.ports;
}

function showNotice(message) {
  notice = message;
  noticeUntil = performance.now() + 3400;
  $("motor-note").textContent = message;
}

function fresh() {
  return state?.sample && state.age_ms !== null &&
    state.age_ms + performance.now() - lastUpdate < MAX_AGE_MS;
}

function jogReady() {
  return !guide.capturing() && token && fresh() && state.host_jog && (state.sample.flags & READY) === READY &&
    !(state.sample.flags & FAULT) && !state.sample.imu_errors;
}

function applyMotorState() {
  const sample = state?.sample;
  const ready = jogReady();
  const active = sample?.applied.some(Boolean) && fresh();
  const busy = sending || performance.now() < busyUntil || active;
  if (!ready) armed = false;
  $("arm").disabled = !ready || sending;
  $("arm").textContent = armed ? "Disarm" : "Arm jog";
  $("reverse").disabled = $("forward").disabled = !ready || !armed || busy;
  $("stop").disabled = !token || !state?.host_jog || (state.source === "usb" && !state.connected);
  $("motor-state").textContent = !state?.host_jog ? "USB OUTPUT DISABLED"
    : sample?.flags & FAULT ? "SHIELD FAULT"
    : active ? sample.applied.map(value => fmt(value, 0) + "%").join(" / ")
    : armed ? "ARMED" : "DISARMED";
  let note = "One 350 ms pulse per click.";
  if (!state?.host_jog) note = "Start the bridge with USB jog enabled to use the fixture.";
  else if (state?.source === "usb" && !state.connected) note = "Connect the J26 serial port.";
  else if (state?.source === "usb" && !fresh()) note = "Waiting for current FRDM telemetry.";
  else if (sample?.flags & FAULT) note = "Use the fixture’s VM cutoff. Check shield communication.";
  else if (sample?.imu_errors) note = "IMU communication fault. Check the controller before restarting.";
  else if (sample && !(sample.flags & POSE)) note = "Hold the robot still for gyro calibration.";
  else if (sample && !(sample.flags & FRESH)) note = "Waiting for fresh IMU samples.";
  else if (sample && !(sample.flags & JOG)) note = "The loaded firmware is in observation mode.";
  else if (sample && !(sample.flags & SHIELD)) note = "The motor shield is unavailable.";
  else if (sample && !(sample.flags & UPRIGHT)) note = "Place the robot upright before arming.";
  else if (state?.source === "usb" && !armed) note = "Restrain the robot and check the VM cutoff before arming.";
  $("motor-note").textContent = performance.now() < noticeUntil ? notice : note;
}

function linkStatus(label, kind) {
  const indicator = $("link-state");
  if (indicator.dataset.label === label) return;
  indicator.dataset.label = label;
  indicator.dataset.kind = kind;
  indicator.replaceChildren(document.createElement("i"), " " + label);
}

function render() {
  const sample = state?.sample;
  const live = fresh();
  const poseValid = live && (sample.flags & (POSE | FRESH)) === (POSE | FRESH);
  if (state?.source === "demo" && live) linkStatus("Demo mode", "demo");
  else if (state?.source === "usb" && live) linkStatus("USB live", "live");
  else if (state?.connected) linkStatus("Awaiting frames", "fault");
  else linkStatus("Offline", "fault");

  $("sample-status").textContent = state?.error || (live
    ? `${state.source === "demo" ? "Synthetic" : "FRDM-K64F · J26"} · ${Math.round(state.age_ms)} ms old`
    : state?.connected ? "Waiting for bench firmware on UART0" : "Waiting for frames");
  $("zero-heading").disabled = !poseValid;
  $("zero-wheels").disabled = !live;

  if (poseValid) {
    const q = rotateHeading(sample.q, -heading);
    const angles = euler(q).map(degrees);
    for (const [i, id] of ["roll", "pitch", "yaw"].entries()) $(id).textContent = fmt(angles[i]) + "°";
    scene?.pose(q);
    if (sample.ms !== previousMs) {
      history.push({ ms: sample.ms, angles });
      history = history.filter(entry => sample.ms - entry.ms <= SPAN);
      previousMs = sample.ms;
      plot();
    }
  } else {
    for (const id of ["roll", "pitch", "yaw"]) $(id).textContent = "—";
  }

  if (live) {
    const counts = sample.turn_counts.map((count, i) => count - wheelZero[i]);
    scene?.wheels(counts.map(count => count / COUNTS_PER_TURN), wheelSnap);
    wheelSnap = false;
    for (const [i, side] of ["left", "right"].entries()) {
      $(side + "-rpm").textContent = fmt(sample.rpm[i]);
      $(side + "-count").textContent = counts[i].toLocaleString() + " counts";
      $(side + "-count").title = "Raw signed count: " + sample.counts[i].toLocaleString();
    }
    $("accel").textContent = sample.accel.map(value => fmt(value / 4096, 3)).join(" / ");
    $("gyro").textContent = sample.gyro.map(value => fmt(value / 16)).join(" / ");
    $("invalid").textContent = sample.invalid.join(" / ");
    $("errors").textContent = sample.imu_errors + " / " + state.bad_frames;
    $("poll-gap").textContent = fmt(sample.poll_us);
  } else {
    for (const id of ["left-rpm", "right-rpm", "accel", "gyro", "invalid", "errors", "poll-gap"])
      $(id).textContent = "—";
    for (const id of ["left-count", "right-count"]) $(id).textContent = "— counts";
  }
  applyMotorState();
  updateConnectionButton();
}

function plot() {
  const canvas = $("history");
  const ctx = canvas.getContext("2d");
  const width = canvas.clientWidth, height = canvas.clientHeight;
  const scale = window.devicePixelRatio || 1;
  if (!width || !height) return;
  canvas.width = Math.round(width*scale);
  canvas.height = Math.round(height*scale);
  ctx.scale(scale, scale);
  ctx.strokeStyle = "#e4e6da";
  ctx.beginPath();
  for (const y of [1, height/2, height - 1]) {
    ctx.moveTo(0, y);
    ctx.lineTo(width, y);
  }
  ctx.stroke();
  if (!history.length) return;
  const t = history.at(-1).ms;
  const range = Math.max(20, ...history.flatMap(point => point.angles.map(Math.abs))) * 1.12;
  const toX = ms => width * (1 - (t - ms)/SPAN);
  const toY = value => height/2 * (1 - value/range);
  ["#c76956", "#648841", "#5a7cc4"].forEach((color, axis) => {
    ctx.beginPath();
    ctx.lineWidth = 1.5;
    ctx.strokeStyle = color;
    let last = null;
    for (const point of history) {
      const x = toX(point.ms), y = toY(point.angles[axis]);
      if (!last || point.ms - last.ms > 250 || Math.abs(point.angles[axis] - last.angles[axis]) > 180) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }
      last = point;
    }
    ctx.stroke();
  });
}

function resetReference() {
  heading = 0;
  wheelZero = [0, 0];
  wheelSnap = true;
  previousMs = null;
  history = [];
  plot();
  scene?.pose([0, 0, 0, 1]);
  scene?.wheels([0, 0], true);
  armed = false;
  busyUntil = 0;
  noticeUntil = 0;
}

async function poll() {
  try {
    state = await get("/api/state?after=" + cursor);
    lastUpdate = performance.now();
    if (state.revision !== revision || state.trace.session !== traceSession) {
      revision = state.revision;
      traceSession = state.trace.session;
      resetReference();
      timeline.reset();
      guide.reset();
      refreshPorts(state.port || "").catch(() => {});
    }
    cursor = state.trace.cursor;
    timeline.update(state.trace);
    guide.update(state, state.trace.records.filter(entry => entry.kind === "sample").map(entry => entry.sample),
      Boolean(fresh()), armed || sending);
  } catch {
    state = null;
    revision = null;
    cursor = 0;
    armed = false;
    guide.update(null, [], false, false);
  }
  render();
  setTimeout(poll, 38);
}

$("connect").addEventListener("click", async () => {
  $("connect").disabled = true;
  try {
    let port = $("source").value;
    const available = await refreshPorts(port);
    if (state?.source === "usb" && port === state.port && state.connected) {
      port = null;
    } else if (!port && state?.source !== "usb") {
      if (available.length === 1) port = available[0].device;
      else if (!available.length) throw new Error("No USB serial ports found. Connect the FRDM-K64F at J26.");
      else throw new Error("Select the OpenSDA serial port.");
    }
    armed = false;
    await post("/api/source", { port: port || null });
    if (!port) $("source").value = "";
  } catch (error) {
    showNotice(error.message);
  } finally {
    $("connect").disabled = false;
  }
});

function updateConnectionButton() {
  const selected = $("source").value;
  $("connect").textContent = state?.source === "usb" && state.connected
    ? !selected ? "Use demo" : selected === state.port ? "Disconnect USB" : "Switch port"
    : "Connect USB";
}
$("source").addEventListener("change", updateConnectionButton);
setInterval(() => refreshPorts().catch(() => {}), 4000);

$("zero-heading").addEventListener("click", () => {
  if (!fresh()) return;
  heading = euler(state.sample.q)[2];
  history = [];
  previousMs = null;
  render();
});
$("zero-wheels").addEventListener("click", () => {
  if (!fresh()) return;
  wheelZero = [...state.sample.turn_counts];
  wheelSnap = true;
  render();
});
$("axes").addEventListener("click", () => {
  const enabled = $("axes").getAttribute("aria-pressed") !== "true";
  $("axes").setAttribute("aria-pressed", String(enabled));
  scene?.axes(enabled);
});
const cameras = document.querySelectorAll("[data-view]");
for (const button of cameras) button.addEventListener("click", () => {
  scene?.view(button.dataset.view);
  for (const camera of cameras) {
    camera.classList.toggle("active", camera === button);
    camera.setAttribute("aria-pressed", String(camera === button));
  }
});

$("arm").addEventListener("click", () => {
  if (armed) stop();
  else if (jogReady()) {
    armed = true;
    noticeUntil = 0;
    applyMotorState();
  }
  guide.update(state, [], Boolean(fresh()), armed || sending);
});

async function jog(direction) {
  if (!armed || !jogReady() || sending) return;
  if (!$("duty").reportValidity()) return;
  const duty = $("duty").valueAsNumber;
  if (!Number.isInteger(duty) || duty < 1 || duty > LIMIT) return;
  sending = true;
  busyUntil = performance.now() + 700;
  showNotice("Sending jog…");
  applyMotorState();
  guide.update(state, [], Boolean(fresh()), true);
  try {
    await post("/api/motor", { motors: Number($("motors").value), duty: direction*duty });
    noticeUntil = 0;
  } catch (error) {
    armed = false;
    showNotice(error.message);
  } finally {
    sending = false;
    applyMotorState();
  }
}

function stop() {
  armed = false;
  busyUntil = performance.now() + 700;
  applyMotorState();
  guide.update(state, [], Boolean(fresh()), false);
  post("/api/motor", { motors: 0, duty: 0 }, true).catch(error => showNotice(error.message));
}
$("reverse").addEventListener("click", () => jog(-1));
$("forward").addEventListener("click", () => jog(1));
$("stop").addEventListener("click", stop);
document.addEventListener("keydown", event => {
  if (event.key === "Escape" && armed) stop();
});
document.addEventListener("visibilitychange", () => {
  if (document.hidden && armed) stop();
});
window.addEventListener("pagehide", () => { if (armed) stop(); });
new ResizeObserver(plot).observe($("history"));
refreshPorts().catch(() => {});
poll();
