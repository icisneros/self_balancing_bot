const COUNTS_PER_TURN = 48 * 34.014;
const POSE_READY = 3;
const AXES = ["X", "Y", "Z"];
const STEPS = [
  { name: "Upright reference", action: "Capture reference", instruction: "Hold the robot upright and still. Expect the firmware to report level and raw gravity to align with one sensor axis." },
  { name: "Forward tilt", axis: 1, action: "Start capture", instruction: "Hold the chassis upright and start capture. Lean the top forward 15–30°, hold still, then evaluate. Expect positive pitch (+Y)." },
  { name: "Right tilt", axis: 0, action: "Start capture", instruction: "Return upright and start capture. Lean the top to the robot’s right 15–30°, hold still, then evaluate. Expect positive roll (+X)." },
  { name: "Left yaw", axis: 2, action: "Start capture", instruction: "Return upright and start capture. Turn the nose left 15–30° without leaning, hold still, then evaluate. Expect positive yaw (+Z)." },
  { name: "M1 · Left wheel", wheel: 0, action: "Start capture", instruction: "With drive power off and both wheels still, start capture. Hand-turn the robot’s left wheel one revolution forward and hold. Expect about +1,633 counts on M1 and near zero on M2." },
  { name: "M2 · Right wheel", wheel: 1, action: "Start capture", instruction: "With drive power off and both wheels still, start capture. Hand-turn the robot’s right wheel one revolution forward and hold. Expect about +1,633 counts on M2 and near zero on M1." },
];

const difference = (end, start) => end.map((value, i) => value - start[i]);
const signed = (value, digits = 0) => (value > 0 ? "+" : "") + value.toFixed(digits);
const vector = (values, digits) => values.map(value => signed(value, digits)).join(" / ");
const average = (frames, key) => [0, 1, 2].map(i =>
  frames.reduce((sum, frame) => sum + frame[key][i], 0) / frames.length);
const length = v => Math.hypot(...v);
const radiansToDegrees = 180 / Math.PI;

function relativeRotation(a, b) {
  const [x, y, z, w] = a;
  const [u, v, s, t] = b;
  // Conjugate of the starting body-to-world quaternion times the end rotation.
  const delta = [w*u - x*t - y*s + z*v, w*v - y*t - z*u + x*s, w*s - z*t - x*v + y*u];
  const dot = w*t + x*u + y*v + z*s;
  const norm = length(delta);
  if (norm < 1e-7) return [0, 0, 0];
  const factor = 2 * Math.atan2(norm, Math.abs(dot)) * radiansToDegrees * (dot < 0 ? -1 : 1) / norm;
  return delta.map(value => value * factor);
}

function dominant(values, minimum, ratio = 1.8) {
  const order = [0, 1, 2].sort((a, b) => Math.abs(values[b]) - Math.abs(values[a]));
  const [axis, secondary] = order;
  const peak = values[axis];
  return Math.abs(peak) >= minimum && Math.abs(peak) >= Math.abs(values[secondary])*ratio
    ? (axis + 1)*Math.sign(peak) : 0;
}

function integrateGyro(frames, bias, start) {
  const delta = [0, 0, 0];
  let previous = start;
  for (const frame of frames) {
    const dt = (frame.ms - previous.ms) / 1000;
    for (let i = 0; i < 3; i++) delta[i] += ((frame.gyro[i] + previous.gyro[i])/2 - bias[i])*dt/16;
    previous = frame;
  }
  return delta;
}

function steady(frames) {
  if (frames.length < 5 || frames.at(-1).ms - frames[0].ms < 140) return false;
  const motion = frames.map(frame => length(frame.gyro) / 16);
  return motion.every(speed => speed < 8);
}

export function evaluateCheck(index, before, capture) {
  const step = STEPS[index];
  const starting = before.at(-1), last = capture.at(-1) || starting;
  const end = capture.length ? capture.filter(frame => last.ms - frame.ms <= 230) : before;
  const inconclusive = detail => ({ status: "Inconclusive", detail });
  if (!starting || (index !== 0 && (!capture.length || last.ms - starting.ms < 420)))
    return inconclusive("Allow time to perform the motion and hold it before evaluating.");
  const frames = [...before, ...capture];
  if (frames.some((frame, i) => i && frame.ms - frames[i - 1].ms > 150))
    return inconclusive("A telemetry gap interrupted this capture. Repeat the check.");
  if (frames.some(frame => frame.applied.some(Boolean) || frame.flags & 16))
    return inconclusive("Drive output or a shield fault was reported. Check the fixture before repeating.");

  if ("wheel" in step) {
    const i = step.wheel, other = 1 - i;
    const delta = difference(last.turn_counts, starting.turn_counts);
    const rawSign = Math.sign(delta[i]) * starting.signs[i];
    const magnitude = Math.abs(delta[i]);
    const invalid = difference(last.invalid, starting.invalid);
    const detail = `M1 / M2: ${vector(delta)} counts. Invalid transitions: ${invalid.join(" / ")}.`;
    if (invalid.some(Boolean)) return inconclusive(detail + " Repeat with clean encoder transitions.");
    if (Math.abs(delta[other]) > 45) return { status: "Mismatch", detail: detail + " The other channel moved. Check wheel selection and wiring." };
    if (Math.abs(magnitude - COUNTS_PER_TURN) > .15*COUNTS_PER_TURN)
      return inconclusive(detail + " Repeat with one full output-shaft revolution.");
    return { status: delta[i] > 0 ? "Matches" : "Mismatch", detail, encoder: rawSign };
  }

  if (frames.some(frame => (frame.flags & POSE_READY) !== POSE_READY))
    return inconclusive("Current fused IMU samples are required for this check.");
  if (!steady(before) || !steady(end))
    return inconclusive("Hold still at the beginning and end of the motion, then repeat.");
  const startAccel = average(before, "accel").map(value => value / 4096);
  const endAccel = average(end, "accel").map(value => value / 4096);
  if ([startAccel, endAccel].some(a => Math.abs(length(a) - 1) > .15))
    return inconclusive("Gravity was outside the expected range. Keep the chassis still at both endpoints.");

  if (index === 0) {
    const [x, y] = starting.q;
    const tilt = Math.acos(Math.max(-1, 1 - 2*(x*x + y*y))) * radiansToDegrees;
    const accel = dominant(startAccel, .75);
    return { status: !accel ? "Inconclusive" : tilt <= 12 ? "Matches" : "Mismatch",
      detail: `Reported tilt from vertical: ${tilt.toFixed(1)}°. Raw gravity X / Y / Z: ${vector(startAccel, 2)} g.`,
      accel };
  }

  const motion = relativeRotation(starting.q, last.q);
  const gyro = integrateGyro(capture, average(before, "gyro"), starting);
  const gyroAxis = dominant(gyro, 8);
  const reportedAxis = dominant(motion, 8);
  const gravityDelta = difference(endAccel, startAccel);
  const gravityAxis = step.axis === 2 ? 0 : dominant(gravityDelta, .16);
  // An intended forward tilt moves measured up toward -X. A right lean moves it toward +Y.
  const accel = step.axis === 1 ? -gravityAxis : gravityAxis;
  const detail = `Reported X / Y / Z rotation: ${vector(motion, 1)}°. Raw gyro X / Y / Z travel: ${vector(gyro, 1)}°.`;
  if (!gyroAxis || (!gravityAxis && step.axis !== 2) || !reportedAxis) {
    return { status: "Inconclusive", detail: detail + " Repeat with a clear motion about just the prompted axis.",
      gyro: gyroAxis, accel };
  }
  return { status: reportedAxis === step.axis + 1 ? "Matches" : "Mismatch", detail, gyro: gyroAxis, accel };
}

function demoCheck(index) {
  const step = STEPS[index];
  const motion = Math.PI / 9;
  const raw = ([x, y, z]) => [-y, -z, x];
  const frames = Array.from({ length: 71 }, (_, i) => {
    const ms = i * 20;
    const progress = Math.max(0, Math.min(1, (ms - 320)/780));
    const angle = progress * motion;
    const rate = progress > 0 && progress < 1 ? motion / .78 : 0;
    const q = [0, 0, 0, Math.cos(angle/2)];
    const gyro = [0, 0, 0];
    if (step.axis !== undefined) {
      q[step.axis] = Math.sin(angle/2);
      gyro[step.axis] = rate;
    } else {
      q[3] = 1;
    }
    const [x, y, z, w] = q;
    const accel = [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
    return { ms, q, gyro: raw(gyro).map(value => Math.round(value*radiansToDegrees*16)),
      accel: raw(accel).map(value => Math.round(value*4096)), flags: POSE_READY, applied: [0, 0],
      turn_counts: [0, 1].map(i => i === step.wheel ? Math.round(progress*COUNTS_PER_TURN) : 0),
      signs: [1, -1], invalid: [0, 0] };
  });
  return evaluateCheck(index, frames.slice(0, 12), index === 0 ? [] : frames.slice(12));
}

function mapping(axes) {
  if (axes.some(value => !value)) return { status: "incomplete" };
  const abs = axes.map(Math.abs);
  const determinant = axes.reduce((sign, value) => sign*Math.sign(value), 1) *
    (abs[0] > abs[1] ? -1 : 1) * (abs[0] > abs[2] ? -1 : 1) * (abs[1] > abs[2] ? -1 : 1);
  return new Set(abs).size === 3 && determinant > 0
    ? { status: "ready", axes } : { status: "conflict" };
}

export function createGuide(onCaptureChange) {
  const $ = id => document.getElementById(id);
  const action = $("check-action");
  const buttons = [];
  let selected = 0;
  let results = [];
  let baseline = [];
  let capture = null;
  let bridge = null;
  let message = "";

  for (const [index, step] of STEPS.entries()) {
    const button = document.createElement("button");
    button.type = "button";
    const label = document.createElement("span");
    const status = document.createElement("small");
    label.textContent = step.name;
    button.append(label, status);
    button.addEventListener("click", () => {
      selected = index;
      message = "";
      render();
    });
    $("check-steps").append(button);
    buttons.push({ button, status });
  }

  function canCapture() {
    if (!bridge?.ready || bridge.armed) return false;
    if (bridge.source === "demo") return true;
    if (baseline.some(frame => frame.applied.some(Boolean) || frame.flags & 16)) return false;
    return baseline.length >= 5 && baseline.at(-1).ms - baseline[0].ms >= 140 &&
      ("wheel" in STEPS[selected] || (baseline.at(-1).flags & POSE_READY) === POSE_READY);
  }

  function syncControls() {
    action.disabled = capture ? !bridge?.ready || !capture.frames.length : !canCapture();
    if (!message && !capture && bridge?.armed) {
      $("check-result").textContent = "Disarm motor jog before starting a check.";
    } else if (!message && !capture && !bridge?.ready) {
      $("check-result").textContent = "Waiting for current telemetry.";
    } else if (!message && !capture && !results[selected]) {
      $("check-result").textContent = action.disabled
        ? "Hold still and wait for a complete telemetry baseline."
        : "Capture the indicated motion to compare expected and observed signs.";
    } else if (!message && !capture && results[selected]) {
      $("check-result").textContent = results[selected].detail;
    }
    $("check-cancel").hidden = !capture;
    $("check-next").hidden = Boolean(capture) || !results[selected] || selected === STEPS.length - 1;
    for (const { button } of buttons) button.disabled = Boolean(capture);
    if (capture) action.textContent = "Evaluate motion";
    else action.textContent = bridge?.source === "demo" ? "Simulate step" : STEPS[selected].action;
  }

  function preview() {
    const gyro = mapping([results[2]?.gyro, results[1]?.gyro, results[3]?.gyro]);
    const accel = mapping([results[1]?.accel, results[2]?.accel, results[0]?.accel]);
    const lines = [];
    const notes = [];
    for (const [key, value] of [["accel", accel], ["gyro", gyro]]) {
      if (value.status === "ready") lines.push(`static const int ${key}_to_body[3] = {${value.axes.join(", ")}};`);
      if (value.status === "conflict") notes.push(`The ${key} steps disagree. Repeat the axis checks.`);
    }
    for (const [index, side] of [[4, "LEFT"], [5, "RIGHT"]]) {
      const sign = results[index]?.encoder;
      if (sign) lines.push(`#define ${side}_ENCODER_SIGN ${sign}`);
    }
    $("frame-preview-note").textContent = notes.join(" ") || (bridge?.source === "demo"
      ? "Synthetic results only. Repeat with the FRDM to get settings for your robot."
      : lines.length ? "Proposed entries for frames.h. Review them before editing or rebuilding."
        : "Complete the checks to preview settings for frames.h.");
    $("frame-preview").hidden = !lines.length;
    $("frame-preview").textContent = lines.join("\n");
  }

  function render() {
    const result = results[selected];
    $("check-title").textContent = STEPS[selected].name;
    $("check-instructions").textContent = STEPS[selected].instruction;
    $("check-status").textContent = capture ? "Capturing" : result?.status || "Ready";
    $("check-status").dataset.status = result?.status || "";
    $("check-result").textContent = message || (capture ? "Perform the motion, hold still, then evaluate."
      : result?.detail || "Capture the indicated motion to compare expected and observed signs.");
    buttons.forEach(({ button, status }, i) => {
      if (i === selected) button.setAttribute("aria-current", "step");
      else button.removeAttribute("aria-current");
      status.textContent = results[i]?.status || "";
      status.dataset.status = results[i]?.status || "";
    });
    syncControls();
    preview();
  }

  function finishCapture() {
    capture = null;
    onCaptureChange();
  }

  action.addEventListener("click", () => {
    message = "";
    if (capture) {
      results[selected] = evaluateCheck(selected, capture.baseline, capture.frames);
      finishCapture();
    } else if (!canCapture()) {
      return;
    } else if (bridge.source === "demo") {
      results[selected] = demoCheck(selected);
    } else if (selected === 0) {
      results[selected] = evaluateCheck(selected, baseline, []);
    } else {
      capture = { baseline: [...baseline], frames: [] };
      onCaptureChange();
    }
    render();
  });
  $("check-cancel").addEventListener("click", () => { finishCapture(); render(); });
  $("check-next").addEventListener("click", () => { selected++; message = ""; render(); });
  $("reset-checks").addEventListener("click", () => {
    finishCapture();
    results = [];
    selected = 0;
    message = "";
    render();
  });

  render();
  return {
    capturing: () => Boolean(capture),
    reset() {
      finishCapture();
      baseline = [];
      results = [];
      selected = 0;
      message = "";
      render();
    },
    update(state, frames, ready, armed) {
      const source = state?.source;
      const changedSource = bridge?.source !== source;
      bridge = { source, ready, armed };
      for (const frame of frames) {
        if (capture) capture.frames.push(frame);
        baseline.push(frame);
        baseline = baseline.filter(entry => frame.ms - entry.ms <= 230);
      }
      if (capture && (!ready || capture.frames.length > 1200)) {
        finishCapture();
        message = ready ? "Capture timed out. Start the step again." : "Telemetry was interrupted. Start the step again.";
        render();
      } else if (changedSource) {
        render();
      } else {
        syncControls();
      }
    },
  };
}
