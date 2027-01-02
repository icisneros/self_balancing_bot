const requestLabels = new Set(["Jog requested", "Stop requested"]);
const eventColors = {
  "Jog requested": "#68778c", "Stop requested": "#68778c", Accepted: "#27765e", Stopped: "#27765e",
  "Bridge rejected": "#a33930", "Firmware rejected": "#a33930", "Shield fault": "#a33930",
  "No reply": "#9c6023", "Output cleared": "#27765e", Sent: "#68778c",
};
const signed = (n, digits = 0) => (n > 0 ? "+" : "") + n.toFixed(digits);

export function createTimeline() {
  const canvas = document.getElementById("drive-chart");
  const ctx = canvas.getContext("2d");
  const palette = getComputedStyle(canvas);
  const wheelColors = ["--trace-m1", "--trace-m2"].map(name => palette.getPropertyValue(name).trim());
  const windowSelect = document.getElementById("timeline-window");
  const values = document.getElementById("drive-values");
  const eventList = document.getElementById("event-list");
  const empty = document.getElementById("event-empty");
  let samples = [];
  let events = [];
  let now = 0;
  let first = 0;
  let pointer = null;

  function setEvents() {
    empty.hidden = events.length > 0;
    eventList.replaceChildren(...events.slice(-6).reverse().map(event => {
      const row = document.createElement("li");
      const mark = document.createElement("span");
      mark.className = "event-dot";
      mark.style.backgroundColor = eventColors[event.label] || "#68778c";
      const text = document.createElement("div");
      const title = document.createElement("strong");
      title.textContent = event.label;
      const detail = document.createElement("small");
      const target = ["All motors", "M1", "M2", "Both motors"][event.motors];
      detail.textContent = [target + (event.duty ? " · " + signed(event.duty) + "%" : ""),
        event.detail].filter(Boolean).join(" · ");
      text.append(title, detail);
      const time = document.createElement("time");
      time.textContent = ((event.t - first) / 1000).toFixed(2) + " s";
      time.title = "Elapsed since this view received its first sample";
      row.append(mark, text, time);
      return row;
    }));
  }

  function gridLine(x1, y1, x2, y2, color) {
    ctx.strokeStyle = color;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
  }

  function draw() {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!ctx || width < 120 || height < 120) return;
    const scale = window.devicePixelRatio || 1;
    const scaledWidth = Math.round(width * scale), scaledHeight = Math.round(height * scale);
    if (canvas.width !== scaledWidth || canvas.height !== scaledHeight) {
      canvas.width = scaledWidth;
      canvas.height = scaledHeight;
    }
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    ctx.clearRect(0, 0, width, height);

    const left = 49, right = width - 12, top = 13, bottom = height - 21;
    const lane = (bottom - top) / 3;
    const span = Number(windowSelect.value), start = now - span;
    const chartSamples = samples.filter(entry => entry.t >= start - 100);
    const offsets = chartSamples[0]?.sample.turn_counts || [0, 0];
    const countDelta = (sample, i) => sample.turn_counts[i] - offsets[i];
    const maxValue = fn => Math.max(1, ...chartSamples.flatMap(entry => [0, 1].map(i => Math.abs(fn(entry.sample, i)))));
    const roundRange = (value, unit) => Math.ceil(value / unit) * unit;
    const ranges = [30, Math.max(20, roundRange(maxValue((s, i) => s.rpm[i]), 10)),
      Math.max(100, roundRange(maxValue(countDelta), 100))];
    const x = t => left + (t - start) * (right - left) / span;
    const y = (value, i) => top + lane * (i + .5) - value / ranges[i] * (lane / 2 - 11);

    ctx.fillStyle = "#596269";
    ctx.font = "10px ui-monospace, monospace";
    for (let i = 0; i < 3; i++) {
      const middle = y(0, i);
      gridLine(left, top + lane*i, right, top + lane*i, "#e7e8e0");
      gridLine(left, middle, right, middle, "#d9ded9");
      ctx.fillText(["PWM %", "RPM", "Δ count"][i], 0, top + lane*i + 11);
      ctx.fillText("±" + ranges[i], 0, middle + 3);
    }
    gridLine(left, bottom, right, bottom, "#e7e8e0");
    for (let i = 0; i <= 4; i++) {
      const position = left + (right - left)*i/4;
      gridLine(position, top, position, bottom, "#e7e8e0");
      const label = i === 4 ? "Now" : "-" + Number((span*(1 - i/4)/1000).toFixed(2)) + " s";
      ctx.fillText(label, Math.min(position, right - ctx.measureText(label).width), height - 4);
    }

    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, right - left, bottom - top);
    ctx.clip();
    for (const event of events) {
      if (event.t < start || event.label === "Sent") continue;
      ctx.globalAlpha = requestLabels.has(event.label) ? .65 : .48;
      gridLine(x(event.t), top, x(event.t), bottom, eventColors[event.label] || "#68778c");
      ctx.fillStyle = eventColors[event.label] || "#68778c";
      ctx.fillRect(x(event.t) - 2, top, 4, 5);
    }
    ctx.globalAlpha = 1;
    const requested = events.filter(event => requestLabels.has(event.label));
    for (const [index, event] of requested.entries()) {
      if (!event.motors || event.t + 350 < start) continue;
      const failure = events.find(reply => reply.request === event.request &&
        ["Bridge rejected", "Firmware rejected", "Shield fault"].includes(reply.label));
      const until = Math.min(event.t + 350, requested[index + 1]?.t ?? now, failure?.t ?? now, now);
      ctx.setLineDash([4, 3]);
      for (const i of [0, 1]) if (event.motors & (1 << i)) {
        ctx.strokeStyle = wheelColors[i];
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.moveTo(x(event.t), y(0, 0));
        ctx.lineTo(x(event.t), y(event.duty, 0));
        ctx.lineTo(x(until), y(event.duty, 0));
        ctx.lineTo(x(until), y(0, 0));
        ctx.stroke();
      }
    }
    ctx.setLineDash([]);

    const lanes = [(s, i) => s.applied[i], (s, i) => s.rpm[i], countDelta];
    for (const [laneIndex, read] of lanes.entries()) {
      for (const i of [0, 1]) {
        ctx.strokeStyle = wheelColors[i];
        ctx.lineWidth = 1.7;
        ctx.beginPath();
        let previous;
        for (const entry of chartSamples) {
          const value = read(entry.sample, i);
          if (!previous || entry.sample.ms - previous.sample.ms > 150 || entry.t - previous.t > 150) {
            ctx.moveTo(x(entry.t), y(value, laneIndex));
          } else {
            if (laneIndex === 0) ctx.lineTo(x(entry.t), y(read(previous.sample, i), laneIndex));
            ctx.lineTo(x(entry.t), y(value, laneIndex));
          }
          previous = entry;
        }
        ctx.stroke();
      }
    }

    const hovering = pointer !== null && pointer >= left && pointer <= right;
    const target = hovering ? start + span*(pointer - left)/(right - left) : now;
    const selected = chartSamples.reduce((best, entry) =>
      !best || Math.abs(entry.t - target) < Math.abs(best.t - target) ? entry : best, null);
    if (hovering) gridLine(pointer, top, pointer, bottom, "#849093");
    ctx.restore();
    const sample = selected?.sample;
    if (sample && Math.abs(selected.t - target) <= 250) {
      const command = requested.filter(event => event.t <= selected.t).at(-1);
      const rejected = command && events.some(event => event.request === command.request &&
        event.t <= selected.t && ["Bridge rejected", "Firmware rejected", "Shield fault"].includes(event.label));
      const duty = [0, 1].map(i => command && !rejected && selected.t < command.t + 350 &&
        (command.motors & (1 << i)) ? command.duty : 0);
      const pair = (data, digits = 0) => data.map(n => signed(n, digits)).join(" / ");
      values.textContent = `M1 / M2 · Request ${pair(duty)}% · Reported ${pair(sample.applied)}% · ` +
        `${pair(sample.rpm, 1)} RPM · ${pair([0, 1].map(i => countDelta(sample, i)))} counts`;
    } else {
      values.textContent = chartSamples.length ? "No samples at this time" : "Waiting for telemetry";
    }
  }

  canvas.addEventListener("pointermove", event => {
    pointer = event.clientX - canvas.getBoundingClientRect().left;
    draw();
  });
  canvas.addEventListener("pointerleave", () => { pointer = null; draw(); });
  windowSelect.addEventListener("change", draw);
  new ResizeObserver(draw).observe(canvas);

  return {
    reset() {
      samples = [];
      events = [];
      first = now = 0;
      setEvents();
      draw();
    },
    update(trace) {
      now = trace.now;
      first ||= trace.records[0]?.t ?? now;
      let changed = false;
      for (const item of trace.records) {
        if (item.kind === "sample") samples.push(item);
        else {
          events.push(item);
          changed = true;
        }
      }
      samples = samples.filter(entry => now - entry.t <= 12500).sort((a, b) => a.t - b.t || a.seq - b.seq);
      // Keep six recent event rows after their markers leave the graph.
      events = events.filter((entry, i) => i >= events.length - 6 || now - entry.t <= 12500);
      if (changed) setEvents();
      draw();
    },
  };
}
