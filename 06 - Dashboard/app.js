import {siteApi, exportRuns} from "./site-transport.mjs";
const hosted = document.querySelector('meta[name="balancebot-hosted"]') !== null;
const $ = (id) => document.getElementById(id);
const appName = "BalanceBot Dashboard";
const colors = ["#76ead0", "#87bfeb", "#efc282"];
const wheelColors = [colors[0], "#efb782"];
const stepsPerTurn = 1600;
const channels = {
  pitch: { help: "Fused pitch and balance trim", unit: "°", span: 14, series: [["pitch", "Pitch"], ["trim", "Trim"]] },
  accel: { help: "Unfiltered acceleration in sensor axes", unit: "g", span: 1.2, series: [["ax", "X"], ["ay", "Y"], ["az", "Z"]] },
  gyro: { help: "Angular velocity in sensor axes", unit: "°/s", span: 8, series: [["gx", "X"], ["gy", "Y"], ["gz", "Z"]] },
  temp: { help: "IMU and ESP32 die temperatures", unit: "°C", span: 8, series: [["imu", "IMU"], ["chip", "ESP32"]] },
  drive: { help: "Signed wheel speed estimated from STEP counts", unit: "rpm", span: 50, series: [["leftRpm", "Left"], ["rightRpm", "Right"]] },
};
const reduceMotion = matchMedia("(prefers-reduced-motion: reduce)");
const initial = { kind: "offline", detail: "Waiting for a Nano on USB", ports: [], queue: "offline", events: [] };
let board = initial, live = [], demo = [], demoTime = 30, sequence = 0, stream = 0;
let runs = [], imported = [], replay = null, replayAt = 0, replayPlaying = false, replayFrame = 0, replayTimer = 0;
let channel = "pitch", paused = null, plotState = null, focus = -1, gaugePitch = 0, gaugeTarget = 0;
let gaugeFrame = 0, drawFrame = 0, drawTimer = 0, toastTimer = 0, request = 0;
let wheelFrame = 0;
const wheels = ["left", "right"].map((side) => ({ side, steps: null, shown: null, rpm: null }));
const demoRun = { id: "sample", label: "Sample balance run", date: null, kind: "demo", duration_us: 30000000, stop_reason: "Demo" };

const fixed = (value, places = 1) => Number.isFinite(value) ?
  (Math.abs(value) < .5 * 10 ** -places ? 0 : value).toFixed(places) : "—";
const tagged = (value, unit, places = 1) => Number.isFinite(value) ? `${fixed(value, places)} ${unit}` : "—";
const nearest = (points, time) => {
  let lo = 0, hi = points.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (points[mid].t < time) lo = mid + 1;
    else hi = mid;
  }
  return lo > 0 && Math.abs(points[lo - 1].t - time) < Math.abs(points[lo].t - time) ? lo - 1 : lo;
};

function demoSample(t) {
  const pulse = (center, amplitude) => amplitude * Math.exp(-((t - center) ** 2) / .48);
  const f = t % 38;
  const baseline = 430 * Math.sin(t * 1.23) + 63 * Math.sin(t * 4.3);
  const correction = 34 * Math.sin(t * 2.1);
  return {
    t, pitch: .7 + 1.45 * Math.sin(t * 1.23) + .45 * Math.sin(t * 4.3) + pulse(9.0, 5.7) - pulse(22, 4.2),
    rate: 1.8 * Math.cos(t * 1.23) + 1.9 * Math.cos(t * 4.3),
    ax: .102 * Math.sin(t * 1.23) + .025 * Math.sin(t * 4.5), ay: .024 * Math.cos(t * 2.5),
    az: .99 + .029 * Math.sin(t * 3.21), gx: .7 * Math.cos(t * 2.6),
    gy: 2.8 * Math.cos(t * 1.23) + .72 * Math.sin(t * 4.3), gz: .92 * Math.sin(t * 2.5),
    imu: 28.4 + .21 * Math.sin(f * .21), chip: 37.6 + .31 * Math.sin(f * .27),
    age: 1100 + 220 * Math.sin(t), gap: 5010 + 32 * Math.sin(t * 1.22),
    left: Math.round(baseline + correction), right: Math.round(baseline - correction),
    leftDir: Number(Math.cos(t * 1.23) < 0), rightDir: Number(Math.cos(t * 1.23) >= 0),
    position: baseline / stepsPerTurn * 2 * Math.PI * .045, trim: .7, mode: "armed", dis: 0,
  };
}
demo = Array.from({ length: 301 }, (_, i) => demoSample(i * .1));

function mode() {
  if (replay) return "replay";
  if (["live", "micropython"].includes(board.kind)) return board.kind;
  if (["detected", "probing", "error"].includes(board.kind)) return "waiting";
  return "demo";
}

const commissionView = new URLSearchParams(location.search).has("commission");
document.body.classList.toggle("commission-view", commissionView);

function pageRuns() { return location.hash.startsWith("#runs"); }
function pointsForView() {
  if (replay) return replay.points;
  if (paused) return paused;
  return mode() === "demo" ? demo : mode() === "waiting" ? [] : live;
}

function notify(text) {
  $("toast").textContent = text;
  $("toast").hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { $("toast").hidden = true; }, 4300);
}

async function api(path, options) {
  if (hosted) return siteApi(path, options);
  const response = await fetch(path, options);
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || "The dashboard service did not respond");
  return data;
}

window.balancebotApi = api;

async function send(action, port = "") {
  return api("/api/control", {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ action, port }),
  });
}

function svgUse(button, id) { button.querySelector("use").setAttribute("href", `#i-${id}`); }

let lastTransfers = "";
function updateTransfers() {
  const rows = board.runTransfers || [];
  const signature = JSON.stringify(rows);
  if (signature === lastTransfers) return;
  lastTransfers = signature;
  $("nano-transfers").hidden = !rows.length;
  $("nano-transfer-rows").replaceChildren(...rows.map(({id,status,percent,cleared})=>{
    const row = document.createElement("li");
    const name = document.createElement("strong");
    const label = document.createElement("span");
    name.textContent = runLabel({id});
    label.textContent = status;
    if (cleared) label.className = "transfer-cleared";
    row.append(name,label);
    if (percent !== undefined) {
      const progress = document.createElement("progress");
      progress.max = 100;
      progress.value = percent;
      progress.setAttribute("aria-label", `Download progress for ${name.textContent}`);
      row.append(progress);
    }
    return row;
  }));
}

for (const frame of document.querySelectorAll("#tool-view iframe")) {
  let observer;
  frame.addEventListener("load", () => {
    observer?.disconnect();
    const page = frame.contentDocument?.querySelector("main");
    if (!page) return;
    observer = new ResizeObserver(() => {
      const height = Math.ceil(page.getBoundingClientRect().bottom + frame.contentWindow.scrollY);
      if (height > 0) frame.height = String(height);
    });
    observer.observe(page);
  });
}

function updateStatus() {
  const kind = mode();
  const history = pageRuns();
  const view = ["#remote", "#simulator"].includes(location.hash) ? location.hash.slice(1) : "";
  $("tool-view").hidden = !view;
  for (const [name, src] of [["remote", "/remote"], ["simulator", "/simulator/index.html"]]) {
    const frame = $(`tools-${name}`);
    if (view === name && !frame.getAttribute("src")) frame.src = src;
    if (!frame.hidden && view !== name && name === "remote") frame.contentWindow?.postMessage("balancebot-release", location.origin);
    const enteringRemote = frame.hidden && view === name && name === "remote";
    frame.hidden = view !== name;
    if (enteringRemote) frame.contentWindow?.focus();
  }
  $("library").hidden = Boolean(view);
  $("telemetry").hidden = Boolean(view) || (history && !replay);
  $("replay-bar").hidden = !replay;
  $("window").parentElement.hidden = Boolean(replay);
  $("pause-live").hidden = Boolean(replay);
  $("export-live").hidden = !["live", "micropython"].includes(kind);
  const title = view ? (view === "remote" ? "Remote control" : "Simulator") : commissionView ? "Commissioning tilt" : replay ? replay.name : history ? "Run library" : "Live monitor";
  const tabTitle = `${replay ? `${title} replay` : title} | ${appName}`;
  if ($("heading").textContent !== title) $("heading").textContent = title;
  if (document.title !== tabTitle) document.title = tabTitle;
  const preview = board.detail === "Commissioning · live tilt";
  const subtitle = commissionView ? (preview ? "Recording now · forward, backward, then upright" :
    kind === "micropython" ? "Live angle · waiting to record" : "Waiting for Nano readings") : replay ? (replay.kind === "bench" ? "Bench capture replay" : "Run replay") :
    !history && kind === "micropython" ? "MicroPython IMU monitor" : "";
  $("subtitle").textContent = subtitle;
  $("subtitle").hidden = !subtitle;
  const source = $("source");
  const connected = board.kind === "live" || board.kind === "micropython";
  source.hidden = Boolean(view);
  $("connect").hidden = Boolean(view);
  source.className = `pill ${replay ? "replay" : kind === "demo" && !history ? "demo" : connected ? "live" : ""}`;
  const label = replay ? (replay.kind === "demo" ? "Demo replay" : "Saved replay") : history ?
    (connected ? (board.transport === "bluetooth" ? "Bluetooth connected" : "USB connected") : "Local files") :
    ({ live: board.transport === "bluetooth" ? "Live Bluetooth" : "Live USB", micropython: "MicroPython", demo: "Demo data", waiting: "Waiting for Nano" })[kind];
  if (source.textContent !== label) source.replaceChildren(document.createElement("i"), document.createTextNode(label));
  $("device-dot").classList.toggle("online", connected);
  $("device-status").textContent = connected ? (board.kind === "micropython" ? "Sensor monitor" : board.transport === "bluetooth" ? "Bluetooth connected" : "USB connected") :
    board.kind === "detected" ? "USB detected" : board.kind === "probing" ? "Connecting" : "Waiting for Nano";
  $("connect").querySelector("span").textContent = connected ? "Connection" : "Connect Nano";
  $("library-heading").textContent = history ? "Saved captures" : "Recent runs";
  $("view-library").hidden = history;
  $("import").hidden = hosted || !history;
  $("bundle-import").hidden = hosted || !history;
  $("bundle-export").hidden = !hosted || !history;
  const queueText = { offline: "Run sync starts when the Nano is idle.", empty: "Nano queue is empty.", waiting: "Saving the live stream. Full-rate sync starts after the run.", saved: "Latest run verified and saved.", transferring: "Downloading a verified run from the Nano.", "checking-cloud": "Checking whether the full run is already in the shared library.", "awaiting-cloud": "The Nano keeps its copy until the shared Site confirms the full run.", error: board.queueError };
  $("stop-run").hidden = Boolean(view) || history || board.kind !== "live";
  $("stop-run").disabled = live.at(-1)?.mode !== "armed";
  $("queue-label").textContent = queueText[board.queue] || queueText.offline;
  $("cloud-label").hidden = !board.cloudStatus;
  if (board.cloudStatus) $("cloud-label").textContent = board.cloudStatus;
  $("sync").disabled = board.kind !== "live" && !board.cloudStatus;
  updateTransfers();
  $("transfer").hidden = hosted || !board.progress;
  if (board.progress) {
    const percent = 100 * board.progress.count / board.progress.size;
    $("transfer-text").textContent = `Downloading ${board.progress.id.slice(0, 8)} · ${Math.round(percent)}%`;
    $("transfer-progress").value = percent;
  }
  $("activity").hidden = !board.events.length || history || Boolean(view);
  $("events").replaceChildren(...board.events.map((event) => {
    const li = document.createElement("li"), time = document.createElement("time");
    time.textContent = new Date(event.time * 1000).toLocaleTimeString([], { hour12: false });
    li.append(time, document.createTextNode(event.text));
    return li;
  }));
  for (const [id, active] of [["nav-live", !view && !history], ["nav-runs", history], ["nav-remote", view==="remote"], ["nav-simulator", view==="simulator"]]) {
    $(id).classList.toggle("active", active);
    if (active) $(id).setAttribute("aria-current", "page"); else $(id).removeAttribute("aria-current");
  }
  if ($("connection").open) refreshDialog();
}

function setChannel(next) {
  channel = next;
  focus = -1;
  $("plot-tooltip").hidden = true;
  const spec = channels[channel];
  $("chart-sub").textContent = spec.help;
  $("legend").classList.toggle("drive", next === "drive");
  for (const button of document.querySelectorAll("[data-channel]")) {
    const selected = button.dataset.channel === next;
    button.classList.toggle("selected", selected);
    button.setAttribute("aria-pressed", String(selected));
  }
  $("legend").replaceChildren(...spec.series.map(([, label], index) => {
    const span = document.createElement("span"), dot = document.createElement("i");
    dot.className = `color-${index}`;
    span.append(dot, document.createTextNode(label));
    return span;
  }));
  scheduleDraw();
}

function canvas(id) {
  const element = $(id), rect = element.getBoundingClientRect(), ratio = devicePixelRatio || 1;
  if (rect.width < 1 || rect.height < 1) return null;
  const width = Math.round(rect.width * ratio), height = Math.round(rect.height * ratio);
  if (element.width !== width || element.height !== height) {
    element.width = width;
    element.height = height;
  }
  const ctx = element.getContext("2d");
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, rect.width, rect.height);
  return { ctx, w: rect.width, h: rect.height };
}

function stroke(ctx, points, color, width = 1.6) {
  ctx.beginPath();
  let active = false;
  for (const point of points) {
    if (!point) { active = false; continue; }
    if (active) ctx.lineTo(...point); else ctx.moveTo(...point);
    active = true;
  }
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineCap = "round";
  ctx.lineJoin = "round";
  ctx.stroke();
}

function drawPlot(all) {
  const frame = canvas("plot");
  if (!frame) return;
  const { ctx, w, h } = frame, spec = channels[channel];
  const width = Number($("window").value);
  const right = replay ? (all.at(-1)?.t ?? 30) : Math.max(all.at(-1)?.t ?? width, (all[0]?.t ?? 0) + width);
  const left = replay ? (all[0]?.t ?? 0) : right - width;
  const extent = Math.max(right - left, .1);
  const points = [];
  for (let index = 0; index < all.length; index++) {
    const p = all[index];
    if (p.t >= left && p.t <= right) {
      points.push(channel === "drive" ? { ...p,
        leftRpm: wheelRate(all, index, "left"), rightRpm: wheelRate(all, index, "right") } : p);
    }
  }
  const traceColors = channel === "drive" ? wheelColors : colors;
  const values = points.flatMap((p) => spec.series.map(([key]) => p[key])).filter(Number.isFinite);
  let low = Math.min(...values, channel === "temp" ? 24 : -spec.span / 2);
  let high = Math.max(...values, channel === "temp" ? 32 : spec.span / 2);
  const rawTick = (high - low) / 4;
  const magnitude = 10 ** Math.floor(Math.log10(rawTick || 1));
  const tick = ([1, 2, 2.5, 5, 10].find((step) => step * magnitude >= rawTick) || 10) * magnitude;
  low = Math.floor(low / tick) * tick;
  high = Math.ceil(high / tick) * tick;
  const pad = { x: channel === "drive" ? 59 : 43, y: 11, right: w - 13, bottom: h - 26 };
  const x = (time) => pad.x + (time - left) / extent * (pad.right - pad.x);
  const y = (value) => pad.bottom - (value - low) / (high - low) * (pad.bottom - pad.y);
  ctx.font = "10px ui-monospace, Menlo, monospace";
  ctx.fillStyle = "#9aa8c3";
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  for (let value = low; value <= high + tick / 10; value += tick) {
    const py = y(value);
    stroke(ctx, [[pad.x, py], [pad.right, py]], Math.abs(value) < 1e-6 ? "#46636e" : "#2a414c", .8);
    const suffix = channel === "drive" ? " rpm" : spec.unit;
    ctx.fillText(`${Math.abs(value) < .001 ? 0 : Number(value.toFixed(2))}${suffix}`, pad.x - 7, py);
  }
  const ticks = w < 430 ? 4 : 6;
  ctx.textBaseline = "alphabetic";
  for (let i = 0; i <= ticks; i++) {
    const t = left + extent * i / ticks, px = x(t);
    stroke(ctx, [[px, pad.y], [px, pad.bottom]], "#293f4b", .7);
    ctx.textAlign = i === 0 ? "left" : i === ticks ? "right" : "center";
    const shown = replay ? t : t - left;
    ctx.fillText(`${shown.toFixed(extent < 6 ? 1 : 0)} s`, px, h - 7);
  }
  ctx.save();
  ctx.beginPath();
  ctx.rect(pad.x, pad.y, pad.right - pad.x, pad.bottom - pad.y);
  ctx.clip();
  spec.series.forEach(([key], i) => {
    const path = points.map((p) => Number.isFinite(p[key]) ? [x(p.t), y(p[key])] : null);
    if (i === 0 && path.length > 1 && path.every(Boolean)) {
      const gradient = ctx.createLinearGradient(0, pad.y, 0, pad.bottom);
      gradient.addColorStop(0, "#76ead03e");
      gradient.addColorStop(1, "#76ead005");
      ctx.fillStyle = gradient;
      ctx.beginPath();
      ctx.moveTo(path[0][0], pad.bottom);
      for (const point of path) ctx.lineTo(...point);
      ctx.lineTo(path.at(-1)[0], pad.bottom);
      ctx.closePath(); ctx.fill();
    }
    if (channel === "pitch" && i === 1) ctx.setLineDash([4, 4]);
    stroke(ctx, path, traceColors[i], i === 0 ? 1.9 : 1.3);
    ctx.setLineDash([]);
  });
  const point = focus >= 0 ? points[Math.min(points.length - 1, focus)] : null;
  const cursor = point?.t ?? (replay ? replayAt : null);
  if (Number.isFinite(cursor)) {
    stroke(ctx, [[x(cursor), pad.y], [x(cursor), pad.bottom]], "#a6d1eb", 1);
    if (point) spec.series.forEach(([key], i) => {
      if (!Number.isFinite(point[key])) return;
      ctx.fillStyle = traceColors[i];
      ctx.beginPath(); ctx.arc(x(cursor), y(point[key]), 3, 0, Math.PI * 2); ctx.fill();
    });
  }
  ctx.restore();
  if (!values.length) {
    ctx.font = "12px -apple-system, sans-serif";
    ctx.textAlign = "center";
    ctx.fillStyle = "#adb8ce";
    ctx.fillText("No samples for this channel", (pad.right + pad.x) / 2, h / 2);
  }
  plotState = { points, left, extent, x0: pad.x, x1: pad.right };
}

function drawSpark(id, data, key, color) {
  const frame = canvas(id);
  if (!frame) return;
  const { ctx, w, h } = frame;
  const samples = data.slice(-90).map((p) => p[key]).filter(Number.isFinite);
  if (samples.length < 2) return;
  const min = Math.min(...samples), span = Math.max(.02, Math.max(...samples) - min);
  stroke(ctx, samples.map((v, i) => [2 + i / (samples.length - 1) * (w - 4), h - 3 - (h - 6) * (v - min) / span]), color, 1.15);
}

function drawGauge() {
  gaugeFrame = 0;
  const frame = canvas("gauge");
  if (!frame) return;
  const { ctx, w, h } = frame;
  gaugePitch = reduceMotion.matches ? gaugeTarget : gaugePitch + .2 * (gaugeTarget - gaugePitch);
  const cx = w / 2, cy = h * .69, rad = Math.min(w * .35, h * .56);
  const radians = (degrees) => degrees * Math.PI / 180;
  const dial = (deg) => radians(deg * 1.6 - 90);
  const clamped = Math.max(-45, Math.min(45, gaugePitch));
  ctx.lineCap = "round";
  ctx.lineWidth = 2;
  ctx.strokeStyle = "#365263";
  ctx.beginPath(); ctx.arc(cx, cy, rad, dial(-45), dial(45)); ctx.stroke();
  ctx.strokeStyle = "#76ead0";
  ctx.beginPath(); ctx.arc(cx, cy, rad, Math.min(dial(0), dial(clamped)), Math.max(dial(0), dial(clamped))); ctx.stroke();
  for (let d = -45; d <= 45; d += 5) {
    const a = dial(d), len = d % 15 === 0 ? 8 : 4;
    stroke(ctx, [[cx + Math.cos(a) * (rad + 4), cy + Math.sin(a) * (rad + 4)], [cx + Math.cos(a) * (rad + 4 + len), cy + Math.sin(a) * (rad + 4 + len)]], d === 0 ? "#76ead0" : "#536e81", .9);
    if (d === -30 || d === 0 || d === 30) {
      ctx.fillStyle = d === 0 ? "#9debd9" : "#8d9ab9";
      ctx.textAlign = "center";
      ctx.font = "10px ui-monospace, Menlo, monospace";
      ctx.fillText(d > 0 ? `+${d}°` : `${d}°`, cx + Math.cos(a) * (rad + 19), cy + Math.sin(a) * (rad + 13));
    }
  }
  ctx.setLineDash([4, 5]);
  stroke(ctx, [[cx - rad * .94, cy + 22], [cx + rad * .94, cy + 22]], "#3e5d6a", 1);
  stroke(ctx, [[cx, cy - rad + 15], [cx, cy + 20]], "#456675", .7);
  ctx.setLineDash([]);
  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(radians(clamped));
  const glow = ctx.createLinearGradient(0, -47, 0, 10);
  glow.addColorStop(0, "#76ead044"); glow.addColorStop(1, "#243744");
  ctx.fillStyle = glow; ctx.strokeStyle = "#82ead3"; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.roundRect(-14, -52, 28, 50, 6); ctx.fill(); ctx.stroke();
  stroke(ctx, [[-7, -41], [7, -41]], "#8df0db", 1.1);
  stroke(ctx, [[-7, -35], [7, -35]], "#65aeb0", 1.1);
  ctx.beginPath(); ctx.arc(0, 0, 17, 0, 2 * Math.PI); ctx.fillStyle = "#15252d"; ctx.fill(); ctx.stroke();
  ctx.beginPath(); ctx.arc(0, 0, 7, 0, 2 * Math.PI); ctx.strokeStyle = colors[1]; ctx.stroke();
  ctx.beginPath(); ctx.arc(0, 0, 2, 0, 2 * Math.PI); ctx.fillStyle = "#78efd2"; ctx.fill();
  ctx.restore();
  if (Math.abs(gaugePitch - gaugeTarget) > .04) gaugeFrame = requestAnimationFrame(drawGauge);
}

function wheelRate(points, index, side) {
  const current = points[index];
  if (!Number.isFinite(current?.[side])) return null;
  if (current.mode === "idle") return 0;
  let earlier = null;
  for (let cursor = index - 1; cursor >= 0; cursor--) {
    const p = points[cursor], dt = current.t - p.t;
    if (p.mode !== current.mode || !Number.isFinite(p[side]) || dt > .75) break;
    if (dt <= 0) continue;
    earlier = p;
    if (dt >= .18) break;
  }
  if (!earlier) return null;
  const stepsPerSecond = (current[side] - earlier[side]) / (current.t - earlier.t);
  return Math.abs(stepsPerSecond) <= 4000 ? stepsPerSecond * 60 / stepsPerTurn : null;
}

function drawWheels() {
  wheelFrame = 0;
  let moving = false;
  for (const [index, wheel] of wheels.entries()) {
    const surface = canvas(`wheel-${wheel.side}`);
    if (!surface) continue;
    const { ctx, w, h } = surface, accent = wheelColors[index];
    const radius = Math.min(w, h) * .38, turn = 2 * Math.PI;
    const hasSteps = Number.isFinite(wheel.steps);
    if (!hasSteps || reduceMotion.matches || !Number.isFinite(wheel.shown) || Math.abs(wheel.steps - wheel.shown) > 460) {
      wheel.shown = wheel.steps;
    } else {
      wheel.shown += .27 * (wheel.steps - wheel.shown);
      moving ||= Math.abs(wheel.steps - wheel.shown) > .6;
    }
    ctx.save();
    ctx.translate(w / 2, h / 2);
    ctx.globalAlpha = hasSteps ? 1 : .42;
    ctx.lineWidth = 1.2;
    ctx.strokeStyle = "#42616a";
    ctx.beginPath(); ctx.arc(0, 0, radius + 4, 0, turn); ctx.stroke();
    if (Number.isFinite(wheel.rpm) && Math.abs(wheel.rpm) >= .15) {
      ctx.strokeStyle = accent;
      ctx.lineWidth = 2;
      ctx.lineCap = "round";
      const start = -Math.PI / 2, end = start + Math.max(-1, Math.min(1, wheel.rpm / 120)) * turn;
      ctx.beginPath(); ctx.arc(0, 0, radius + 4, start, end, wheel.rpm < 0); ctx.stroke();
    }
    ctx.rotate((wheel.shown ?? 0) % stepsPerTurn / stepsPerTurn * turn);
    ctx.lineWidth = 1;
    const hub = ctx.createRadialGradient(-5, -6, 0, 0, 0, radius);
    hub.addColorStop(0, "#28414c"); hub.addColorStop(1, "#111f28");
    ctx.fillStyle = hub;
    ctx.strokeStyle = "#587783";
    ctx.beginPath(); ctx.arc(0, 0, radius, 0, turn); ctx.fill(); ctx.stroke();
    for (let i = 0; i < 20; i++) {
      const angle = turn * i / 20, x = Math.cos(angle), y = Math.sin(angle);
      stroke(ctx, [[x * (radius - 3), y * (radius - 3)], [x * radius, y * radius]], "#6b8891", 1.5);
    }
    ctx.strokeStyle = "#385967";
    ctx.beginPath(); ctx.arc(0, 0, radius * .67, 0, turn); ctx.stroke();
    for (let i = 0; i < 5; i++) {
      const angle = turn * i / 5 - Math.PI / 2, x = Math.cos(angle) * radius, y = Math.sin(angle) * radius;
      stroke(ctx, [[x * .23, y * .23], [x * .66, y * .66]], i === 0 ? accent : "#5e8290", i === 0 ? 2.2 : 1.6);
    }
    ctx.fillStyle = accent;
    ctx.beginPath(); ctx.arc(0, 0, radius * .12, 0, turn); ctx.fill();
    ctx.restore();
  }
  if (moving) wheelFrame = requestAnimationFrame(drawWheels);
}

function updateActuators(points, index) {
  const current = (commissionView && mode() !== "micropython" ? {} : points[index]) || {};
  for (const wheel of wheels) {
    const side = wheel.side, pin = current[`${side}Dir`];
    wheel.steps = Number.isFinite(current[side]) ? current[side] : null;
    wheel.rpm = wheelRate(points, index, side);
    $(`${side}-rpm`).textContent = fixed(wheel.rpm === null ? null : Math.abs(wheel.rpm));
    $(side).textContent = wheel.steps === null ? "— steps" : `${wheel.steps.toLocaleString()} steps`;
    $(`${side}-pin`).textContent = `DIR ${pin === 1 ? "HIGH" : pin === 0 ? "LOW" : "—"}`;
    let direction = wheel.steps === null ? "No STEP data" : "Waiting for samples";
    if (wheel.rpm !== null) {
      if (Math.abs(wheel.rpm) < .15) direction = "Stationary command";
      else if (current.mode === "armed") direction = wheel.rpm > 0 ? "Forward command" : "Reverse command";
      else direction = wheel.rpm > 0 ? "Positive STEP" : "Negative STEP";
    }
    $(`${side}-direction`).textContent = direction;
  }
  const state = $("drive-state");
  state.classList.toggle("live", current.dis === 0);
  state.lastElementChild.textContent = current.dis === 0 ? "Drivers enabled" : current.dis === 1 ? "Drivers disabled" :
    wheels.some((wheel) => wheel.steps !== null) ? "Recorded output" : "No STEP data";
  if (wheelFrame) cancelAnimationFrame(wheelFrame);
  drawWheels();
}

function draw() {
  drawFrame = 0;
  if ($("telemetry").hidden) return;
  const points = pointsForView(), index = replay ? nearest(points, replayAt) : points.length - 1;
  const current = (commissionView && mode() !== "micropython" ? {} : points[index]) || {};
  if (commissionView) {
    $("gauge-value").textContent = fixed(current.pitch);
    const running = board.detail === "Commissioning · live tilt";
    const liveAngle = board.kind === "micropython";
    $("zero-pitch").hidden = !liveAngle || running;
    $("gauge-state").textContent = Number.isFinite(current.pitch) ? "Forward tilt is positive" :
      liveAngle && !running ? "Hold upright and set zero" : "Waiting for angle";
    gaugeTarget = current.pitch ?? 0;
    if (gaugeFrame) cancelAnimationFrame(gaugeFrame);
    drawGauge();
    return;
  }
  $("pitch").textContent = fixed(current.pitch);
  $("rate").textContent = fixed(current.rate);
  $("temperature").textContent = fixed(current.imu);
  $("chip-note").textContent = `ESP32 die · ${tagged(current.chip, "°C")}`;
  const benchPitch = !replay && board.kind === "micropython";
  $("zero-pitch").hidden = !benchPitch;
  $("pitch-note").textContent = benchPitch ? "Accelerometer tilt" : "Relative to upright";
  $("mode").textContent = ({ armed: "Balancing", idle: "Idle", sensor: "Bench", signals: "Signal check", "stale-test": "Fault check", jog: "Wheel jog", "tilt-test": "Stand test" })[current.mode] || "—";
  $("driver-note").textContent = `Drivers · ${current.dis === 0 ? "Enabled" : current.dis === 1 ? "Disabled" : "—"}`;
  $("mode-indicator").classList.toggle("enabled", current.dis === 0);
  $("gauge-value").textContent = fixed(current.pitch);
  $("gauge-state").textContent = benchPitch ? (Number.isFinite(current.pitch) ? "Forward tilt is positive" : "Hold upright and set zero") : "Pitch about the wheel axle";
  $("trim").textContent = tagged(current.trim, "°", 2);
  $("age").textContent = tagged(Number.isFinite(current.age) ? current.age / 1000 : null, "ms", 2);
  updateActuators(points, index);
  $("position").textContent = tagged(Number.isFinite(current.position) ? current.position * 100 : null, "cm");
  $("gap").textContent = tagged(Number.isFinite(current.gap) ? current.gap / 1000 : null, "ms", 2);
  drawPlot(points);
  const trail = replay ? points.slice(Math.max(0, index - 65), index + 1) : points;
  drawSpark("spark-pitch", trail, "pitch", colors[0]);
  drawSpark("spark-rate", trail, "rate", colors[1]);
  drawSpark("spark-temperature", trail, "imu", colors[2]);
  gaugeTarget = current.pitch ?? 0;
  if (gaugeFrame) cancelAnimationFrame(gaugeFrame);
  drawGauge();
  if (replay) {
    const first = points[0]?.t ?? 0, end = points.at(-1)?.t ?? first;
    $("replay-time").textContent = `${fixed(replayAt)} s / ${fixed(end)} s`;
    $("scrub").value = 1000 * (replayAt - first) / Math.max(end - first, .01);
  }
}

function scheduleDraw() {
  if (drawFrame || drawTimer) return;
  const flush = () => {
    cancelAnimationFrame(drawFrame);
    clearTimeout(drawTimer);
    drawFrame = drawTimer = 0;
    draw();
  };
  drawFrame = requestAnimationFrame(flush);
  drawTimer = setTimeout(flush, 55);
}

function showTooltip(index) {
  const p = plotState?.points[index];
  if (!p) return;
  const tooltip = $("plot-tooltip");
  tooltip.textContent = `${fixed(p.t, 2)} s`;
  for (const [key, label] of channels[channel].series) {
    const span = document.createElement("span");
    span.textContent = `${label}: ${tagged(p[key], channels[channel].unit, 2)}`;
    tooltip.append(span);
  }
  tooltip.hidden = false;
}

function makeUse(id) {
  const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
  const use = document.createElementNS(svg.namespaceURI, "use");
  svg.setAttribute("class", "icon"); svg.setAttribute("viewBox", "0 0 24 24");
  use.setAttribute("href", `#i-${id}`); svg.append(use);
  return svg;
}

function runLabel(item) { return item.label || `Run ${item.id.slice(0, 8)}`; }

function updateRuns() {
  const history = pageRuns(), real = [...imported, ...runs];
  const items = hosted ? (history ? real : real.slice(0, 4)) : history ? [...real, demoRun] : real.length ? real.slice(0, 4) : [demoRun];
  $("nav-count").textContent = real.length;
  $("runs").replaceChildren(...items.map((item) => {
    const tr = document.createElement("tr");
    const name = tr.insertCell(), button = document.createElement("button"), icon = document.createElement("span");
    button.className = "run-open";
    icon.className = item.kind === "bench" ? "run-icon bench" : "run-icon";
    icon.append(makeUse(item.kind === "bench" ? "cpu" : "wave"));
    button.append(icon, document.createTextNode(runLabel(item)));
    button.addEventListener("click", () => openRun(item));
    name.append(button);
    if (hosted && item.synced) {
      const synced = document.createElement("span");
      synced.className = "run-sync";
      synced.textContent = "Synced";
      name.append(synced);
    }
    tr.insertCell().textContent = item.duration_us ? tagged(item.duration_us / 1e6, "s") : "—";
    tr.insertCell().textContent = item.date ? new Date(item.date * 1000).toLocaleDateString([], { month: "short", day: "numeric", year: "numeric" }) : "Sample data";
    const tag = document.createElement("span");
    const reason = item.stop_reason || "Recorded";
    tag.className = `tag ${/fall/i.test(reason) ? "fall" : /fault/i.test(reason) ? "fault" : ""}`;
    tag.textContent = reason.replace(/^FAULT |^STOP /, "").replace(/^./, (c) => c.toUpperCase());
    tr.insertCell().append(tag);
    const arrow = document.createElement("button");
    arrow.className = "open-arrow"; arrow.setAttribute("aria-label", `Replay ${runLabel(item)}`); arrow.append(makeUse("arrow"));
    arrow.addEventListener("click", () => openRun(item)); tr.insertCell().append(arrow);
    return tr;
  }));
}

function storeReplay(item, points, download) {
  if (!points.length) { notify("This capture has no telemetry samples."); return; }
  location.hash = `runs/${item.id}`;
  const name = runLabel(item);
  if (replay?.download?.startsWith("blob:") && replay.download !== download && replay.kind !== "import") URL.revokeObjectURL(replay.download);
  replay = { id: item.id, kind: item.kind, name, points, download };
  replayAt = points[0].t;
  replayPlaying = false;
  $("download").hidden = !download;
  if (download) {
    $("download").href = download;
    $("download").download = `${item.id}-telemetry.csv`;
  }
  syncPlay();
  setChannel(item.kind === "bench" ? (points.some((p) => Number.isFinite(p.imu)) ? "temp" : "accel") : "pitch");
  updateStatus(); updateRuns();
  window.scrollTo({ top: 0, behavior: reduceMotion.matches ? "instant" : "smooth" });
}

async function openRun(item) {
  const token = ++request;
  try {
    if (item.kind === "demo") {
      storeReplay(item, Array.from({ length: 301 }, (_, i) => demoSample(i * .1)), null);
    } else if (item.kind === "import") {
      storeReplay(item, item.points, item.download);
    } else {
      const data = await api(`/api/run/${item.id}`);
      if (token === request) storeReplay(item, data.points, data.download || `/api/run/${item.id}/csv`);
      else if (data.download?.startsWith("blob:")) URL.revokeObjectURL(data.download);
    }
  } catch (error) { notify(error.message); }
}

function syncPlay() {
  if (!replayPlaying) clearTimeout(replayTimer);
  svgUse($("play-replay"), replayPlaying ? "pause" : "play");
  $("play-replay").setAttribute("aria-label", replayPlaying ? "Pause replay" : "Play replay");
}

function syncPause() {
  svgUse($("pause-live"), paused ? "play" : "pause");
  $("pause-live").setAttribute("aria-label", paused ? "Resume chart" : "Pause chart");
  $("pause-live").title = paused ? "Resume chart" : "Pause chart";
}

function exportLive() {
  const rows = pointsForView();
  if (!rows.length) { notify("No live samples to export yet."); return; }
  const fields = ["time_us", "mode", "dis", "pitch_deg", "rate_deg_s", "trim_deg", "ax", "ay", "az", "gx", "gy", "gz",
    "imu_die_c", "esp32_die_c", "gyro_age_us", "gap_us", "left_net", "right_net", "left_dir", "right_dir", "axle_m"];
  const first = rows[0].t;
  const lines = rows.map((p) => [Math.round((p.t - first) * 1e6), p.mode, p.dis, p.pitch, p.rate, p.trim, p.ax, p.ay, p.az,
    p.gx, p.gy, p.gz, p.imu, p.chip, p.age, p.gap, p.left, p.right, p.leftDir, p.rightDir, p.position].join(","));
  const url = URL.createObjectURL(new Blob([[fields.join(","), ...lines].join("\n") + "\n"], { type: "text/csv" }));
  const link = document.createElement("a");
  link.href = url;
  link.download = `balancebot-${mode() === "micropython" ? "bench" : "live"}-${new Date().toISOString().slice(0, 19).replaceAll(":", "-")}.csv`;
  document.body.append(link); link.click(); link.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
  notify(`Exported ${rows.length} buffered samples.`);
}

function playback() {
  if (!replay || !replayPlaying) { replayFrame = 0; return; }
  const now = performance.now();
  if (replayFrame) replayAt += (now - replayFrame) / 1000;
  replayFrame = now;
  if (replayAt >= replay.points.at(-1).t) {
    replayAt = replay.points.at(-1).t;
    replayPlaying = false;
    syncPlay();
  } else replayTimer = setTimeout(playback, 32);
  scheduleDraw();
}

function refreshDialog() {
  const text = $("connection-detail");
  text.textContent = board.detail;
  $("micro-notice").hidden = !["detected", "micropython"].includes(board.kind);
  $("micro").textContent = board.kind === "micropython" ? "Stop IMU monitor" : "Start IMU monitor";
  const select = $("ports"), current = select.value;
  const names = board.ports || [];
  if (select.dataset.ports !== names.join("|")) {
    select.dataset.ports = names.join("|");
    select.replaceChildren(new Option(names.length ? "Auto-detect Nano" : "No Nano detected", ""),
      ...names.map((name) => new Option(name.split("/").at(-1), name)));
    if (names.includes(current)) select.value = current;
  }
  $("disconnect").disabled = board.kind === "offline";
  $("attach").hidden = hosted;
  $("ports").hidden = hosted;
  document.querySelector('label[for="ports"]').hidden = hosted;
  $("ble-pin").hidden = $("save-reset").hidden = board.kind !== "live" || board.transport !== "usb";
}

function importRows(text) {
  const lines = text.trim().split(/\r?\n/);
  const benchMeta = lines[0].startsWith("META ") ? JSON.parse(lines.shift().slice(5)) : {};
  const mpu6050 = benchMeta.who_am_i === 0x68;
  const header = lines.shift().split(",").map((key) => key.trim().replace(/^"|"$/g, ""));
  if (!header.some((key) => ["elapsed_us", "time_us", "window_end_us"].includes(key))) throw new Error("Choose a BalanceBot telemetry or bench capture CSV.");
  const bench = {}, out = [];
  for (const line of lines) {
    const obj = Object.fromEntries(line.split(",").map((v, i) => [header[i], v.trim().replace(/^"|"$/g, "")]));
    const f = (key) => obj[key] && Number.isFinite(+obj[key]) ? +obj[key] : null;
    const scale = (a, b, factor) => f(a) ?? (f(b) !== null ? f(b) * factor : null);
    const t = (f("time_us") ?? f("elapsed_us") ?? f("window_end_us"));
    if (!Number.isFinite(t)) continue;
    if (obj.sensor === "gyro" || obj.sensor === "accel") {
      const factor = obj.sensor === "gyro" ? (mpu6050 ? 1 / 131 : .0175) : (mpu6050 ? 1 / 16384 : .000061);
      for (const axis of "xyz") {
        const raw = f(`${axis}_raw`);
        if (raw !== null) bench[obj.sensor[0] + axis] = raw * factor;
      }
      if (obj.sensor === (mpu6050 ? "gyro" : "accel")) out.push({ ...bench, t: t / 1e6, mode: "sensor" });
      continue;
    }
    const imuRaw = f("imu_temp_raw"), chipRaw = f("esp32_temp_centi");
    const point = { t: t / 1e6, pitch: scale("pitch_deg", "pitch_rad", 180 / Math.PI), rate: scale("rate_deg_s", "rate_rad_s", 180 / Math.PI),
      imu: f("imu_die_c") ?? (imuRaw !== null && imuRaw !== -32768 ? 25 + imuRaw / 256 : null),
      chip: f("esp32_die_c") ?? f("esp32_temp_c") ?? (chipRaw !== null && chipRaw !== -32768 ? chipRaw / 100 : null),
      mode: obj.mode || (header.includes("window_end_us") ? "sensor" : "armed"), dis: f("dis"), trim: f("trim_deg"),
      age: f("gyro_age_us"), gap: f("gap_us") ?? f("max_gap_us"), left: f("left_net"), right: f("right_net"),
      leftDir: f("left_dir"), rightDir: f("right_dir"), position: f("axle_m") };
    for (const axis of "xyz") {
      const acc = `a${axis}`, gyro = `g${axis}`;
      point[acc] = scale(acc, `${acc}_g`, 1);
      point[gyro] = scale(gyro, `${gyro}_rad_s`, 180 / Math.PI);
      if (header.includes("window_end_us")) {
        if (f("accel_samples")) point[acc] = .000061 * f(`${acc}_sum`) / f("accel_samples");
        if (f("gyro_samples")) point[gyro] = .0175 * f(`${gyro}_sum`) / f("gyro_samples");
      }
    }
    out.push(point);
  }
  if (!out.length) throw new Error("The CSV has no readable samples.");
  out.sort((left, right) => left.t - right.t);
  const end = out.at(-1), base = out[0].t;
  for (const item of out) item.t -= base;
  return out.length > 4000 ? [...out.filter((_, i) => i % Math.ceil(out.length / 3600) === 0), end] : out;
}

async function refreshRuns() {
  try {
    const latest = await api("/api/runs");
    if (JSON.stringify(runs) !== JSON.stringify(latest)) {
      runs = latest; updateRuns();
      if (!replay) {
        const id = location.hash.split("/")[1];
        const item = runs.find((entry) => entry.id === id);
        if (item) openRun(item);
      }
    }
  }
  catch (error) { if (!runs.length) updateRuns(); }
}

async function poll() {
  try {
    const before = board.kind, saved = board.savedCount;
    board = await api(`/api/state?after=${live.length ? sequence : 0}`);
    if (board.stream !== stream) { live = []; paused = null; sequence = 0; stream = board.stream; syncPause(); }
    for (const sample of board.samples) { live.push(sample); sequence = sample.seq; }
    if (live.length > 3300) live = live.slice(-3200);
    if (before !== board.kind && !replay) {
      if (board.kind === "micropython") setChannel("pitch");
      if (board.kind === "live") setChannel("pitch");
    }
    if (saved !== board.savedCount) refreshRuns();
    updateStatus(); scheduleDraw();
  } catch (error) {
    board = { ...initial, detail: "Dashboard service disconnected" };
    updateStatus(); scheduleDraw();
  } finally { setTimeout(poll, 220); }
}

window.addEventListener("hashchange", () => {
  const id = location.hash.split("/")[1];
  if (!id) {
    const wasReplay = Boolean(replay);
    if (replay?.download?.startsWith("blob:") && replay.kind !== "import") URL.revokeObjectURL(replay.download);
    request++; replay = null; replayPlaying = false; syncPlay();
    if (wasReplay && !pageRuns()) setChannel("pitch");
  }
  if (id && replay?.id !== id) {
    const match = [...runs, ...imported, demoRun].find((item) => item.id === id);
    if (match) openRun(match);
  }
  updateStatus(); updateRuns(); scheduleDraw();
});
for (const button of document.querySelectorAll("[data-channel]")) button.addEventListener("click", () => setChannel(button.dataset.channel));
$("window").addEventListener("change", scheduleDraw);
$("plot").addEventListener("pointermove", (event) => {
  if (!plotState?.points.length) return;
  const t = plotState.left + (event.offsetX - plotState.x0) / (plotState.x1 - plotState.x0) * plotState.extent;
  focus = nearest(plotState.points, t);
  showTooltip(focus); scheduleDraw();
});
$("plot").addEventListener("pointerleave", () => { focus = -1; $("plot-tooltip").hidden = true; scheduleDraw(); });
$("plot").addEventListener("keydown", (event) => {
  if (!["ArrowRight", "ArrowLeft"].includes(event.key) || !plotState?.points.length) return;
  event.preventDefault();
  focus = Math.max(0, Math.min(plotState.points.length - 1, focus + (event.key === "ArrowRight" ? 1 : -1)));
  showTooltip(focus); scheduleDraw();
});
$("plot").addEventListener("blur", () => { focus = -1; $("plot-tooltip").hidden = true; scheduleDraw(); });
$("pause-live").addEventListener("click", () => {
  paused = paused ? null : pointsForView().slice();
  syncPause();
  if (paused) notify("Chart paused. The USB monitor stays connected.");
  scheduleDraw();
});
$("export-live").addEventListener("click", exportLive);
$("play-replay").addEventListener("click", () => {
  if (!replay) return;
  replayPlaying = !replayPlaying;
  if (replayPlaying) {
    if (replayAt >= replay.points.at(-1).t) replayAt = replay.points[0].t;
    replayFrame = 0; playback();
  }
  syncPlay();
});
$("scrub").addEventListener("input", () => {
  if (!replay) return;
  replayAt = replay.points[0].t + +$("scrub").value / 1000 * (replay.points.at(-1).t - replay.points[0].t);
  scheduleDraw();
});
$("connect").addEventListener("click", () => { refreshDialog(); $("connection").showModal(); });
$("close-dialog").addEventListener("click", () => $("connection").close());
$("attach").addEventListener("click", async () => {
  try { await send("connect", $("ports").value); $("connection").close(); notify("Looking for Nano telemetry…"); }
  catch (error) { notify(error.message); }
});
$("attach-ble").addEventListener("click", async () => {
  try { await send("bluetooth"); $("connection").close(); notify("Looking for BalanceBot over Bluetooth…"); }
  catch (error) { notify(error.message); }
});
$("ble-pin").addEventListener("click", async () => {
  try {
    const { pin } = await send("ble-pin");
    $("pairing-pin").textContent = `Bluetooth pairing PIN ${pin}`;
    $("pairing-pin").hidden = false;
  } catch (error) { notify(error.message); }
});
$("stop-run").addEventListener("click", async () => {
  try { await send("stop-run"); notify("Stop requested. Keep supporting the robot."); }
  catch (error) { notify(error.message); }
});
$("save-reset").addEventListener("click", async () => {
  try { await send("reset"); $("connection").close(); notify("Saving the run and restarting…"); }
  catch (error) { notify(error.message); }
});
$("disconnect").addEventListener("click", async () => {
  try { await send("disconnect"); $("connection").close(); }
  catch (error) { notify(error.message); }
});
$("micro").addEventListener("click", async () => {
  try { await send(board.kind === "micropython" ? "stop-monitor" : "micropython"); $("connection").close(); }
  catch (error) { notify(error.message); }
});
$("zero-pitch").addEventListener("click", async () => {
  try { await send("zero-pitch"); notify("Upright zero set"); }
  catch (error) { notify(error.message); }
});
$("sync").addEventListener("click", async () => {
  try { await send("sync"); notify("Checking for new runs…"); }
  catch (error) { notify(error.message); }
});
$("bundle-export").addEventListener("click", async () => {
  try { await exportRuns(); } catch (error) { notify(error.message); }
});
$("bundle-import").addEventListener("click", () => $("bundle-file").click());
$("tools-remote").addEventListener("load", () => {
  if (location.hash === "#remote") $("tools-remote").contentWindow.focus();
});
$("bundle-file").addEventListener("change", async () => {
  const selected = $("bundle-file").files[0];
  if (!selected) return;
  try {
    const result = await api("/api/import-runs", {method:"POST", headers:{"Content-Type":"application/json"}, body:await selected.text()});
    await refreshRuns();
    notify(`${result.saved} saved. ${result.skipped} already present.`);
  } catch (error) { notify(error.message); }
  finally { $("bundle-file").value=""; }
});
$("import").addEventListener("click", () => $("import-file").click());
$("import-file").addEventListener("change", async () => {
  const file = $("import-file").files[0];
  if (!file) return;
  try {
    const points = importRows(await file.text());
    const item = { kind: "import", id: `import-${Date.now()}`, label: file.name, date: file.lastModified / 1000,
      points, duration_us: points.at(-1).t * 1e6, stop_reason: "Imported CSV", download: URL.createObjectURL(file) };
    imported = [item, ...imported];
    openRun(item);
  } catch (error) { notify(error.message); }
  finally { $("import-file").value = ""; }
});
new ResizeObserver(scheduleDraw).observe($("telemetry"));
setInterval(() => {
  if (mode() !== "demo" || pageRuns() || paused) return;
  demoTime += .1;
  demo.push(demoSample(demoTime));
  if (demo.length > 620) demo.shift();
  scheduleDraw();
}, 100);
setInterval(refreshRuns, 3500);
setChannel("pitch"); updateStatus(); updateRuns(); draw(); poll();
refreshRuns().then(() => {
  const id = location.hash.split("/")[1];
  const item = [...runs, demoRun].find((row) => row.id === id);
  if (item?.kind === "demo" && !hosted && !replay) openRun(item);
});
