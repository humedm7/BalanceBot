import { axes, stick } from "./remote_protocol.mjs";
import {siteApi} from "./site-transport.mjs";

const $ = (id) => document.getElementById(id);
const embedded = window.parent !== window;
const hosted = document.querySelector('meta[name="balancebot-hosted"]') !== null;
if (embedded) document.body.classList.add("dashboard-embedded");
const keys = new Set();
const arrows = new Set(["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"]);
const zero = { forward: 0, turn: 0 };
let sample, pointer, manual = zero, lastSent = zero, connected = false, running = false;
let nextSample = 0, lastSeq = 0, stream;
const joystick = $("joystick");
const message = (text) => { $("message").textContent = text; };

function requested() {
  return connected && sample?.mode === "armed" && !document.hidden && (!embedded || parent.location.hash === "#remote") ? (pointer === undefined ? axes(keys) : manual) : zero;
}
function paint() {
  const {forward, turn} = requested();
  $("thumb").style.setProperty("--x", `${turn * 118}%`);
  $("thumb").style.setProperty("--y", `${-forward * 118}%`);
  $("thumb").classList.toggle("moving", Boolean(forward || turn));
}
function release() {
  keys.clear();
  pointer = undefined;
  manual = zero;
  paint();
}
for (const event of ["blur", "pagehide"]) window.addEventListener(event, release);
document.addEventListener("visibilitychange", release);
window.addEventListener("message", (event) => {
  if (event.origin === location.origin && event.source === parent && event.data === "balancebot-release") release();
});
window.addEventListener("keydown", (event) => {
  if (!arrows.has(event.key) || event.target.closest("button, input, a")) return;
  event.preventDefault();
  if (connected && sample?.mode === "armed") keys.add(event.key);
  paint();
});
window.addEventListener("keyup", (event) => { keys.delete(event.key); paint(); });
function move(event) {
  const bounds = joystick.getBoundingClientRect();
  manual = stick((event.clientX - bounds.left - bounds.width / 2) / (bounds.width * .36),
    (event.clientY - bounds.top - bounds.height / 2) / (bounds.height * .36));
  paint();
}
joystick.addEventListener("pointerdown", (event) => {
  if (pointer !== undefined || !connected || sample?.mode !== "armed") return;
  event.preventDefault();
  pointer = event.pointerId;
  joystick.setPointerCapture(pointer);
  joystick.focus();
  move(event);
});
joystick.addEventListener("pointermove", (event) => { if (pointer === event.pointerId) move(event); });
for (const event of ["pointerup", "pointercancel", "lostpointercapture"]) joystick.addEventListener(event, (input) => {
  if (pointer === input.pointerId) release();
});
$("stop").addEventListener("click", release);

async function api(path, payload) {
  const options = payload ? {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(payload)} : undefined;
  if (embedded && parent.balancebotApi) return parent.balancebotApi(path, options);
  if (hosted) return siteApi(path, options);
  const response = await fetch(path,options);
  const data = await response.json();
  if (!response.ok) throw new Error(data.error);
  return data;
}

$("stop-run").addEventListener("click", async () => {
  release();
  lastSent = zero;
  try {
    await api("/api/control", {action:"stop-run"});
    message("Stop requested. Keep supporting the robot.");
  } catch (error) { message(error.message); }
});

function display(state) {
  const wasArmed = sample?.mode === "armed";
  connected = state.kind === "live";
  if (!connected || stream !== state.stream) sample = undefined;
  stream = state.stream;
  if (connected && state.samples.length) {
    sample = state.samples.at(-1);
    lastSeq = sample.seq;
  }
  $("stop-run").disabled = !connected || sample?.mode !== "armed";
  if (wasArmed && sample?.mode !== "armed") release();
  $("connection").textContent = connected ? (state.transport === "bluetooth" ? "Bluetooth connected" : "USB connected") : "Disconnected";
  $("mode").textContent = sample?.mode === "armed" ? "Balancing" : sample ? "Idle" : "—";
  $("pitch").textContent = Number.isFinite(sample?.pitch) ? `${sample.pitch.toFixed(1)}°` : "—";
  $("wheel").textContent = Number.isFinite(sample?.shaft) ? `${Math.round(sample.shaft*1600/(2*Math.PI))} STEP/s` : "—";
}

async function tick() {
  if (running) return;
  running = true;
  try {
    if (embedded && parent.location.hash !== "#remote" && !lastSent.forward && !lastSent.turn) return;
    if (performance.now() >= nextSample) {
      nextSample = performance.now()+160;
      display(await api(`/api/state?after=${lastSeq}`));
    }
    const command = requested();
    if (connected && sample?.mode === "armed" && (command.forward || command.turn || lastSent.forward || lastSent.turn)) {
      await api("/api/control",{action:"drive",...command});
      lastSent = command;
    } else if (!connected || sample?.mode !== "armed") lastSent=zero;
  } catch (error) { release(); message(error.message); }
  finally { running=false; setTimeout(tick,75); }
}

$("connect").addEventListener("click", async () => {
  try {
    await api("/api/control",{action:"bluetooth"});
    joystick.focus();
  } catch (error) { message(error.message); }
});
tick();
