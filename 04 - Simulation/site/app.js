import * as THREE from "three";
import {OrbitControls} from "three/addons/controls/OrbitControls.js";

const $ = id => document.getElementById(id);
const RAD = Math.PI / 180;
const HEIGHTS = {low: 0, mid: .012, high: .024};
const PLOT_SECONDS = 12;
const CSV_SECONDS = 120;
const settings = $("settings");
const scenario = $("scenario");
let worker, stage, sideStage, currentRun, latest, display, history = [];
let revision = 0, prepared = false, playback = "ready", resetTimer;
let drawAt = 0, chartAt = 0;

function displayOptions() {
  const floor = scenario.value === "floor";
  $("amount-field").hidden = floor;
  $("amount").disabled = floor;
  $("side-field").hidden = !floor;
  $("floor-field").hidden = !floor;
  $("floor-grip").disabled = !floor;
}

let meshRequest;

function robotParts() {
  meshRequest ??= (async () => {
    const response = await fetch(new URL("./robot.json.gz", import.meta.url));
    if (!response.ok) throw new Error("Assembly mesh unavailable");
    const bytes = new Uint8Array(await response.arrayBuffer());
    const compressed = bytes[0] === 0x1f && bytes[1] === 0x8b;
    const body = new Response(bytes);
    return compressed
      ? await new Response(body.body.pipeThrough(new DecompressionStream("gzip"))).json()
      : await body.json();
  })();
  return meshRequest;
}

class SideStage {
  constructor(container) {
    this.container = container;
    this.canvas = document.createElement("canvas");
    this.canvas.setAttribute("aria-label", "Animated side view of the MINI P5 assembly");
    this.context = this.canvas.getContext("2d");
    this.body = document.createElement("canvas");
    this.body.width = 420;
    this.body.height = 438;
    this.dirty = true;
    container.append(this.canvas);
    new ResizeObserver(() => { this.dirty = true; }).observe(container);
  }

  async load() {
    this.parts = (await robotParts()).filter(part => !/^(Left|Right)Wheel/.test(part.id))
      .sort((a, b) => a.center[2] - b.center[2]);
    this.rebuild();
  }

  select(battery) {
    if (battery === this.battery) return;
    this.battery = battery;
    this.rebuild();
  }

  rebuild() {
    if (!this.parts || !this.battery) return;
    const ctx = this.body.getContext("2d");
    ctx.setTransform(1,0,0,1,0,0);
    ctx.clearRect(0,0,this.body.width,this.body.height);
    ctx.setTransform(2,0,0,-2,210,402);
    for (const part of this.parts) {
      if (part.variant && (part.variant === "high") !== (this.battery === "high")) continue;
      const [cx, cy] = part.center;
      const y = cy + (part.moving ? HEIGHTS[this.battery]*1000 : 0);
      const {v, f} = part;
      ctx.beginPath();
      for (let i=0; i<f.length; i+=3) {
        const a=f[i]*3, b=f[i+1]*3, c=f[i+2]*3;
        // Project one face of each solid so shared triangles fill without seams.
        if ((v[b]-v[a])*(v[c+1]-v[a+1]) <= (v[b+1]-v[a+1])*(v[c]-v[a])) continue;
        ctx.moveTo(cx+v[a],y+v[a+1]);
        ctx.lineTo(cx+v[b],y+v[b+1]);
        ctx.lineTo(cx+v[c],y+v[c+1]);
        ctx.closePath();
      }
      ctx.fillStyle = part.color;
      ctx.fill();
    }
    this.dirty = true;
  }

  pose(sample) {
    this.sample = sample;
    this.dirty = true;
  }

  render() {
    if (!this.dirty || !this.sample || this.canvas.hidden) return;
    const {clientWidth:w,clientHeight:h} = this.container;
    if (!w || !h) return;
    const dpr = Math.min(devicePixelRatio,2);
    const dw = Math.round(w*dpr), dh = Math.round(h*dpr);
    if (this.canvas.width !== dw || this.canvas.height !== dh) {
      this.canvas.width = dw;
      this.canvas.height = dh;
    }
    const ctx = this.context, r = this.sample;
    const scale = Math.min(w/.42,h/.32), ground = h*.81;
    const center = w/2, x = center + Math.max(-.11,Math.min(.11,r.x)) * scale * .5;
    ctx.setTransform(dpr,0,0,dpr,0,0);
    ctx.clearRect(0,0,w,h);
    ctx.fillStyle = "#213944";
    ctx.fillRect(0,ground,w,h-ground);
    ctx.strokeStyle = "#557583";
    ctx.beginPath(); ctx.moveTo(0,ground); ctx.lineTo(w,ground); ctx.stroke();
    if (r.x_ref != null) {
      const reference = x + (r.x_ref-r.x)*scale;
      ctx.fillStyle = "#76ead0";
      ctx.fillRect(reference-10,ground+5,20,3);
    }
    ctx.save();
    ctx.translate(x,ground-r.z*scale);
    ctx.rotate(r.pitch*RAD);
    ctx.drawImage(this.body,-.105*scale,-.201*scale,.210*scale,.219*scale);
    ctx.restore();
    ctx.save();
    ctx.translate(x,ground-r.z*scale);
    ctx.rotate(r.r_absolute*RAD);
    const radius = .045*scale;
    ctx.beginPath();
    ctx.arc(0,0,radius,0,2*Math.PI);
    ctx.fillStyle = "#20292d";
    ctx.fill();
    ctx.strokeStyle = "#78919a";
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(0,0,radius*.63,0,2*Math.PI);
    ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0,0); ctx.lineTo(0,-radius*.88);
    ctx.strokeStyle = "#76ead0";
    ctx.stroke();
    ctx.restore();
    this.dirty = false;
  }
}

class Stage {
  constructor(container) {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color("#182b36");
    this.scene.fog = new THREE.Fog("#182b36", 1.2, 4);
    this.camera = new THREE.PerspectiveCamera(38, 1, .012, 15);
    this.renderer = new THREE.WebGLRenderer({antialias: true, alpha: false});
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 1.7));
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.32;
    this.renderer.domElement.setAttribute("aria-label", "3D animation of the installed MINI P5 assembly");
    container.append(this.renderer.domElement);
    this.orbit = new OrbitControls(this.camera, this.renderer.domElement);
    this.orbit.enableDamping = true;
    this.orbit.enablePan = false;
    this.orbit.minDistance = .27;
    this.orbit.maxDistance = 3;
    this.orbit.maxPolarAngle = Math.PI * .497;
    this.x = 0;
    this.dirty = true;
    this.root = new THREE.Group();
    this.chassis = new THREE.Group();
    this.wheels = {left: new THREE.Group(), right: new THREE.Group()};
    this.root.add(this.chassis, ...Object.values(this.wheels));
    this.scene.add(this.root);
    this.parts = [];
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(14, 5),
      new THREE.MeshStandardMaterial({color:"#2c465e", roughness: .92}));
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = -.001;
    this.scene.add(floor);
    const fine = new THREE.GridHelper(8, 80, "#54738d", "#39546c");
    fine.position.y = .0001;
    this.scene.add(fine);
    const centerline = new THREE.Line(new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-4,.0005,0), new THREE.Vector3(4,.0005,0),
    ]), new THREE.LineBasicMaterial({color:"#6ad8d9", opacity:.5, transparent:true}));
    this.scene.add(centerline);
    const stamp = document.createElement("canvas");
    stamp.width = stamp.height = 64;
    const paint = stamp.getContext("2d");
    const gradient = paint.createRadialGradient(32,32,4,32,32,32);
    gradient.addColorStop(0,"rgba(5, 14, 24, .64)");
    gradient.addColorStop(.62,"rgba(5, 14, 24, .28)");
    gradient.addColorStop(1,"rgba(5, 14, 24, 0)");
    paint.fillStyle = gradient;
    paint.fillRect(0,0,64,64);
    this.shadow = new THREE.Mesh(new THREE.PlaneGeometry(.23,.26),
      new THREE.MeshBasicMaterial({map:new THREE.CanvasTexture(stamp),transparent:true,depthWrite:false}));
    this.shadow.rotation.x = -Math.PI/2;
    this.shadow.position.y = .0004;
    this.scene.add(this.shadow);
    const marker = new THREE.Mesh(new THREE.RingGeometry(.023,.027,36),
      new THREE.MeshBasicMaterial({color:"#9cf3d8",side:THREE.DoubleSide}));
    marker.rotation.x = -Math.PI/2;
    marker.position.set(0,.0008,0);
    this.scene.add(marker);
    this.pushArrow = new THREE.ArrowHelper(new THREE.Vector3(1,0,0), new THREE.Vector3(),
      .13, 0xffba66, .035, .025);
    this.pushArrow.visible = false;
    this.scene.add(this.pushArrow);
    this.marker = marker;
    this.scene.add(new THREE.HemisphereLight("#daeaff", "#60778e", 2.05));
    const light = new THREE.DirectionalLight("#fff2db", 2.25);
    light.position.set(.3,.8,.45);
    this.scene.add(light);
    this.setView(false);
    const resize = () => {
      const w = container.clientWidth, h = container.clientHeight;
      if (!w || !h) return;
      const previous = this.framingDistance();
      this.renderer.setSize(w, h, false);
      this.camera.aspect = w / h;
      this.camera.position.sub(this.orbit.target)
        .multiplyScalar(this.framingDistance() / previous).add(this.orbit.target);
      this.camera.updateProjectionMatrix();
      this.dirty = true;
      this.render();
    };
    new ResizeObserver(resize).observe(container);
    resize();
  }

  async load() {
    const parts = await robotParts();
    for (const part of parts) {
      const [cx, cy, cz] = part.center;
      const shape = new THREE.BufferGeometry();
      const vertices = new Float32Array(part.v);
      const tire = part.label.includes("90 mm wheel");
      if (tire) {
        // The vendor surface includes tread beyond the nominal rolling radius.
        // Use the model's radius so the displayed tread meets the floor.
        let max = 0;
        for (let i = 0; i < vertices.length; i += 3)
          max = Math.max(max, Math.hypot(vertices[i]+cx, vertices[i+1]+cy));
        const scale = 45/max;
        for (let i = 0; i < vertices.length; i += 3) {
          vertices[i] = (vertices[i]+cx)*scale-cx;
          vertices[i+1] = (vertices[i+1]+cy)*scale-cy;
        }
      }
      for (let i = 0; i < vertices.length; i++) vertices[i] *= .001;
      shape.setAttribute("position", new THREE.BufferAttribute(vertices,3));
      shape.setIndex(part.f);
      shape.computeVertexNormals();
      const motor = part.label.includes("StepperOnline");
      const metal = part.section === "Fasteners" || motor;
      if (motor) {
        // Painted stator stack between the two cast end plates.
        const paint = new THREE.Color("#292e34"), cap = new THREE.Color("#aab2ba");
        const colors = new Float32Array(vertices.length);
        for (let i=0;i<vertices.length;i+=3) {
          const lateral = Math.abs(vertices[i+2] + cz*.001);
          (lateral > .020 && lateral < .053 ? paint : cap).toArray(colors,i);
        }
        shape.setAttribute("color",new THREE.BufferAttribute(colors,3));
      }
      const color = tire ? "#242a31" : motor ? "#fff" : part.color;
      const material = new THREE.MeshStandardMaterial({color, roughness: metal ? .42 : .69,
        vertexColors:motor, metalness: metal ? .34 : .07, side: THREE.DoubleSide});
      const mesh = new THREE.Mesh(shape, material);
      mesh.position.set(cx*.001, cy*.001, cz*.001);
      const side = part.id.startsWith("LeftWheel") ? "left" : part.id.startsWith("RightWheel") ? "right" : null;
      (side ? this.wheels[side] : this.chassis).add(mesh);
      this.parts.push({mesh, y: cy*.001, moving: part.moving, variant: part.variant});
    }
    this.select(currentRun?.battery || "mid");
    this.render();
  }

  select(battery) {
    this.dirty = true;
    for (const {mesh, y, moving, variant} of this.parts) {
      mesh.position.y = y + (moving ? HEIGHTS[battery] : 0);
      mesh.visible = !variant || (variant === "high") === (battery === "high");
    }
  }

  framingDistance() {
    const vertical = this.camera.fov * RAD / 2;
    const horizontal = Math.atan(Math.tan(vertical) * this.camera.aspect);
    return .195 / Math.sin(Math.min(vertical, horizontal));
  }

  setView(side) {
    this.dirty = true;
    this.orbit.target.set(this.x, .108, 0);
    const direction = new THREE.Vector3(side ? 0 : .38, side ? 0 : .157, .51);
    this.camera.position.copy(this.orbit.target).add(direction.setLength(this.framingDistance()));
    this.orbit.enableRotate = !side;
    document.querySelector(".scene-hint").textContent = side ? "Scroll to zoom" : "Drag to orbit · Scroll to zoom";
    this.orbit.update();
    $("orbit").setAttribute("aria-pressed", String(!side));
    $("sideview").setAttribute("aria-pressed", String(side));
  }

  pose(r) {
    this.dirty = true;
    this.root.position.set(r.x,r.z,0);
    this.chassis.rotation.z = -r.pitch * RAD;
    this.wheels.left.rotation.z = -r.l_absolute * RAD;
    this.wheels.right.rotation.z = -r.r_absolute * RAD;
    this.shadow.position.x = r.x + .04 * Math.sin(r.pitch*RAD);
    this.shadow.material.opacity = Math.max(.35,1-(r.z-.045)*7);
    this.marker.visible = r.x_ref != null;
    if (this.marker.visible) this.marker.position.x = r.x_ref;
    const direction = Math.sign(r.force_n);
    this.pushArrow.visible = direction !== 0;
    if (direction) {
      const length = .07 + Math.abs(r.force_n)*.011;
      const height = .13;
      this.pushArrow.position.set(r.x + Math.sin(r.pitch*RAD)*height - direction*length,
        r.z + Math.cos(r.pitch*RAD)*height,0);
      this.pushArrow.setDirection(new THREE.Vector3(direction,0,0));
      this.pushArrow.setLength(length,.032,.025);
    }
    const targetX = r.x * .84;
    this.camera.position.x += targetX-this.x;
    this.orbit.target.x += targetX-this.x;
    this.x = targetX;
  }

  render() {
    if (this.renderer.domElement.hidden) return;
    const moved = this.orbit.update();
    if (moved || this.dirty) this.renderer.render(this.scene,this.camera);
    this.dirty = false;
  }
}

class Plot {
  constructor(id, series, scale) {
    this.canvas = $(id);
    this.series = series;
    this.scale = scale;
    this.ctx = this.canvas.getContext("2d");
    new ResizeObserver(() => this.refresh()).observe(this.canvas);
  }

  refresh() {
    const w = this.canvas.clientWidth, height = this.canvas.clientHeight;
    if (w <= 50) return;
    const dpi = Math.min(devicePixelRatio,2);
    const pixelWidth = Math.round(w*dpi), pixelHeight = Math.round(height*dpi);
    if (this.canvas.width !== pixelWidth || this.canvas.height !== pixelHeight) {
      this.canvas.width = pixelWidth;
      this.canvas.height = pixelHeight;
    }
    const c = this.ctx, left = 39, right = w-10, top = 9, bottom = height-21;
    const elapsed = latest?.t ?? 0;
    const end = Math.max(3, Math.ceil(elapsed), elapsed);
    const start = Math.max(0,end-PLOT_SECONDS);
    const span = end-start;
    const recent = history.slice(-Math.ceil(PLOT_SECONDS/(currentRun?.period ?? .005))-1)
      .filter(row => row.t >= start);
    let low = Infinity, high = -Infinity;
    for (const row of recent) {
      for (const key of this.series) {
        if (row[key] == null) continue;
        low = Math.min(low,row[key]*this.scale);
        high = Math.max(high,row[key]*this.scale);
      }
    }
    const hasValues = Number.isFinite(low);
    const center = hasValues ? (low+high)/2 : 0;
    const range = hasValues ? Math.max((high-low)*.58,1) : 1;
    const theme = getComputedStyle(this.canvas);
    const color = name => theme.getPropertyValue(name).trim();
    const x = t => left+(right-left)*(t-start)/span;
    const y = v => bottom-(bottom-top)*(v-center+range)/(2*range);
    c.setTransform(dpi,0,0,dpi,0,0);
    c.clearRect(0,0,w,height);
    c.font = "10px system-ui";
    c.lineWidth = 1;
    for (let i=0; i<=3; i++) {
      const pos = bottom-i*(bottom-top)/3;
      c.fillStyle = color("--muted");
      c.textAlign = "right";
      c.fillText((center-range+i*2*range/3).toFixed(range < 3 ? 1 : 0),left-5,pos+3);
      c.strokeStyle = color("--line");
      c.beginPath(); c.moveTo(left,pos); c.lineTo(right,pos); c.stroke();
    }
    c.textAlign = "center";
    for (let i=0; i<=4; i++) {
      const t = start+span*i/4;
      c.fillText(t.toFixed(span < 8 ? 1 : 0)+(i===4?" s":""),Math.min(right-5,x(t)),height-6);
    }
    for (let i=this.series.length-1; i>=0; i--) {
      const key = this.series[i];
      c.strokeStyle = color(["--plot-motion","--plot-estimate","--plot-reference"][i]);
      c.lineWidth = [2,1.25,1][i];
      c.setLineDash([[],[4,4],[3,3]][i]);
      c.beginPath();
      let segment = false;
      for (const row of recent) {
        if (row[key] == null) { segment = false; continue; }
        const px=x(row.t), py=y(row[key]*this.scale);
        if (segment) c.lineTo(px,py);
        else c.moveTo(px,py);
        segment = true;
      }
      c.stroke();
    }
    c.setLineDash([]);
  }
}

const plots = [new Plot("pitch-plot", ["pitch","pitch_est","pitch_physical_ref"], 1),
  new Plot("position-plot", ["x","x_est","x_ref"], 100)];
const status = $("live-state");
const startConfig = $("start-config");
const pushButtons = [$("push-back"), $("push-forward")];

function send(type, data = {}) { worker?.postMessage({revision,type,...data}); }

function syncControls() {
  const active = playback === "playing" && !document.hidden && !window.frameElement?.hidden;
  $("play").disabled = ["starting","playing","pausing"].includes(playback);
  $("pause").disabled = !active;
  for (const button of pushButtons) button.disabled = !active || latest?.phase !== "Balancing";
  const label = {
    ready:"Ready", starting:"Starting…", playing:active ? "Live" : "Paused",
    pausing:"Pausing…", paused:"Paused", stopped:capitalize(latest?.failure || "Stopped"),
    error:"Couldn’t start",
  }[playback];
  status.dataset.state = active ? "live" : playback;
  if (status.textContent !== label) status.textContent = label;
}

function addSamples(samples) {
  if (!samples.length) return;
  const previous = latest;
  history.push(...samples);
  const capacity = Math.floor(CSV_SECONDS/currentRun.period)+1;
  if (history.length > capacity) history.splice(0,history.length-capacity);
  latest = samples.at(-1);
  $("download").disabled = latest.t === 0;
  if (latest.failure) {
    playback = "stopped";
    drawSample();
  }
  if (!previous || latest.phase !== previous.phase || latest.failure) syncControls();
}

function capitalize(text) { return text[0].toUpperCase()+text.slice(1); }

function fail(message) {
  prepared = false;
  playback = "error";
  status.title = message;
  $("engine-error").textContent = message;
  $("engine-error").hidden = false;
  worker?.terminate();
  worker = null;
  syncControls();
}

function setPose(data) {
  currentRun = data;
  latest = data.sample;
  stage?.select(data.battery);
  sideStage?.select(data.battery);
  $("view-subtitle").textContent = capitalize(data.battery)+" mount · "+data.mass_kg.toFixed(3)+" kg";
  drawSample();
}

function createWorker() {
  const url = new URL("./worker.js", import.meta.url);
  url.search = new URL(import.meta.url).search;
  worker = new Worker(url, {type:"module"});
  worker.onmessage = ({data}) => {
    if (data.revision !== revision) return;
    if (data.type === "error") return fail(data.message);
    if (data.type === "paused" && playback === "pausing") {
      if (latest && display !== latest) drawSample();
      playback = "paused";
      syncControls();
    }
    if (data.type === "ready") {
      prepared = true;
      setPose(data);
      addSamples([data.sample]);
      for (const plot of plots) plot.refresh();
      send("controller",{controller:settings.elements.controller.value});
      if (playback === "starting") {
        playback = "playing";
        if (!document.hidden) send("resume");
      }
      syncControls();
    } else if (data.type === "samples") addSamples(data.samples);
  };
  worker.onerror = error => fail(error.message || "The browser could not load the worker.");
}

function optionsForStart() {
  const options = Object.fromEntries(new FormData(settings));
  options.amount = scenario.value === "floor" ? Number($("side").value) : Number(options.amount);
  options.extra_mass_g = Number(options.extra_mass_g);
  options.voltage = Number(options.voltage);
  if (options.floor_grip) options.floor_grip = Number(options.floor_grip);
  return options;
}

function restart({play = false, keepPreview = false, delay = 0} = {}) {
  clearTimeout(resetTimer);
  resetTimer = undefined;
  send("pause");
  revision++;
  prepared = false;
  playback = play ? "starting" : "ready";
  status.removeAttribute("title");
  $("engine-error").hidden = true;
  history = [];
  $("download").disabled = true;
  if (!keepPreview) {
    latest = display = null;
    $("time").value = "0.00 s";
    $("phase").hidden = true;
    $("result-note").textContent = "";
    for (const id of ["m-outcome","m-position","m-lean","m-mass"]) $(id).textContent = "—";
  }
  for (const plot of plots) plot.refresh();
  syncControls();
  // During typing a number may be empty. Pause immediately, then wait for a
  // valid starting condition. Play and Reset surface native field validation.
  if ([...settings.elements].some(field => field.validity && !field.validity.valid)) return;
  try {
    if (!worker) createWorker();
    const options = optionsForStart();
    const prepare = () => {
      resetTimer = undefined;
      send("reset", {options});
    };
    if (delay) resetTimer = setTimeout(prepare,delay);
    else prepare();
  } catch (error) { fail(error.message); }
}

function play() {
  if (!settings.reportValidity()) return;
  if (playback === "stopped" || playback === "error" || resetTimer) {
    restart({play:true});
    return;
  }
  playback = prepared ? "playing" : "starting";
  if (prepared && !document.hidden) send("resume");
  syncControls();
}

function drawSample() {
  $("time").value = latest.t.toFixed(2)+" s";
  const phase = latest.force_n ? "Push "+(latest.force_n > 0 ? "forward" : "back")+" · "+Math.abs(latest.force_n)+" N" :
    latest.phase === "Balancing" || latest.failure ? "" : latest.phase;
  $("phase").textContent = phase;
  $("phase").hidden = !phase;
  $("m-outcome").textContent = latest.controller;
  $("m-position").previousElementSibling.textContent = latest.x_ref != null ? "Position error" : "Axle travel";
  $("m-position").textContent = ((latest.x-(latest.x_ref ?? 0))*100).toFixed(1)+" cm";
  $("m-lean").textContent = (latest.pitch-latest.pitch_physical_ref).toFixed(1)+"°";
  $("m-mass").textContent = latest.voltage.toFixed(2)+" V";
  $("result-note").textContent = latest.phase_losses+" phase losses · "+(latest.slip ? "Tire slip" : "No slip detected");
  stage?.pose(latest);
  sideStage?.pose(latest);
  display = latest;
}

function tick(time) {
  if (latest && display !== latest && time-drawAt >= 22) {
    drawAt = time;
    drawSample();
  }
  if (latest && chartAt <= drawAt && (time-chartAt >= 100 || latest.failure)) {
    for (const plot of plots) plot.refresh();
    chartAt = time;
  }
  stage?.render();
  sideStage?.render();
  requestAnimationFrame(tick);
}

settings.addEventListener("submit", event => { event.preventDefault(); });
settings.addEventListener("invalid", event => {
  startConfig.open = true;
  if (event.target.closest(".start-config-body details")) event.target.closest("details").open = true;
}, true);
startConfig.addEventListener("input", event => {
  if (event.target === scenario) displayOptions();
  restart({delay:120});
});
for (const radio of settings.querySelectorAll('input[name="controller"]')) {
  radio.addEventListener("change", () => send("controller",{controller:radio.value}));
}
$("push-force").addEventListener("input", event => $("force-value").value = event.target.value+" N");
pushButtons.forEach((button,index) => button.addEventListener("click", () => {
  send("push",{force:(index ? 1 : -1)*Number($("push-force").value)});
}));
$("play").addEventListener("click", play);
$("pause").addEventListener("click", () => {
  playback = "pausing";
  send("pause");
  syncControls();
});
$("reset").addEventListener("click", () => {
  if (settings.reportValidity()) restart();
});
function updateVisibility() {
  const hidden = document.hidden || window.frameElement?.hidden;
  if (playback === "playing") send(hidden ? "pause" : "resume");
  syncControls();
}

document.addEventListener("visibilitychange", updateVisibility);
if (window.frameElement) {
  new MutationObserver(updateVisibility).observe(window.frameElement, {attributes:true, attributeFilter:["hidden"]});
}
function showSide(side) {
  sideStage.canvas.hidden = !side;
  if (stage) stage.renderer.domElement.hidden = side;
  $("orbit").setAttribute("aria-pressed", String(!side));
  $("sideview").setAttribute("aria-pressed", String(side));
  document.querySelector(".scene-hint").hidden = side;
  sideStage.dirty = true;
}

$("orbit").addEventListener("click", () => {
  showSide(false);
  stage.setView(false);
});
$("sideview").addEventListener("click", () => showSide(true));
$("download").addEventListener("click", () => {
  if (!history.length) return;
  const keys = Object.keys(history[0]);
  const rows = history.map(row => keys.map(key=>row[key] ?? "").join(","));
  const url = URL.createObjectURL(new Blob([[keys.join(","), ...rows].join("\n")+"\n"], {type:"text/csv"}));
  const link = document.createElement("a");
  link.href = url;
  link.download = "balancebot-live.csv";
  link.click();
  setTimeout(()=>URL.revokeObjectURL(url),500);
});
displayOptions();
if (matchMedia("(max-width:650px)").matches) startConfig.open = false;
setPose(JSON.parse($("initial-state").textContent));
restart({keepPreview:true});
const scene = $("scene");
sideStage = new SideStage(scene);
sideStage.select(currentRun.battery);
sideStage.pose(latest);
sideStage.load().catch(error => showSceneError(error.message));
try {
  stage = new Stage(scene);
  stage.load().then(() => {
    if (latest) stage.pose(latest);
  }).catch(error => showSceneError(error.message));
  showSide(false);
} catch {
  $("orbit").disabled = true;
  $("orbit").title = "3D requires WebGL";
  showSide(true);
}
function showSceneError(message) {
  const notice = document.createElement("span");
  notice.className = "scene-error";
  notice.textContent = message;
  $("scene").append(notice);
}
requestAnimationFrame(tick);
