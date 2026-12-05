import {loadPyodide} from "https://cdn.jsdelivr.net/pyodide/v0.27.7/full/pyodide.mjs";

let startup, session, timer, revision = 0;
let running = false, lastWall, budget = 0, stepMs = 5;

async function initialize() {
  const bundle = new URL("./engine.zip", import.meta.url);
  bundle.search = new URL(import.meta.url).search;
  const engine = fetch(bundle).then(response => {
    if (!response.ok) throw new Error("The physics engine could not be downloaded.");
    return response.arrayBuffer();
  });
  const [py, bytes] = await Promise.all([loadPyodide(), engine]);
  await py.loadPackage("numpy");
  py.unpackArchive(bytes, "zip", {extractDir: "/p5"});
  py.runPython("import sys\nsys.path.insert(0, '/p5')\nfrom balancebot.live import open_live");
  return py.globals.get("open_live");
}

function stop() {
  running = false;
  clearTimeout(timer);
}

function report(error) {
  stop();
  self.postMessage({revision, type:"error", message:String(error.message || error)});
}

function tick() {
  if (!running) return;
  const now = performance.now();
  budget = Math.min(160, budget + (now-lastWall));
  lastWall = now;
  const steps = Math.min(10, Math.floor(budget/stepMs));
  try {
    if (steps) {
      const samples = JSON.parse(session.advance_json(steps));
      budget -= steps*stepMs;
      if (samples.at(-1)?.failure) stop();
      self.postMessage({revision, type:"samples", samples});
    }
    if (running) timer = setTimeout(tick, Math.max(0, 27-(performance.now()-now)));
  } catch (error) { report(error); }
}

function resume() {
  if (running || !session || session.finished) return;
  running = true;
  budget = 0;
  lastWall = performance.now();
  timer = setTimeout(tick, 16);
}

async function reset(data) {
  stop();
  revision = data.revision;
  startup ??= initialize();
  const open = await startup;
  if (data.revision !== revision) return;
  session?.destroy();
  session = null;
  session = open(JSON.stringify(data.options));
  const initial = JSON.parse(session.initial_json());
  stepMs = 1000*initial.period;
  self.postMessage({revision, type:"ready", ...initial});
}

self.onmessage = async ({data}) => {
  try {
    if (data.type === "reset") {
      await reset(data);
      return;
    }
    if (data.revision !== revision || !session) return;
    switch (data.type) {
      case "pause":
        stop();
        self.postMessage({revision,type:"paused"});
        break;
      case "resume": resume(); break;
      case "controller": session.switch(data.controller); break;
      case "push": if (running) session.push(data.force); break;
    }
  } catch (error) {
    if (data.revision === revision) report(error);
  }
};
