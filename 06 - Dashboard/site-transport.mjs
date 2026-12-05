import { RobotBluetooth, runMetadata } from "./remote_protocol.mjs";
import {liveRecording, rawRecording, trialRecording, wireFields as fields, wireReading} from "./recording.mjs";

const robot = new RobotBluetooth();
const fileWindow = 2048;
const cloudPath = "/api/cloud/runs";
const dirty = new Map();
let cloudRuns = [], cloudStatus = "Checking shared library…", syncInFlight, backfilled = false;
let pendingStop;
let storage, library, loop = false, transfer, pendingDrive, stream = 0, seq = 0, savedCount = 0;
let status = "offline", queue = "offline", detail = "Connect over Bluetooth", error = "", nextQueue = 0;
let samples = [], liveId, live = [], lastSample, nextFlush = 0, config = "";

function store() {
  storage ??= new Promise((resolve, reject) => {
    const request = indexedDB.open("balancebot-runs", 1);
    request.onupgradeneeded = () => request.result.createObjectStore("runs", {keyPath:"id"});
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error);
  });
  return storage;
}
async function rows() {
  const db = await store();
  return new Promise((resolve, reject) => {
    const request = db.transaction("runs").objectStore("runs").getAll();
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error);
  });
}
const summary = (r) => ({id:r.id, kind:"balance", date:r.savedAt/1000,
  duration_us:r.duration && r.duration*1e6, stop_reason:r.reason || "Live capture"});
function summaries() {
  return library ??= rows().then((entries) => new Map(entries.map((r) => [r.id, summary(r)])));
}
async function fetchCloud(path, options) {
  const response = await fetch(cloudPath + path, {signal:AbortSignal.timeout(10000), ...options});
  if (!response.ok) throw new Error(`Shared library request failed (${response.status})`);
  return response;
}
async function sha256(body) {
  const bytes = typeof body === "string" ? new TextEncoder().encode(body) : body;
  const digest = await crypto.subtle.digest("SHA-256", bytes);
  return Array.from(new Uint8Array(digest), byte => byte.toString(16).padStart(2,"0")).join("");
}
async function syncCloud() {
  if (syncInFlight) return syncInFlight;
  syncInFlight = (async () => {
    try {
      if (!backfilled) {
        for (const row of await rows()) if (!dirty.has(row.id)) dirty.set(row.id, row);
        backfilled = true;
      }
      cloudRuns = await (await fetchCloud("")).json();
      for (const [id, row] of dirty) {
        const date = {"X-BalanceBot-Captured-Ms":String(row.savedAt)};
        for (const [variant, body] of [["raw",row.bytes],["live",row.live]]) {
          if (!body) continue;
          const digest = (variant === "raw" && row.digest) || await sha256(body);
          const prior = cloudRuns.find((run)=>run.id===id && run.variant===variant);
          if (prior?.digest === digest) continue;
          const response = await fetchCloud(`/${id}/${variant}`, {method:"PUT",headers:date,body});
          const saved = await response.json();
          if (saved.id !== id || saved.variant !== variant || (variant === "raw" && saved.digest !== digest)) {
            throw new Error("Shared library did not confirm the uploaded recording");
          }
          cloudRuns = [...cloudRuns.filter((run)=>run.id!==id || run.variant!==variant),saved];
        }
        if (dirty.get(id) === row) dirty.delete(id);
      }
      cloudStatus = "Shared library up to date";
    } catch {
      cloudStatus = "Shared library offline · this device keeps its copies";
    }
  })().finally(() => { syncInFlight = null; });
  return syncInFlight;
}
async function libraryRuns() {
  const local = await summaries();
  void syncCloud();
  const visible = new Map(local);
  for (const run of cloudRuns) {
    if (run.variant === "raw" || !cloudRuns.some((item)=>item.id===run.id && item.variant==="raw")) {
      visible.set(run.id, {...run, kind:"balance"});
    }
  }
  return [...visible.values()].sort((a,b)=>b.date-a.date);
}
async function replayRun(id) {
  const local = await getRun(id);
  const remote = cloudRuns.find((run)=>run.id===id && run.variant==="raw") || cloudRuns.find((run)=>run.id===id);
  let recording;
  if (local?.bytes) recording = rawRecording(new Uint8Array(local.bytes).buffer,id,true);
  else if (remote) {
    try {
      const buffer = await (await fetchCloud(`/${id}/${remote.variant}`)).arrayBuffer();
      const decode = {raw:rawRecording, live:liveRecording, trial:trialRecording};
      recording = decode[remote.variant](buffer,id,true);
    } catch (error) { if (!local?.live) throw error; }
  }
  if (!recording && local?.live) recording = liveRecording(new TextEncoder().encode(local.live).buffer,id,true);
  if (!recording) throw new Error("This run is unavailable on this device");
  return {points:recording.points, download:URL.createObjectURL(new Blob([recording.csv],{type:"text/csv"}))};
}
async function getRun(id) {
  const db = await store();
  return new Promise((resolve, reject) => {
    const request = db.transaction("runs").objectStore("runs").get(id);
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error);
  });
}
async function merge(record) {
  const db = await store();
  const entries = await summaries();
  return new Promise((resolve, reject) => {
    const transaction = db.transaction("runs", "readwrite", {durability:"strict"});
    const item = transaction.objectStore("runs");
    const before = item.get(record.id);
    let merged;
    before.onsuccess = () => {
      merged = {savedAt:Date.now(), ...before.result, ...record};
      item.put(merged);
    };
    transaction.oncomplete = () => {
      entries.set(record.id, summary(merged));
      dirty.set(record.id, merged);
      resolve();
    };
    transaction.onabort = () => reject(transaction.error || new Error("Could not save the run"));
  });
}
async function flush() {
  if (liveId && live.length) await merge({id:liveId, live:fields.join(",")+"\n"+live.join("\n")+"\n"});
}
async function record(line) {
  if (!line.startsWith("T ")) return;
  const csv = line.slice(2);
  const values = csv.split(",");
  if (values.length < 26 || values[0] === lastSample) return;
  lastSample = values[0];
  const elapsedIndex = fields.indexOf("run_elapsed_us");
  const id = values[fields.indexOf("run_id")];
  const active = values[1] === "armed" && /^[0-9a-f]{16}$/.test(id || "") && id !== "0000000000000000";
  if (liveId && (!active || liveId !== id)) { await flush(); liveId = null; live = []; pendingDrive = null; }
  if (active) {
    if (liveId !== id) {
      liveId = id;
      const previous = await getRun(id);
      live = previous?.live?.trim().split("\n").slice(1) || [];
    }
    const elapsed = +values[elapsedIndex];
    const prior = live.at(-1)?.split(",")[elapsedIndex];
    if (prior === undefined || elapsed > +prior) live.push(csv);
    while (live.length > 400 || (live.length > 1 && elapsed - +live[0].split(",")[elapsedIndex] > 30e6)) live.shift();
    if (Date.now() >= nextFlush) { await flush(); nextFlush = Date.now() + 500; }
  }
  const sample = {seq:++seq,...wireReading(values)};
  samples.push(sample);
  if (samples.length > 650) samples = samples.slice(-600);
}
async function download() {
  if (!transfer) {
    if (Date.now() < nextQueue) return;
    nextQueue = Date.now() + 1600;
    const response = await robot.request("log next");
    if (response === "LOG empty") { queue = "empty"; return; }
    if (response === "LOG busy") return;
    const m = /^LOG next ([0-9a-f]{16}) (\d+) ([0-9a-f]{8})$/.exec(response);
    if (!m || +m[2]<164 || +m[2]>4*1024*1024+164) throw new Error(response);
    const [,id,size,crc] = m;
    const cached = await getRun(id);
    const known = cached?.crc === crc && cached.bytes?.length === +size ? cached : null;
    transfer = {id,crc,count:known ? +size : 0,bytes:known?.bytes || new Uint8Array(+size),
      failures:0, proofRetry:0};
  }
  const job = transfer;
  const {id,crc,count,bytes} = job;
  if (count < bytes.length && !job.digest) {
    const archived = cloudRuns.find((run)=>run.id===id && run.variant==="raw");
    if (archived && !job.proofChecked) {
      queue = "checking-cloud";
      if (Date.now() < job.proofRetry) return;
      job.proofRetry = Date.now() + 350;
      const proof = await robot.request(`log proof ${id}`);
      if (proof === `LOG proof ${id} ${archived.digest}`) job.digest = archived.digest;
      if (proof === "LOG busy" || proof === "LOG hashing") {
        job.proofDeadline ??= Date.now() + 5000;
        if (Date.now() < job.proofDeadline) return;
      }
      job.proofChecked = true;
    }
  }
  if (count < bytes.length && !job.digest) {
    queue = "transferring";
    if (robot.fileData && job.failures < 3) {
      if (job.window && count < job.window.end && performance.now() < job.window.deadline) return;
      if (job.window) job.failures = count > job.window.start ? 0 : job.failures + 1;
      if (job.failures < 3) {
        const end = Math.min(bytes.length,count + fileWindow);
        job.window = {start:count,end,deadline:performance.now()+650};
        await robot.startFile(id,count,(offset, data) => {
          if (transfer === job && offset === job.count && offset+data.length <= end) {
            bytes.set(data,offset);
            job.count += data.length;
          }
        });
        return;
      }
      robot.fileSink = null;
    }
    const response = await robot.request(`log read ${id} ${count}`);
    if (response === "LOG busy") return;
    const prefix = `LOG data ${id} ${count} `;
    const hex = response.slice(prefix.length);
    if (!response.startsWith(prefix) || !/^(?:[0-9a-f]{2})+$/.test(hex) || hex.length/2 > bytes.length-count) {
      transfer = null; throw new Error("Run transfer interrupted");
    }
    bytes.set(hex.match(/../g).map((pair)=>parseInt(pair,16)),count);
    transfer.count += hex.length/2;
    return;
  }
  if (!transfer.digest) {
    const metadata = runMetadata(bytes,parseInt(crc,16),id);
    transfer.digest = await sha256(bytes);
    await merge({id,crc,bytes,digest:transfer.digest,...metadata});
    void syncCloud();
  }
  queue = "awaiting-cloud";
  if (!cloudRuns.some((run)=>run.id===id && run.variant==="raw" && run.digest===transfer.digest)) return;
  const response = await robot.request(`log ack ${id} ${crc}`);
  if (response === "LOG busy") return;
  if (response !== `LOG cleared ${id}`) { transfer=null; throw new Error(response); }
  transfer=null; nextQueue=0; queue="saved"; savedCount++;
}
const delay = (ms) => new Promise((r)=>setTimeout(r,ms));

async function pump() {
  if (loop) return;
  loop=true;
  let nextSample=0;
  try {
    while (robot.connected) {
      if (Date.now() >= nextSample) {
        await record(await robot.sampleLine());
        nextSample=Date.now()+100;
      }
      if (pendingStop) {
        const stop = pendingStop;
        try {
          const response = await robot.request("stop");
          if (response !== "OK stop") throw new Error("The Nano rejected the stop request");
          stop.resolve({ok:true});
        } catch (error) { stop.reject(error); }
        finally { pendingStop = null; pendingDrive = null; }
      } else if (pendingDrive) {
        const {forward,turn,at}=pendingDrive;
        pendingDrive=null;
        if (Date.now()-at <= 200 && samples.at(-1)?.mode==="armed") {
          await robot.request(`drive ${forward.toFixed(3)} ${turn.toFixed(3)}`);
        }
      } else if (samples.at(-1)?.mode==="idle") {
        try { await download(); } catch (e) { queue="error"; error=e.message; transfer=null; nextQueue=Date.now()+1800; }
      } else if (samples.at(-1)?.mode==="armed") queue="waiting";
      await delay(transfer && !transfer.digest ? 8 : 35);
    }
  } catch (e) { status="error"; detail=e.message; robot.device?.gatt?.disconnect(); }
  finally {
    pendingStop?.reject(new Error("Bluetooth disconnected before the stop request"));
    pendingStop=null;
    robot.fileSink=null;
    loop=false; pendingDrive=null; transfer=null; lastSample=null;
    try { await flush(); } catch (e) { detail=e.message; }
    liveId=null; live=[];
    if (status!=="error") { status="offline"; detail="Bluetooth disconnected"; }
  }
}

export async function siteApi(path, options) {
  if (path.startsWith("/api/state")) {
    const after=Number(new URL(path,location.origin).searchParams.get("after") || 0);
    return {kind:status,transport:"bluetooth",detail,queue,queueError:error,config,ports:[],events:[],
      stream,savedCount,cloudStatus,samples:samples.filter((x)=>x.seq>after),
      progress:queue === "transferring" && transfer && !transfer.digest ? {id:transfer.id,count:transfer.count,size:transfer.bytes.length} : null};
  }
  if (path==="/api/runs") return libraryRuns();
  const replay = /^\/api\/run\/([0-9a-f]{16})$/.exec(path);
  if (replay) return replayRun(replay[1]);
  if (path==="/api/control") {
    const {action,forward,turn}=JSON.parse(options.body);
    if (action==="bluetooth") {
      if (loop || status==="probing") throw new Error("Bluetooth connection already active");
      if (!navigator.bluetooth) throw new Error("Open in a browser with Web Bluetooth support.");
      status="probing"; detail="Connecting to BalanceBot";
      try {
        await robot.connect();
        config=(await robot.request("config")).replace(/^CONFIG ready /,"");
        samples=[];stream++;status="live";detail="BalanceBot connected over Bluetooth";nextQueue=0;
        pump();
      } catch(e) { status="error";detail=e.message;robot.device?.gatt?.disconnect();throw e; }
    } else if (action==="disconnect") robot.device?.gatt?.disconnect();
    else if (action==="sync") { nextQueue=0; void syncCloud(); }
    else if (action==="stop-run") {
      if (!robot.connected) throw new Error("Connect the BalanceBot first");
      pendingDrive=null;
      if (pendingStop) throw new Error("A stop request is already pending");
      return new Promise((resolve, reject) => { pendingStop = {resolve, reject}; });
    } else if (action==="drive") {
      if (!robot.connected || samples.at(-1)?.mode!=="armed") throw new Error("Lift the robot into balance first");
      if (![forward,turn].every((x)=>Number.isFinite(x)&&Math.abs(x)<=1)) throw new Error("Invalid drive request");
      pendingDrive={forward,turn,at:Date.now()};
    } else throw new Error("Connect USB on the Mac for this action");
    return {ok:true};
  }
  throw new Error("Unknown dashboard action");
}

export async function exportRuns() {
  await flush();
  const runs = (await rows()).map(({id, bytes, live:csv})=> {
    let binary="";
    if (bytes) for (let i=0;i<bytes.length;i+=8192) binary+=String.fromCharCode(...bytes.subarray(i,i+8192));
    return {id,data:binary ? btoa(binary) : null,live:csv};
  });
  const url=URL.createObjectURL(new Blob([JSON.stringify({format:"balancebot-runs-1",runs})],{type:"application/json"}));
  const anchor=document.createElement("a");
  anchor.href=url;anchor.download="BalanceBot Runs.bbruns";anchor.click();
  setTimeout(()=>URL.revokeObjectURL(url),15000);
}
