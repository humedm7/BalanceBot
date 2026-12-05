import { RobotBluetooth, runMetadata } from "./remote_protocol.mjs";
import {liveRecording, rawRecording, trialRecording, wireFields as fields, wireReading} from "./recording.mjs";

const robot = new RobotBluetooth();
const fileWindow = 2048;
const cloudPath = "/api/cloud/runs";
const dirty = new Map();
const nanoQueue = new Map(), waitingCloud = new Map(), cleared = new Set();
let inventory, nextInventory = 0, supportsInventory = true;
const queueEntry = /^([0-9a-f]{16})[ :](\d+)[ :]([0-9a-f]{8})$/;
const historyKey = "balancebot-cleared-runs";

function readCleared() {
  try {
    for (const id of JSON.parse(localStorage.getItem(historyKey) || "[]")) {
      if (/^[0-9a-f]{16}$/.test(id)) cleared.add(id);
    }
  } catch { /* The current session can still show confirmed removals. */ }
}
function markCleared(id) {
  cleared.add(id);
  if (cleared.size > 50) cleared.delete(cleared.values().next().value);
  try { localStorage.setItem(historyKey,JSON.stringify([...cleared])); } catch {}
}
function cloudHas({id,digest}) {
  return cloudRuns.some((row)=>row.id===id && row.variant==="raw" && row.digest===digest);
}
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
      const pending = [...dirty];
      const failed = new Set();
      for (const variant of ["raw","live"]) {
        for (const [id,row] of pending) {
          const body = variant === "raw" ? row.bytes : row.live;
          if (!body) continue;
          try {
            const digest = (variant === "raw" && row.digest) || await sha256(body);
            const prior = cloudRuns.find((run)=>run.id===id && run.variant===variant);
            if (prior?.digest === digest) continue;
            const headers = {"X-BalanceBot-Captured-Ms":String(row.savedAt)};
            const saved = await (await fetchCloud(`/${id}/${variant}`, {method:"PUT",headers,body})).json();
            if (saved.id !== id || saved.variant !== variant || (variant === "raw" && saved.digest !== digest)) {
              throw new Error("Shared library did not confirm the uploaded recording");
            }
            cloudRuns = [...cloudRuns.filter((run)=>run.id!==id || run.variant!==variant),saved];
          } catch { failed.add(id); }
        }
      }
      for (const [id,row] of pending) {
        if (!failed.has(id) && dirty.get(id) === row) dirty.delete(id);
      }
      cloudStatus = failed.size ? "Some runs still need to sync" : "Shared library up to date";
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
  return [...visible.values()].map(run=>({
    ...run, synced:cloudRuns.some(item=>item.id===run.id && item.variant!=="live"),
  })).sort((a,b)=>b.date-a.date);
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
  if (liveId && (!active || liveId !== id)) {
    await flush();
    liveId = null; live = []; pendingDrive = null;
    inventory = null; nextInventory = 0; nextQueue = 0;
  }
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
function parseEntry(text) {
  const match = queueEntry.exec(text);
  if (!match || +match[2] < 164 || +match[2] > 4*1024*1024+164) {
    throw new Error("Invalid run entry from the Nano");
  }
  return {id:match[1], size:+match[2], crc:match[3]};
}

async function scanQueue() {
  inventory ??= {offset:0, rows:new Map()};
  const response = await robot.request(`log queue ${inventory.offset}`);
  if (response.startsWith("REJECT")) {
    supportsInventory = false;
    inventory = null;
    return;
  }
  if (response === "LOG busy") {
    nextInventory = Date.now()+250;
    return;
  }
  const parts = response.split(" ");
  if (parts[0] !== "LOG" || parts[1] !== "queue" ||
      (parts[2] !== "end" && (!/^\d+$/.test(parts[2]) || +parts[2] <= inventory.offset))) {
    inventory = null;
    nextInventory = Date.now()+1600;
    throw new Error(response);
  }
  for (const entry of parts.slice(3).map(parseEntry)) inventory.rows.set(entry.id,entry);
  if (parts[2] !== "end") {
    inventory.offset = +parts[2];
    return;
  }
  nanoQueue.clear();
  for (const entry of inventory.rows.values()) nanoQueue.set(entry.id,entry);
  inventory = null;
  nextInventory = Date.now()+4500;
  for (const [id,job] of waitingCloud) {
    if (!nanoQueue.has(id) && cloudHas(job)) {
      waitingCloud.delete(id);
      markCleared(id);
    }
  }
  if (transfer && !nanoQueue.has(transfer.id)) transfer = null;
}

async function clearConfirmed() {
  const job = [...waitingCloud.values()].find(entry=>cloudHas(entry) && Date.now() >= entry.ackAfter);
  if (!job) return false;
  job.ackAfter = Date.now()+450;
  const response = await robot.request(`log ack ${job.id} ${job.crc}`);
  if (response === "LOG busy") return true;
  if (response !== `LOG cleared ${job.id}`) {
    nextInventory = 0;
    job.ackAfter = Date.now()+2000;
    throw new Error(response);
  }
  waitingCloud.delete(job.id);
  nanoQueue.delete(job.id);
  markCleared(job.id);
  nextQueue=0; queue="saved"; savedCount++;
  return true;
}

async function nextRun() {
  if (supportsInventory) return [...nanoQueue.values()].find(entry=>!waitingCloud.has(entry.id));
  if (Date.now() < nextQueue) return;
  nextQueue = Date.now()+1600;
  const response = await robot.request("log next");
  if (response === "LOG empty") {
    nanoQueue.clear();
    for (const [id,job] of waitingCloud) {
      if (cloudHas(job)) {
        waitingCloud.delete(id);
        markCleared(id);
      }
    }
    return;
  }
  if (response === "LOG busy") return null;
  if (!response.startsWith("LOG next ")) throw new Error(response);
  const entry = parseEntry(response.slice(9));
  nanoQueue.set(entry.id,entry);
  if (!waitingCloud.has(entry.id)) return entry;
}

async function download() {
  if (await clearConfirmed()) return;
  if (supportsInventory && Date.now() >= nextInventory && (!transfer || nextInventory===0)) {
    await scanQueue();
    return;
  }
  if (!transfer) {
    if (Date.now() < nextQueue) return;
    const entry = await nextRun();
    if (entry === null) return;
    if (!entry) {
      queue = waitingCloud.size ? "awaiting-cloud" : nanoQueue.size ? "waiting" : "empty";
      return;
    }
    const {id,size,crc} = entry;
    nextQueue = 0;
    const cached = await getRun(id);
    const known = cached?.crc === crc && cached.bytes?.length === size ? cached : null;
    transfer = {...entry,count:known ? size : 0,bytes:known?.bytes || new Uint8Array(size),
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
    const digest = await sha256(bytes);
    await merge({id,crc,bytes,digest,...metadata});
    job.digest = digest;
    void syncCloud();
  }
  robot.fileSink = null;
  waitingCloud.set(id,{id,crc,digest:job.digest,ackAfter:0});
  transfer = null;
  nextQueue = 0;
  queue = "awaiting-cloud";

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
        if (Date.now() >= nextQueue) {
          try { await download(); } catch (e) {
            queue="error"; error=e.message; nextQueue=Date.now()+1200;
            if (transfer && transfer.count === transfer.size && !transfer.digest) transfer = null;
          }
        }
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

function runTransfers() {
  const active = [...nanoQueue.keys()].map(id=>{
    const waiting = waitingCloud.get(id);
    if (waiting) return {id,status:cloudHas(waiting) ? "Synced · clearing Nano" : "Waiting for Site sync"};
    if (transfer?.id === id) {
      const percent = Math.round(100*transfer.count/transfer.size);
      if (queue === "checking-cloud") return {id,status:"Checking shared library"};
      if (queue === "waiting") return {id,status:`Paused for balancing · ${percent}%`};
      if (queue === "error") return {id,status:`Retrying · ${percent}%`};
      return {id,status:`Downloading · ${percent}%`,percent};
    }
    return {id,status:"Queued on Nano"};
  });
  return [...active,...[...cleared].reverse().slice(0,6)
    .filter(id=>!nanoQueue.has(id)).map(id=>({id,status:"Synced · cleared from Nano",cleared:true}))];
}

export async function siteApi(path, options) {
  if (path.startsWith("/api/state")) {
    const after=Number(new URL(path,location.origin).searchParams.get("after") || 0);
    return {kind:status,transport:"bluetooth",detail,queue,queueError:error,config,ports:[],events:[],
      stream,savedCount,cloudStatus,samples:samples.filter((x)=>x.seq>after),
      runTransfers:runTransfers(),
      progress:queue === "transferring" && transfer && !transfer.digest ? {id:transfer.id,count:transfer.count,size:transfer.bytes.length} : null};
  }
  if (path==="/api/runs") {
    if (!backfilled) readCleared();
    return libraryRuns();
  }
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
        readCleared();
        nanoQueue.clear(); waitingCloud.clear(); inventory=null; supportsInventory=true; nextInventory=0;
        samples=[];stream++;status="live";detail="BalanceBot connected over Bluetooth";nextQueue=0;
        pump();
      } catch(e) { status="error";detail=e.message;robot.device?.gatt?.disconnect();throw e; }
    } else if (action==="disconnect") robot.device?.gatt?.disconnect();
    else if (action==="sync") { nextQueue=0; nextInventory=0; inventory=null; readCleared(); void syncCloud(); }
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
