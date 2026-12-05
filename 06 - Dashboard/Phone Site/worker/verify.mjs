import assert from "node:assert/strict";
import {readFile} from "node:fs/promises";
import {DatabaseSync} from "node:sqlite";
import {crc32} from "../../remote_protocol.mjs";
import {rawRecording, wireFields} from "../../recording.mjs";
import worker from "../dist/server/index.js";

const db = new DatabaseSync(":memory:");
db.exec(await readFile(new URL("../drizzle/0000_run_library.sql", import.meta.url), "utf8"));
const files = new Map();
const env = {
  DB:{prepare(sql){ const statement = db.prepare(sql); return {all:()=>({results:statement.all()}),
    bind:(...v)=>({first:()=>statement.get(...v),run:()=>statement.run(...v)})}; }},
  BUCKET:{put:(key, bytes)=>files.set(key, new Uint8Array(bytes)), get:key=>files.has(key)?{body:files.get(key)}:null,
    delete:key=>files.delete(key)}
};

const call = (path, options) => worker.fetch(new Request("https://site.example" + path, options),env);
const catalog = "/api/cloud/runs";
const id = "1122334455667789";
const range = i => {
  const row = Array(wireFields.length).fill("0");
  row[1] = "armed";
  row[wireFields.indexOf("run_id")] = id;
  row[wireFields.indexOf("run_elapsed_us")] = String(i * 5000);
  return row.join(",");
};
const live = n => [wireFields.join(","), ...Array.from({length:n},(_, i)=>range(i+1))].join("\n") + "\n";
const endpoint = catalog + "/" + id;
const put = (variant,body) => call(endpoint + "/" + variant,{method:"PUT",body});
assert.equal((await call("/")).headers.get("Content-Type"),"text/html; charset=utf-8");
assert.match(await (await call("/simulator/worker.js")).text(), /loadPyodide/);
assert.equal((await call(endpoint+"/live",{method:"PUT",body:live(1),headers:{Origin:"https://other.example"}})).status,403);
assert.equal((await put("live",live(1))).status,200);
assert.equal((await put("live",live(3))).status,200);
assert.equal((await put("live",live(2))).status,200);
assert.equal(files.size,1);
assert.equal(await (await call(endpoint+"/live")).text(),live(3));

const raw = new Uint8Array(244);
const view = new DataView(raw.buffer);
raw.set(new TextEncoder().encode("BBRUN02\0"));
view.setBigUint64(8,10000n,true);
view.setBigUint64(16,1n,true);
view.setUint32(24,1,true);
view.setUint32(28,80,true);
view.setBigUint64(144,BigInt("0x"+id),true);
view.setBigUint64(160,5000n,true);
view.setInt16(160+74,850,true);
view.setInt16(160+76,-200,true);
view.setUint32(240,crc32(raw.subarray(0,240)),true);
assert.equal((await put("raw",raw)).status,200);
assert.equal((await put("raw",raw)).status,200);
const archived = await (await call(endpoint+"/raw")).arrayBuffer();
assert.equal(rawRecording(archived,id,true).points[0].requestedTurn,-.2);
raw[100] ^= 0xff;
assert.equal((await put("raw",raw)).status,400);
const listed = await (await call(catalog)).json();
assert.equal(listed.length,2);
assert.deepEqual(new Set(listed.map(row=>row.variant)),new Set(["raw","live"]));
console.log("Worker passed asset serving, replay, duplicate uploads, live upgrades, checksum rejection and private Site origin checks");
