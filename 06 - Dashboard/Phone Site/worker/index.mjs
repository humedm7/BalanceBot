import {liveRecording, rawRecording, trialRecording} from "./recording.mjs";

const catalog = "/api/cloud/runs";
const runPath = /^\/api\/cloud\/runs\/([0-9a-f]{16})\/(raw|live|trial)$/;
const maxBytes = 2_000_000;
const headers = { "Cache-Control": "no-store", "X-Content-Type-Options": "nosniff" };
const json = (body, status = 200) => Response.json(body, {status, headers});
const media = {raw: "application/octet-stream", live: "text/csv; charset=utf-8", trial: "text/csv; charset=utf-8"};
const inspect = {raw:rawRecording, live:liveRecording, trial:trialRecording};

function publicRecord(row) {
  return {id:row.run_id, variant:row.variant, digest:row.digest, date:row.captured_ms / 1000,
    duration_us:row.duration_us, frames:row.frames, stop_reason:row.stop_reason};
}

async function handleRuns(req, env, path) {
  // The published Site is owner-only. Sites dispatch authenticates the browser
  // and validates the service header before it forwards Mac requests.
  if (path === catalog && req.method === "GET") {
    const {results} = await env.DB.prepare("SELECT * FROM run_recordings ORDER BY captured_ms DESC").all();
    return json(results.map(publicRecord));
  }
  const match = runPath.exec(path);
  if (!match) return json({error:"Unknown run endpoint"}, 404);
  const [,id, variant] = match;
  const select = env.DB.prepare("SELECT * FROM run_recordings WHERE run_id = ? AND variant = ?").bind(id, variant);
  if (req.method === "GET") {
    const indexed = await select.first();
    if (!indexed) return json({error:"Run not found"}, 404);
    const archived = await env.BUCKET.get(indexed.object_key);
    if (!archived) return json({error:"Run file unavailable"}, 503);
    return new Response(archived.body, {headers:{...headers, "Content-Type":media[variant],
      "X-BalanceBot-SHA256":indexed.digest}});
  }
  if (req.method !== "PUT") return json({error:"Method unavailable"}, 405);
  if (req.headers.has("Origin") && req.headers.get("Origin") !== new URL(req.url).origin) {
    return json({error:"Upload must originate from this Site"}, 403);
  }
  const length = Number(req.headers.get("Content-Length"));
  if (length > maxBytes) return json({error:"Run file too large"}, 413);
  const buffer = await req.arrayBuffer();
  if (!buffer.byteLength || buffer.byteLength > maxBytes) return json({error:"Invalid run file size"}, 413);
  let info;
  try {
    info = inspect[variant](buffer, id);
  } catch (error) {
    return json({error:error.message}, 400);
  }
  const hash = await crypto.subtle.digest("SHA-256", buffer);
  const digest = Array.from(new Uint8Array(hash), n => n.toString(16).padStart(2,"0")).join("");
  if (variant === "trial" && digest.slice(0,16) !== id) return json({error:"Trial ID does not match the file"}, 400);
  const prior = await select.first();
  if (prior?.digest === digest) return json(publicRecord(prior));
  if (variant !== "live" && prior) return json({error:"A different verified recording has this run ID"}, 409);
  if (prior && (prior.duration_us > info.duration || (prior.duration_us === info.duration && prior.frames >= info.count))) {
    return json(publicRecord(prior));
  }
  const captured = Number(req.headers.get("X-BalanceBot-Captured-Ms"));
  const date = Number.isSafeInteger(captured) && captured > 0 && captured <= Date.now() + 60000 ? captured : Date.now();
  const key = id + "/" + variant + "/" + digest;
  await env.BUCKET.put(key, buffer);
  await env.DB.prepare(`INSERT INTO run_recordings
    (run_id, variant, object_key, digest, captured_ms, duration_us, frames, stop_reason)
    VALUES (?, ?, ?, ?, ?, ?, ?, ?)
    ON CONFLICT(run_id, variant) DO UPDATE SET object_key = excluded.object_key, digest = excluded.digest,
      captured_ms = min(run_recordings.captured_ms, excluded.captured_ms), duration_us = excluded.duration_us,
      frames = excluded.frames, stop_reason = excluded.stop_reason
    WHERE excluded.variant = 'live' AND
      (excluded.duration_us > run_recordings.duration_us OR
       excluded.duration_us = run_recordings.duration_us AND excluded.frames > run_recordings.frames)`)
    .bind(id, variant, key, digest, date, info.duration, info.count, info.reason).run();
  const stored = await select.first();
  // Neither an older revision nor a losing concurrent write is indexed anymore.
  if (prior && prior.object_key !== stored.object_key) await env.BUCKET.delete(prior.object_key);
  if (key !== stored.object_key) await env.BUCKET.delete(key);
  if (variant !== "live" && stored.digest !== digest) return json({error:"Run ID conflict"}, 409);
  return json(publicRecord(stored));
}

export default {
  async fetch(req, env) {
    const {pathname} = new URL(req.url);
    if (pathname.startsWith("/api/cloud/")) {
      try { return await handleRuns(req, env, pathname); }
      catch { return json({error:"Shared run storage is temporarily unavailable"}, 503); }
    }
    const aliases = {"/": "/index.html", "/remote": "/remote.html", "/simulator/": "/simulator/index.html"};
    const path = Object.hasOwn(aliases, pathname) ? aliases[pathname] : pathname;
    if (!["GET", "HEAD"].includes(req.method) || !Object.hasOwn(assets, path)) return new Response("Not found", {status:404});
    const [type, encoded] = assets[path];
    const compressed = Uint8Array.from(atob(encoded), c => c.charCodeAt(0));
    const stream = new Response(compressed).body.pipeThrough(new DecompressionStream("gzip"));
    return new Response(req.method === "HEAD" ? null : stream, {headers:{...headers, "Content-Type":type}});
  }
};
