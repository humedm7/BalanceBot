import { runMetadata } from "./remote_protocol.mjs";

export const wireFields = ("time_us mode dis ax ay az gx gy gz pitch_deg rate_deg_s target_rad_s2 shaft_rad_s axle_m trim_deg " +
  "gyro_age_us accel_age_us gyro_n accel_n i2c_errors late_frames max_gap_us left_net right_net left_edges right_edges " +
  "left_dir right_dir imu_temp_raw esp32_temp_centi run_id run_elapsed_us requested_forward_milli requested_turn_milli").split(" ");

const decoder = new TextDecoder("utf-8", {fatal:true});
const toDegrees = 180 / Math.PI;
const finite = x => Number.isFinite(x) ? x : null;
const deg = x => x == null ? null : finite(x * toDegrees);
const temp = (value, base, scale) => value == null || value === -32768 ? null : base + value / scale;
const axis = (value, age) => age === -1 ? null : value;
const milli = value => value == null ? null : value / 1000;

export function wireReading(values, elapsed=false) {
  const get = name => {
    const v = values[wireFields.indexOf(name)];
    return v === undefined || v === "" ? null : finite(Number(v));
  };
  const age = get("gyro_age_us");
  const accelAge = get("accel_age_us");
  return {t:(get(elapsed ? "run_elapsed_us" : "time_us") ?? 0) / 1e6, mode:values[1], dis:get("dis"),
    pitch:get("pitch_deg"), rate:get("rate_deg_s"), trim:get("trim_deg"), shaft:get("shaft_rad_s"),
    target:get("target_rad_s2"), position:get("axle_m"), left:get("left_net"), right:get("right_net"),
    leftDir:get("left_dir"), rightDir:get("right_dir"), age:age >= 0 ? age : null, gap:get("max_gap_us"),
    imu:temp(get("imu_temp_raw"),25,256), chip:temp(get("esp32_temp_centi"),0,100),
    ax:axis(get("ax"),accelAge), ay:axis(get("ay"),accelAge), az:axis(get("az"),accelAge),
    gx:axis(get("gx"),age), gy:axis(get("gy"),age), gz:axis(get("gz"),age),
    requestedForward:milli(get("requested_forward_milli")), requestedTurn:milli(get("requested_turn_milli"))};
}

export function liveRecording(buffer, id, replay=false) {
  const text = decoder.decode(buffer).trimEnd();
  const [heading, ...data] = text.split(/\r?\n/);
  if (heading !== wireFields.join(",") || !data.length) throw new Error("Invalid live run columns");
  const idColumn = wireFields.indexOf("run_id");
  const elapsedColumn = wireFields.indexOf("run_elapsed_us");
  let last = -1;
  const points = [];
  for (const line of data) {
    const fields = line.split(",");
    const elapsed = Number(fields[elapsedColumn]);
    if (fields.length !== wireFields.length || fields[idColumn] !== id || fields[1] !== "armed" ||
        !fields[elapsedColumn] || !Number.isFinite(elapsed) || elapsed < 0 || elapsed <= last) {
      throw new Error("Invalid live run samples");
    }
    last = elapsed;
    if (replay) points.push(wireReading(fields,true));
  }
  return {duration:Math.round(last), count:data.length, reason:"Live capture", points, csv:text + "\n"};
}

export function trialRecording(buffer, _id, replay=false) {
  const text = decoder.decode(buffer).trimEnd();
  const [heading, ...data] = text.split(/\r?\n/);
  const names = heading.split(",");
  const time = names.indexOf("t");
  if (time === -1 || !names.includes("pitch") || !data.length) throw new Error("Invalid USB trial columns");
  let first, last = -1;
  const points = [];
  for (const line of data) {
    const fields = line.split(",");
    const stamp = Number(fields[time]);
    if (!fields[time] || !Number.isFinite(stamp) || stamp < last) throw new Error("Invalid USB trial time");
    first ??= stamp;
    last = stamp;
    if (replay) {
      const row = Object.fromEntries(names.map((name,i)=>[name,name === "mode" ? fields[i] : fields[i] ? finite(+fields[i]) : null]));
      points.push({...row,t:stamp-first});
    }
  }
  return {duration:Math.round((last-first)*1e6),count:data.length,reason:"USB trial",points,csv:text+"\n"};
}

const columns = ("elapsed_us ax_g ay_g az_g gx_rad_s gy_rad_s gz_rad_s pitch_rad rate_rad_s target_rad_s2 shaft_rad_s " +
  "axle_m left_net right_net gyro_age_us accel_age_us gap_us imu_die_c esp32_die_c left_dir right_dir left_step_command " +
  "right_step_command").split(" ");

export function rawRecording(buffer, id, replay=false) {
  const bytes = new Uint8Array(buffer);
  if (bytes.length < 164) throw new Error("Invalid firmware recording");
  const view = new DataView(buffer);
  const metadata = runMetadata(bytes,view.getUint32(bytes.length-4,true),id);
  const info = {duration:Math.round(metadata.duration * 1e6), count:metadata.count, reason:metadata.reason};
  if (!info.count || !Number.isSafeInteger(info.duration)) throw new Error("Invalid firmware samples");
  if (!replay) return info;
  const hasInput = bytes[6] === 50;
  const points = [];
  const lines = [(hasInput ? [...columns,"requested_forward_milli","requested_turn_milli"] : columns).join(",")];
  for (let i=0; i<info.count; i++) {
    const base = 160 + i * 80;
    const f = offset => finite(view.getFloat32(base + offset, true));
    const elapsed = Number(view.getBigUint64(base,true));
    const left = view.getInt32(base+52,true), right = view.getInt32(base+56,true);
    const age = view.getUint16(base+60,true), accelAge = view.getUint16(base+62,true);
    const gap = view.getUint16(base+64,true), imu = temp(view.getInt16(base+66,true),25,256);
    const chip = temp(view.getInt16(base+68,true),0,100);
    const leftDir = bytes[base+70], rightDir = bytes[base+71];
    const forward = hasInput ? view.getInt16(base+74,true) : null;
    const turn = hasInput ? view.getInt16(base+76,true) : null;
    points.push({t:elapsed/1e6, mode:"armed", pitch:deg(f(32)), rate:deg(f(36)), target:f(40), shaft:f(44),
      position:f(48), ax:f(8), ay:f(12), az:f(16), gx:deg(f(20)), gy:deg(f(24)), gz:deg(f(28)),
      age, gap, imu, chip, left, right, leftDir, rightDir, requestedForward:milli(forward), requestedTurn:milli(turn)});
    const row = [elapsed, ...Array.from({length:11}, (_,j)=>f(8+j*4)), left, right, age, accelAge, gap, imu, chip,
      leftDir, rightDir, view.getInt8(base+72), view.getInt8(base+73)];
    if (hasInput) row.push(forward,turn);
    lines.push(row.join(","));
  }
  return {...info, points, csv:lines.join("\n") + "\n"};
}
