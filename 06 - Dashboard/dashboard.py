"""Open the local BalanceBot telemetry dashboard and collect verified USB runs."""

import argparse
import base64
from collections import deque
import csv
import glob
import io
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from itertools import islice
import json
import math
from pathlib import Path
import re
import sys
import struct
import threading
import time
from urllib.parse import parse_qs, urlsplit
import webbrowser

HERE = Path(__file__).resolve().parent
BENCH = HERE.parent / "03 - Bench Tests"
RUNS = BENCH / "Balance Tuning"
IMU = BENCH / "IMU"
sys.path.insert(0, str(RUNS))
sys.path.insert(0, str(IMU))

from mini_p5_usb import FIELDS, Link, collect_one, save_run
from bluetooth_link import BluetoothLink
from cloud_archive import CloudArchive
from live_archive import LiveArchive, read_live
from run_capture import PREPARE_BOARD
from mpremote.transport import TransportError
from mpremote.transport_serial import SerialTransport

ID = re.compile(r"[0-9a-f]{16}")
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/remote": ("remote.html", "text/html; charset=utf-8"),
    "/theme.css": ("theme.css", "text/css; charset=utf-8"),
    "/remote.css": ("remote.css", "text/css; charset=utf-8"),
    "/remote.mjs": ("remote.mjs", "text/javascript; charset=utf-8"),
    "/remote_protocol.mjs": ("remote_protocol.mjs", "text/javascript; charset=utf-8"),
    "/recording.mjs": ("recording.mjs", "text/javascript; charset=utf-8"),
    "/site-transport.mjs": ("site-transport.mjs", "text/javascript; charset=utf-8"),
}
SIMULATOR = HERE.parent / "04 - Simulation" / "site" / "dist"
SIM_ASSETS = {"index.html", "model.html", "app.js", "worker.js", "style.css",
              "engine.zip", "robot.json.gz", "qualification.json",
              "small-angle-startup.json", "floor-launch-retests.json", "dashboard-theme.css"}


def ports():
    return sorted(glob.glob("/dev/cu.usbmodem*"))


def number(row, name):
    try:
        value = float(row[name])
        return value if math.isfinite(value) else None
    except (KeyError, ValueError, TypeError):
        return None


def reading(row):
    """Map both the live USB stream and the saved-run CSV to display units."""
    def scaled(target, source, factor):
        v = number(row, target)
        source = number(row, source)
        return v if v is not None else source * factor if source is not None else None

    imu, chip = number(row, "imu_temp_raw"), number(row, "esp32_temp_centi")
    age = number(row, "gyro_age_us")
    accel_age = number(row, "accel_age_us")
    result = {
        "t": scaled("elapsed_us", "time_us", 1),
        "pitch": scaled("pitch_deg", "pitch_rad", 180 / math.pi),
        "rate": scaled("rate_deg_s", "rate_rad_s", 180 / math.pi),
        "imu": 25 + imu / 256 if imu not in (None, -32768) else number(row, "imu_die_c"),
        "chip": chip / 100 if chip not in (None, -32768) else number(row, "esp32_die_c"),
        "age": age if age is not None and age >= 0 else None,
        "gap": scaled("gap_us", "max_gap_us", 1),
        "left": number(row, "left_net"), "right": number(row, "right_net"),
        "leftDir": number(row, "left_dir"), "rightDir": number(row, "right_dir"),
        "target": number(row, "target_rad_s2"), "shaft": number(row, "shaft_rad_s"),
        "position": number(row, "axle_m"), "trim": number(row, "trim_deg"),
        "requestedForward": scaled("requested_forward", "requested_forward_milli", .001),
        "requestedTurn": scaled("requested_turn", "requested_turn_milli", .001),
        "dis": number(row, "dis"), "mode": row.get("mode", "armed"),
    }
    for name in ("x", "y", "z"):
        result["a" + name] = None if accel_age == -1 else scaled("a" + name, "a" + name + "_g", 1)
        result["g" + name] = None if age == -1 else scaled("g" + name, "g" + name + "_rad_s", 180 / math.pi)
    if result["t"] is not None:
        result["t"] /= 1e6
    return result


def run_index(root):
    items = []
    for folder in root.iterdir():
        if not ID.fullmatch(folder.name) or folder.is_symlink() or not folder.is_dir():
            continue
        try:
            meta = json.loads((folder / "run.json").read_text())
            csv_file = folder / "telemetry.csv"
            modified = csv_file.stat().st_mtime
        except (OSError, ValueError):
            trial = folder / "trial.csv"
            if trial.is_file():
                items.append({"id":folder.name, "date":trial.stat().st_mtime, "kind":"balance", "stop_reason":"USB trial"})
                continue
            csv_file = next((folder / name for name in ("live.csv", "site-live.csv") if (folder / name).is_file()), folder / "live.csv")
            try:
                first = next(read_live(csv_file), None)
                if first is None:
                    continue
                modified = csv_file.stat().st_mtime
                meta = {"stop_reason": "Live capture", "live_only": True}
            except (OSError, ValueError):
                continue
        items.append({**meta, "id": folder.name, "date": modified, "kind": "balance"})
    items.extend({"id": f"usb-{path.stem}", "date": path.stat().st_mtime,
                  "kind": "balance", "label": f"USB trial · {path.name[:10]}",
                  "stop_reason": "Mac capture"} for path in usb_trials(root).values())
    return sorted(items, key=lambda row: row["date"], reverse=True)


def usb_trials(root):
    return {path.stem: path for path in (root / "USB Trials").glob("*-usb-trial.csv")
            if path.is_file() and path.resolve().is_relative_to(root.resolve())
            and re.fullmatch(r"[A-Za-z0-9-]+", path.stem)}


def read_usb_trial(path):
    with path.open(newline="") as file:
        points = [{key: value if key == "mode" else number(row, key)
                   for key, value in row.items()} for row in csv.DictReader(file)]
    points = [point for point in points if point["t"] is not None]
    if points:
        start = points[0]["t"]
        for point in points:
            point["t"] -= start
    return {"points": points, "meta": {}}


def bench_index():
    items = {}
    candidates = [*IMU.glob("*/raw.csv"), *(BENCH / "Commissioning").glob("*/*.csv")]
    poses = {"upright", "forward", "backward", "flat", "filter-motion"}
    for path in candidates:
        if path.stem != "raw" and path.stem not in poses:
            continue
        if not path.resolve().is_relative_to(BENCH) or not re.fullmatch(r"[0-9A-Za-z-]+", path.parent.name):
            continue
        key = f"bench-{path.parent.name}-{path.stem}"
        title = path.parent.name[11:].replace("-", " ").capitalize() if path.stem == "raw" else f"IMU · {path.stem.replace('-', ' ')}"
        try:
            summary = path.with_name("summary.json")
            if summary.is_file():
                record = json.loads(summary.read_text())
                meta = record.get("board_meta", record.get("observed", {}))
            else:
                with path.open() as file:
                    line = file.readline()
                meta = json.loads(line[5:]) if line.startswith("META ") else {}
            elapsed = meta.get("elapsed_us") or (meta.get("duration_seconds") or 0) * 1e6
            items[key] = (path, {"id": key, "date": path.stat().st_mtime, "label": title,
                                 "kind": "bench", "duration_us": elapsed or None, "stop_reason": "Bench capture"})
        except (OSError, ValueError):
            continue
    return items


def read_bench(path, meta):
    points = []
    with path.open(newline="") as file:
        header = file.readline()
        mpu6050 = header.startswith("META ") and json.loads(header[5:]).get("who_am_i") == 0x68
        if not header.startswith("META "):
            file.seek(0)
        accel_scale, gyro_scale = (1 / 16384, 1 / 131) if mpu6050 else (.000061, .0175)
        rows = csv.DictReader(file)
        current = {"mode": "sensor"}
        for row in rows:
            if "sensor" in row:
                sensor = row["sensor"]
                if sensor not in ("accel", "gyro"):
                    continue
                scale = accel_scale if sensor == "accel" else gyro_scale
                for axis in "xyz":
                    current[sensor[0] + axis] = scale * float(row[f"{axis}_raw"])
                current["time_us"] = row["time_us"]
                if sensor != ("gyro" if mpu6050 else "accel"):
                    continue
            else:
                current["time_us"] = row["window_end_us"]
                current["imu_temp_raw"] = row["imu_temp_raw"]
                current["esp32_die_c"] = row["esp32_temp_c"]
                for name in ("ax", "ay", "az", "gx", "gy", "gz"):
                    sensor = "accel" if name.startswith("a") else "gyro"
                    scale = accel_scale if sensor == "accel" else gyro_scale
                    count = int(row[f"{sensor}_samples"])
                    current[name] = scale * float(row[f"{name}_sum"]) / count if count else None
            points.append(reading(current))
    stride = max(1, math.ceil(len(points) / 2400))
    overview = points[::stride]
    if points and overview[-1] is not points[-1]:
        overview.append(points[-1])
    return {"points": overview, "meta": meta}


def run_file(root, identifier):
    if ID.fullmatch(identifier):
        for name in ("telemetry.csv", "live.csv", "site-live.csv", "trial.csv"):
            path = root / identifier / name
            if path.resolve().is_relative_to(root) and path.is_file():
                return path
    return None


def read_run(path):
    if path.name == "trial.csv":
        return read_usb_trial(path)
    if path.name in ("live.csv", "site-live.csv"):
        points = [reading({**row, "elapsed_us": row["run_elapsed_us"]}) for row in read_live(path)]
        return {"points": points, "meta": {"stop_reason": "Live capture", "stored_frames": len(points),
                                          "live_only": True}}
    meta = json.loads(path.with_name("run.json").read_text())
    # Keep the first, last, and largest pitch excursion in each block for overview and replay.
    stride = max(1, math.ceil(meta["stored_frames"] / 1200))
    points = []
    with path.open(newline="") as handle:
        rows = csv.DictReader(handle)
        while block := list(islice(rows, stride)):
            first, last = reading(block[0]), reading(block[-1])
            peak = max(block, key=lambda row: abs(number(row, "pitch_rad") or 0))
            segment = {point["t"]: point for point in (first, reading(peak), last) if point["t"] is not None}
            points.extend(segment[t] for t in sorted(segment))
    return {"points": points, "meta": meta}


def import_site_runs(root, bundle):
    if not isinstance(bundle, dict) or bundle.get("format") != "balancebot-runs-1" or not isinstance(bundle.get("runs"), list):
        raise ValueError("Choose a BalanceBot run bundle exported by the Site")
    saved, skipped = 0, 0
    for item in bundle["runs"]:
        identifier = item["id"]
        if not ID.fullmatch(identifier):
            raise ValueError("Invalid run ID in bundle")
        folder = root / identifier
        if not folder.resolve().is_relative_to(root) or folder.is_symlink():
            raise ValueError("Invalid run folder")
        copied = False
        if item.get("data") and not (folder / "run.bbr").exists():
            raw = base64.b64decode(item["data"], validate=True)
            if not 164 <= len(raw) <= 4 * 1024 * 1024 + 164:
                raise ValueError("Invalid firmware recording size")
            save_run(folder, raw, struct.unpack_from("<I", raw, len(raw)-4)[0])
            copied = True
        if item.get("live") and not (folder / "live.csv").exists():
            rows = csv.DictReader(io.StringIO(item["live"]))
            if rows.fieldnames != FIELDS:
                raise ValueError("Invalid live recording columns")
            samples = list(rows)
            if not samples or any(row.get("run_id") != identifier or row.get("mode") != "armed" or
                                  number(row, "run_elapsed_us") is None for row in samples):
                raise ValueError("Invalid live recording samples")
            folder.mkdir(exist_ok=True)
            with (folder / "live.csv").open("x", newline="") as file:
                writer = csv.DictWriter(file, FIELDS)
                writer.writeheader()
                writer.writerows(samples)
            copied = True
        saved += int(copied)
        skipped += int(not copied)
    return {"saved": saved, "skipped": skipped}


class Monitor:
    def __init__(self, root, port=None, cloud_enabled=True):
        self.root = root
        self.port = port
        self.transport = "usb"
        self.link = None
        self.saved_count = 0
        self.enabled = True
        self.want_micro = False
        self.pitch_zero = None
        self.capture_preview = False
        self.sync_now = False
        self.stop = threading.Event()
        self.cloud = CloudArchive(root, self.stop) if cloud_enabled else None
        if self.cloud:
            self.cloud.worker.start()
        self.lock = threading.Lock()
        self.samples = deque(maxlen=3200)
        self.messages = deque(maxlen=12)
        self.sequence = self.stream = 0
        self.status = {"kind": "offline", "port": "", "detail": "Waiting for a Nano on USB", "queue": "offline"}
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def update(self, **values):
        with self.lock:
            self.status.update(values)

    def reset(self, **values):
        with self.lock:
            self.samples.clear()
            self.messages.clear()
            self.stream += 1
            self.status.update(config="", queue="offline", progress=None, **values)

    def append(self, row):
        with self.lock:
            self.sequence += 1
            self.samples.append({"seq": self.sequence, **row})

    def event(self, label):
        with self.lock:
            self.messages.appendleft({"text": label, "time": time.time()})

    def snapshot(self, after):
        with self.lock:
            rows = [row for row in self.samples if row["seq"] > after]
            status = self.status
            if self.capture_preview:
                status = {**status, "kind": "micropython", "detail": "Commissioning · live tilt"}
            return {**status, "stream": self.stream, "ports": ports(),
                    "transport": self.transport, "savedCount": self.saved_count,
                    "cloudStatus": self.cloud.status if self.cloud else "",
                    "samples": rows[-1800:], "events": list(self.messages)}

    def pitch_from_accel(self, ax, ay, az):
        if self.pitch_zero is None or not .9 < math.hypot(ax, ay, az) < 1.1:
            return None
        return (math.degrees(math.atan2(az, -ay)) - self.pitch_zero + 180) % 360 - 180

    def preview(self, command, sample=None):
        with self.lock:
            if command == "start-preview" and not self.enabled and self.pitch_zero is not None:
                self.samples.clear()
                self.stream += 1
                self.capture_preview = True
            elif command == "stop-preview":
                self.capture_preview = False
            elif command == "preview-sample" and self.capture_preview:
                t, *axes = sample
                ax, ay, az = (v / 16384 for v in axes)
                self.sequence += 1
                self.samples.append({"seq": self.sequence, **reading({
                    "time_us": t, "mode": "sensor", "dis": 1, "pitch_deg": self.pitch_from_accel(ax, ay, az),
                    "ax": ax, "ay": ay, "az": az,
                })})
            else:
                raise ValueError("Disconnect the Nano monitor after setting upright zero")

    def command(self, command, port):
        with self.lock:
            if command == "disconnect" or command == "stop-monitor":
                self.enabled = command != "disconnect"
                self.want_micro = False
            elif command in ("connect", "bluetooth"):
                self.port = port
                self.transport = "bluetooth" if command == "bluetooth" else "usb"
                self.enabled = True
                self.want_micro = False
            elif command == "micropython" and self.status["kind"] == "detected":
                self.want_micro = True
            elif command == "zero-pitch" and self.status["kind"] == "micropython":
                rows = list(self.samples)[-10:]
                if len(rows) < 10:
                    raise ValueError("Wait for the IMU to collect readings")
                gyros = [math.hypot(row["gx"], row["gy"], row["gz"]) for row in rows]
                y = sum(row["ay"] for row in rows) / len(rows)
                z = sum(row["az"] for row in rows) / len(rows)
                if max(gyros) >= 3 or y > -.85 or abs(z) > .35:
                    raise ValueError("Hold the chassis upright and still before setting zero")
                self.pitch_zero = math.degrees(math.atan2(z, -y))
            elif command == "sync":
                self.sync_now = True
                if self.cloud:
                    self.cloud.wake.set()
            else:
                raise ValueError("Action unavailable for the current connection")

    def keep(self, selected):
        if self.stop.is_set() or not self.enabled:
            return False
        if self.transport == "bluetooth":
            return selected == "bluetooth"
        return (self.port or selected) == selected and selected in ports()

    def board_action(self, action, data):
        with self.lock:
            link, kind, transport = self.link, self.status["kind"], self.transport
        if not link or kind != "live":
            raise ValueError("Connect the BalanceBot first")
        if action == "stop-run":
            if transport == "bluetooth":
                if link.command("stop", "OK stop") != "OK stop":
                    raise ValueError("Robot rejected the stop request")
            else:
                link.send("stop")
            return {"ok": True}
        if action == "drive":
            forward, turn = data["forward"], data["turn"]
            if not all(type(value) in (int, float) and -1 <= value <= 1 for value in (forward, turn)):
                raise ValueError("Invalid drive request")
            if link.latest()["mode"] != "armed":
                raise ValueError("Lift the robot into balance first")
            line = f"drive {forward:.3f} {turn:.3f}"
            if transport == "bluetooth":
                if link.command(line, "OK drive", seconds=.3) != "OK drive":
                    raise ValueError("Robot rejected the drive request")
            else:
                link.send(line)
            return {"ok": True}
        if transport != "usb":
            raise ValueError("Connect USB for this action")
        if action == "ble-pin":
            return {"pin": link.require("ble pin", "BLE PIN ").removeprefix("BLE PIN ")}
        link.send("reset")
        return {"ok": True}

    def live(self, selected):
        wireless = selected == "bluetooth"
        link = BluetoothLink() if wireless else Link(selected, heartbeat=False)
        channel = "Bluetooth" if wireless else "USB"
        archive = LiveArchive(self.root)
        try:
            self.link = link
            self.reset(kind="probing", port=selected, detail="Looking for BalanceBot firmware")
            deadline = time.monotonic() + 1.8
            while not link.rows and self.keep(selected) and not self.want_micro:
                if time.monotonic() >= deadline and self.status["kind"] != "detected":
                    self.update(kind="probing" if wireless else "detected",
                                detail=f"{channel} · waiting for controller telemetry")
                link.wait(.1)
            if not self.keep(selected) or not link.rows:
                return
            self.want_micro = False
            self.update(kind="live", detail=f"BalanceBot controller · live {channel}")
            try:
                status = link.command("config", "CONFIG", seconds=.8)
            except RuntimeError:
                status = ""
            config = status.removeprefix("CONFIG ready ") if status.startswith("CONFIG ready ") else ""
            self.update(config=config)
            last, last_event, next_check = -1, 0, 0

            def publish():
                nonlocal last, last_event
                rows = list(islice(reversed(link.rows.copy()), 40))
                if rows and rows[0]["time_us"] < last:
                    archive.close()
                    self.reset(kind="live", port=selected, detail="Board restarted")
                    self.update(config=config)
                    last = -1
                for row in reversed(rows):
                    if row["time_us"] > last:
                        try:
                            archive.add(row)
                        except (OSError, ValueError) as error:
                            archive.close()
                            self.update(queueError=f"Could not save live recording: {error}")
                        point = reading(row)
                        if status in ("CONFIG pending", "CONFIG invalid"):
                            point["pitch"] = point["rate"] = None
                        self.append(point)
                        last = row["time_us"]
                for instant, label in link.events.copy():
                    if instant > last_event:
                        if label.startswith(("READY lift", "START", "STOP", "FAULT", "E ", "LOG saved", "LOG storage")):
                            self.event(label)
                        last_event = instant

            def progress(identifier, current, size):
                if not self.keep(selected):
                    raise RuntimeError("Transfer interrupted")
                self.update(queue="transferring", progress={"id": identifier, "count": current, "size": size})
                publish()

            while self.keep(selected):
                publish()
                now = time.monotonic()
                if self.sync_now or now >= next_check:
                    self.sync_now = False
                    next_check = now + 1.8
                    if link.latest()["mode"] == "idle":
                        try:
                            answer = collect_one(link, self.root, progress)
                            state = "empty" if answer == "LOG empty" else "waiting" if answer == "LOG busy" else "saved"
                            if state == "saved":
                                self.event(f"Run {answer.split()[-1]} saved to Mac")
                                if self.cloud:
                                    self.cloud.wake.set()
                                with self.lock:
                                    self.saved_count += 1
                                next_check = time.monotonic()
                            self.update(queue=state, progress=None)
                        except (OSError, RuntimeError, ValueError) as err:
                            self.update(queue="error", progress=None, queueError=str(err))
                    else:
                        self.update(queue="waiting", progress=None)
                link.wait(.06)
        finally:
            self.link = None
            try:
                archive.close()
            finally:
                link.close()

    def micropython(self, selected):
        self.reset(kind="probing", port=selected, detail="Starting the MicroPython IMU monitor")
        transport = SerialTransport(selected, timeout=.2)
        try:
            transport.enter_raw_repl(soft_reset=False, timeout_overall=2)
            transport.exec_raw_no_follow(PREPARE_BOARD + "\n" + (IMU / "monitor_live.py").read_text())
            last_seen = time.monotonic()
            partial = b""
            while self.keep(selected) and self.want_micro:
                partial += transport.serial.readline()
                if partial.endswith(b"\n"):
                    line, partial = partial.decode(errors="replace").strip(), b""
                    if line.startswith("MP_ERROR "):
                        raise RuntimeError(line[9:])
                    if line.startswith("MP "):
                        t, ax, ay, az, gx, gy, gz, temp, chip = json.loads(line[3:])
                        with self.lock:
                            pitch = self.pitch_from_accel(ax / 16384, ay / 16384, az / 16384)
                        row = {"time_us": t * 1000, "mode": "sensor", "dis": 1,
                               "imu_die_c": 36.53 + temp / 340, "pitch_deg": pitch,
                               "esp32_die_c": chip, "ax": ax / 16384, "ay": ay / 16384, "az": az / 16384,
                               "gx": gx / 131, "gy": gy / 131, "gz": gz / 131}
                        self.append(reading(row))
                        self.update(kind="micropython", detail="MicroPython · IMU monitor", queue="offline")
                        last_seen = time.monotonic()
                if b"\x04" in partial or time.monotonic() - last_seen > 2:
                    raise RuntimeError("MicroPython stopped sending IMU readings")
        finally:
            try:
                if transport.in_raw_repl:
                    transport.serial.write(b"\x03")
                    transport.read_until(1, b"\x04\x04>", timeout=.5)
                    transport.exit_raw_repl()
            except OSError:
                pass
            transport.close()

    def run(self):
        while not self.stop.is_set():
            options = ports()
            selected = "bluetooth" if self.transport == "bluetooth" else self.port or (options[0] if len(options) == 1 else None)
            if not selected or not self.keep(selected):
                detail = "USB monitoring paused" if not self.enabled else (
                    "Choose a USB device" if len(options) > 1 else "Waiting for a Nano on USB")
                if self.status["kind"] != "offline" or self.status["detail"] != detail:
                    self.reset(kind="offline", port="", detail=detail)
            else:
                try:
                    self.live(selected)
                    if self.keep(selected) and self.want_micro:
                        self.micropython(selected)
                except (OSError, RuntimeError, ValueError, TransportError) as err:
                    self.reset(kind="error", port=selected, detail=str(err))
                    self.stop.wait(1.5)
                finally:
                    self.want_micro = False
            self.stop.wait(.3)


def handler(monitor, root, address):
    class DashboardHandler(BaseHTTPRequestHandler):
        def reply(self, data, content_type, status=200, simulator=False):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            policy = ("default-src 'self' https://cdn.jsdelivr.net; script-src 'self' https://cdn.jsdelivr.net 'wasm-unsafe-eval'; "
                      "style-src 'self' 'unsafe-inline'; worker-src 'self' blob: https://cdn.jsdelivr.net; "
                      "img-src 'self' data:; object-src 'none'; frame-ancestors 'self'"
                      if simulator else "default-src 'self'; style-src 'self'; object-src 'none'; frame-ancestors 'self'")
            self.send_header("Content-Security-Policy", policy)
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def send_json(self, data, status=200):
            self.reply(json.dumps(data, separators=(",", ":"), allow_nan=False).encode(), "application/json", status)

        def do_GET(self):
            if self.headers.get("Host") not in address:
                return self.send_json({"error": "Local dashboard only"}, 403)
            url = urlsplit(self.path)
            try:
                if url.path in ASSETS:
                    name, kind = ASSETS[url.path]
                    return self.reply((HERE / name).read_bytes(), kind)
                if url.path.startswith("/simulator/"):
                    name = url.path.removeprefix("/simulator/") or "index.html"
                    if name in SIM_ASSETS:
                        path = SIMULATOR / name if name != "dashboard-theme.css" else HERE / "simulator-theme.css"
                        body = path.read_bytes()
                        if name.endswith(".html"):
                            body = body.replace(b"</head>", b'<link rel="stylesheet" href="./dashboard-theme.css"></head>')
                            body = body.replace(b"<body>", b'<body class="dashboard-embedded">')
                        types = {".html": "text/html", ".css": "text/css", ".js": "text/javascript", ".json": "application/json"}
                        return self.reply(body, types.get(path.suffix, "application/octet-stream"), simulator=True)
                if url.path == "/api/state":
                    after = int(parse_qs(url.query).get("after", ["0"])[0])
                    return self.send_json(monitor.snapshot(after))
                if url.path == "/api/runs":
                    return self.send_json(sorted([*run_index(root), *(item for _, item in bench_index().values())],
                                                 key=lambda row: row["date"], reverse=True))
                if match := re.fullmatch(r"/api/run/([A-Za-z0-9-]+)(/csv)?", url.path):
                    item = bench_index().get(match[1]) if match[1].startswith("bench-") else None
                    if item:
                        path, meta = item
                        return self.reply(path.read_bytes(), "text/csv; charset=utf-8") if match[2] else self.send_json(read_bench(path, meta))
                    if match[1].startswith("usb-"):
                        if path := usb_trials(root).get(match[1][4:]):
                            return self.reply(path.read_bytes(), "text/csv; charset=utf-8") if match[2] else self.send_json(read_usb_trial(path))
                    if path := run_file(root, match[1]):
                        return self.reply(path.read_bytes(), "text/csv; charset=utf-8") if match[2] else self.send_json(read_run(path))
            except (OSError, ValueError, KeyError) as err:
                return self.send_json({"error": str(err)}, 400)
            return self.send_json({"error": "Not found"}, 404)

        def do_POST(self):
            origin = self.headers.get("Origin")
            if self.headers.get("Host") not in address or origin not in {f"http://{host}" for host in address}:
                return self.send_json({"error": "Local dashboard only"}, 403)
            if self.path not in ("/api/control", "/api/import-runs"):
                return self.send_json({"error": "Not found"}, 404)
            try:
                length = int(self.headers.get("Content-Length", "0"))
                maximum = 32 * 1024 * 1024 if self.path == "/api/import-runs" else 1024
                if not 0 < length <= maximum or self.headers.get_content_type() != "application/json":
                    raise ValueError("Expected a dashboard action")
                data = json.loads(self.rfile.read(length))
                if self.path == "/api/import-runs":
                    return self.send_json(import_site_runs(root, data))
                if not isinstance(data, dict):
                    raise ValueError("Expected a dashboard action")
                port = data.get("port") or None
                if port and port not in ports():
                    raise ValueError("Select a connected USB device")
                action = data["action"]
                if action in ("start-preview", "stop-preview", "preview-sample"):
                    monitor.preview(action, data.get("sample"))
                elif action in ("drive", "stop-run", "ble-pin", "reset"):
                    return self.send_json(monitor.board_action(action, data))
                else:
                    monitor.command(action, port)
                return self.send_json({"ok": True})
            except (TypeError, KeyError, ValueError, OSError, RuntimeError) as err:
                return self.send_json({"error": str(err)}, 400)

        def log_message(self, *args):
            pass

    return DashboardHandler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="Nano USB serial port")
    parser.add_argument("--http-port", type=int, default=8765)
    parser.add_argument("--runs", type=Path, default=RUNS)
    parser.add_argument("--no-open", action="store_true", help="Print the address without opening the browser")
    parser.add_argument("--no-cloud", action="store_true", help="Use only the local run library")
    args = parser.parse_args()
    root = args.runs.resolve()
    root.mkdir(parents=True, exist_ok=True)
    monitor = Monitor(root, args.port, not args.no_cloud)
    address = {f"127.0.0.1:{args.http_port}", f"localhost:{args.http_port}"}
    try:
        with ThreadingHTTPServer(("127.0.0.1", args.http_port), handler(monitor, root, address)) as server:
            url = f"http://127.0.0.1:{args.http_port}"
            print(f"BalanceBot dashboard · {url}", flush=True)
            if not args.no_open:
                webbrowser.open(url)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        monitor.stop.set()
        if monitor.cloud:
            monitor.cloud.wake.set()
        monitor.worker.join(timeout=4)


if __name__ == "__main__":
    main()
