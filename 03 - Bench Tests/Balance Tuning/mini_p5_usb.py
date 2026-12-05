"""Verify a MINI P5 build or collect standalone balance runs over USB."""

import argparse
from collections import deque
import csv
import glob
import json
import math
import os
from pathlib import Path
import re
import statistics
import struct
import sys
import tempfile
import threading
import time
import zlib

import serial

ROBOT_CONFIG = Path(__file__).resolve().parents[2] / "05 - Firmware" / "MiniP5Lqr" / "robot_config.h"
PROFILES = ROBOT_CONFIG.with_name("profiles.h")

BASE_FIELDS = (
    "time_us mode dis ax ay az gx gy gz pitch_deg rate_deg_s target_rad_s2 "
    "shaft_rad_s axle_m trim_deg gyro_age_us accel_age_us gyro_n accel_n i2c_errors "
    "late_frames max_gap_us left_net right_net left_edges right_edges left_dir right_dir"
).split()
USB_FIELDS = BASE_FIELDS + ["imu_temp_raw", "esp32_temp_centi"]
FIELDS = USB_FIELDS + ["run_id", "run_elapsed_us", "requested_forward_milli", "requested_turn_milli"]
RUN_HEADER = struct.Struct("<8sQQII32s96s")
RUN_SAMPLE = struct.Struct("<Q11f2i3H2h2B2b6x")
RUN_SAMPLE_V2 = struct.Struct("<Q11f2i3H2h2B2b2h2x")
RUN_FIELDS = (
    "elapsed_us ax_g ay_g az_g gx_rad_s gy_rad_s gz_rad_s pitch_rad rate_rad_s target_rad_s2 "
    "shaft_rad_s axle_m left_net right_net gyro_age_us accel_age_us gap_us imu_die_c esp32_die_c "
    "left_dir right_dir left_step_command right_step_command"
).split()


def parse_telemetry(payload):
    values = payload.split(",")
    if len(values) not in (len(BASE_FIELDS), len(USB_FIELDS), len(FIELDS)):
        return None
    return {key: value if key in ("mode", "run_id") else float(value)
            for key, value in zip(FIELDS, values)}


class Link:
    def __init__(self, port, log=None, *, bench=False, heartbeat=True):
        self.port = serial.Serial(port, 115200, timeout=.04, write_timeout=.15, exclusive=True)
        self.rows = deque(maxlen=6000)
        self.events = deque(maxlen=100)
        self.lock = threading.Lock()
        self.finished = threading.Event()
        self.failed = None
        self.log = log
        self.ping = ("bench ping" if bench else "ping") if heartbeat else None
        self.worker = threading.Thread(target=self.read, daemon=True)
        self.worker.start()

    def send(self, command):
        with self.lock:
            self.port.write((command + "\n").encode())

    def read(self):
        next_ping = 0
        partial = b""
        try:
            while not self.finished.is_set():
                now = time.monotonic()
                if self.ping and now >= next_ping:
                    self.send(self.ping)
                    next_ping = now + .15
                partial += self.port.readline()
                if not partial.endswith(b"\n"):
                    if len(partial) > 2048:
                        partial = b""
                    continue
                kind, _, payload = partial.decode(errors="replace").strip().partition(" ")
                partial = b""
                if kind == "E":
                    self.events.append((time.monotonic(), payload))
                elif kind == "T":
                    row = parse_telemetry(payload)
                    if row is not None:
                        self.rows.append(row)
                        if self.log:
                            self.log.writerow(row)
        except (OSError, ValueError) as err:
            self.failed = err

    def wait(self, seconds):
        if self.finished.wait(seconds) or self.failed:
            raise RuntimeError(f"USB link stopped: {self.failed}")

    def command(self, command, response=None, seconds=1.5):
        start = time.monotonic()
        self.send(command)
        end = start + seconds
        while time.monotonic() < end:
            for stamp, event in list(self.events):
                if stamp < start:
                    continue
                if event.startswith(("REJECT", "FAULT")) or response is None or event.startswith(response):
                    return event
            self.wait(.002 if command.startswith("log read ") else .02)
        raise RuntimeError(f"No response to {command!r}")

    def require(self, command, expected):
        answer = self.command(command, expected)
        if not answer.startswith(expected):
            raise RuntimeError(answer)
        return answer

    def latest(self):
        if not self.rows:
            raise RuntimeError("Nano has supplied no telemetry")
        return self.rows[-1]

    def close(self):
        self.finished.set()
        self.worker.join(timeout=1)
        self.port.close()


def check_signals(link):
    # Exercise STEP/DIR with DIS held high throughout.
    link.wait(.3)
    initial = link.latest()
    link.require("signals", "OK signals")
    link.wait(3.2)
    end = link.latest()
    rows = [r for r in list(link.rows) if initial["time_us"] <= r["time_us"] <= end["time_us"]]
    samples = end["time_us"] - initial["time_us"]
    hz = {key: (end[key] - initial[key]) * 1_000_000 / samples for key in ("gyro_n", "accel_n")}
    both_directions = {(int(r["left_dir"]), int(r["right_dir"])) for r in rows
                       if r["mode"] == "signals" and r["left_edges"] > 0}
    finished = any(msg == "STOP signals complete" for _, msg in link.events)
    if (not finished or end["mode"] != "idle" or any(r["dis"] != 1 for r in rows) or
            end["left_edges"] != end["right_edges"] or not 4100 <= end["left_edges"] <= 4300 or
            abs(end["left_net"]) > 32 or end["left_net"] != end["right_net"] or
            both_directions != {(0, 1), (1, 0)} or end["max_gap_us"] > 7000):
        raise RuntimeError(f"USB signal or timing check failed: {end}, ODR={hz}")
    return end, {
        "gyro_hz": round(hz["gyro_n"], 2), "accel_hz": round(hz["accel_n"], 2),
        "max_imu_age_us": {key: int(max(r[key] for r in rows)) for key in ("gyro_age_us", "accel_age_us")},
        "i2c_errors_during_signals": int(end["i2c_errors"] - initial["i2c_errors"]),
        "max_control_gap_us": int(end["max_gap_us"]),
        "frames_over_6ms_during_signals": int(end["late_frames"] - initial["late_frames"]),
        "steps": {key: int(end[key]) for key in ("left_edges", "right_edges", "left_net", "right_net")},
        "dir_levels_observed": sorted(both_directions),
        "disable_high_in_all_samples": True,
    }


def check_robot_config(link):
    current = re.search(r'kRobotConfigId\[\]\s*=\s*"([^"]+)"', ROBOT_CONFIG.read_text())
    if not current or current[1] == "pending":
        raise RuntimeError("Run guided MicroPython commissioning first")
    answer = link.require("config", "CONFIG ready ")
    if answer != f"CONFIG ready {current[1]}":
        raise RuntimeError(f"Nano reported {answer!r}. Rebuild and flash config {current[1]}.")
    profile_id = re.search(r'kControllerProfileId\[\]\s*=\s*"([^"]+)"', PROFILES.read_text())[1]
    method = "PD" if "kRobotUsePd = true" in ROBOT_CONFIG.read_text() else "LQR"
    answer = link.require("controller", "CONTROLLER ")
    if answer != f"CONTROLLER {method} {profile_id}":
        raise RuntimeError(f"Nano reported {answer!r}. Rebuild and flash {method} profile {profile_id}.")
    return current[1]


def verify(link, signals_only=False, init_logs=False):
    link.require("bench", "OK bench")
    identity = link.command("status")
    if not signals_only and identity not in ("READY imu=0x68 id=0x68", "READY imu=0x69 id=0x68"):
        raise RuntimeError(identity)
    if not signals_only:
        config_id = check_robot_config(link)
        storage = link.require("log status", "LOG status ")
        if storage.startswith("LOG status unavailable"):
            if not init_logs:
                raise RuntimeError("Log storage is unavailable. For a first install from MicroPython, use --verify --init-logs.")
            confirm = input("First C++ install from MicroPython, with motor battery off? Type 'initialize' to format the log partition. ")
            if confirm != "initialize":
                raise RuntimeError("Log storage initialization cancelled")
            answer = link.command("log init new install", ("LOG initialized", "LOG initialization failed", "LOG busy"), seconds=60)
            if answer != "LOG initialized":
                raise RuntimeError(answer)
            storage = link.require("log status", "LOG status mounted ")
        if int(storage.split()[-1]) == 0:
            raise RuntimeError("Nano has no recording buffer")
    end, result = check_signals(link)
    result = {"identity": identity, **result}
    if signals_only:
        result["scope"] = "STEP/DIR and DIS only"
        return result
    if (min(result["gyro_hz"], result["accel_hz"]) < 195 or result["i2c_errors_during_signals"] or
            not all(0 <= age < 20000 for age in result["max_imu_age_us"].values())):
        raise RuntimeError(f"IMU sample timing or I2C errors: {result}")
    link.require("faultcheck", "OK stale-test")
    link.wait(.4)
    stale_end = link.latest()
    events = [msg for _, msg in link.events]
    fault_rows = [r for r in link.rows if r["time_us"] > end["time_us"]]
    if ("FAULT stale IMU" not in events or stale_end["mode"] != "idle" or
            any(r["dis"] != 1 for r in fault_rows) or not 25 <= stale_end["left_edges"] <= 40 or
            stale_end["left_edges"] != stale_end["right_edges"]):
        raise RuntimeError(f"Stale-IMU shutdown check failed: {stale_end}, {events}")
    accel_rows = [r for r in list(link.rows) if end["time_us"] - 1_000_000 <= r["time_us"] <= end["time_us"]]
    accel = tuple(statistics.mean(row[key] for row in accel_rows) for key in ("ax", "ay", "az"))
    gravity = math.hypot(*accel)
    return {
        **result, "robot_config": config_id, "buffer_frames": int(storage.split()[-1]), "fault": "stale IMU",
        "accel_mean_g": [round(value, 5) for value in accel],
        "accel_mean_norm_g": round(gravity, 5),
        "stationary_gravity_plausible": abs(gravity-1) < .07 and max(map(abs, accel)) < 1.99,
        "fault_left_edges": int(stale_end["left_edges"]), "fault_right_edges": int(stale_end["right_edges"]),
    }


def preview(link):
    link.require("bench", "OK bench")
    check_robot_config(link)
    print("Move the chassis slowly forward and backward. Motors stay disabled during this 12-second check.")
    for _ in range(24):
        link.wait(.5)
        row = link.latest()
        ages = (row["gyro_age_us"], row["accel_age_us"])
        if row["mode"] != "idle" or row["dis"] != 1 or not all(0 <= age < 20000 for age in ages):
            raise RuntimeError("Expected the drivers disabled with fresh IMU data")
        print(f'Pitch {row["pitch_deg"]:+6.2f}°  rate {row["rate_deg_s"]:+6.1f}°/s  '
              f'wheel acceleration request {row["target_rad_s2"]:+7.1f} rad/s²')


def tilt_wheels(link):
    link.require("bench", "OK bench")
    check_robot_config(link)
    link.require("tilt wheels", "OK tilt wheels")
    print("Tilt slowly near balance trim. Press Ctrl+C to stop.", flush=True)
    while True:
        link.wait(.5)
        row = link.latest()
        if row["mode"] == "idle":
            end = next((msg for _, msg in reversed(link.events.copy()) if msg.startswith(("STOP", "FAULT"))), "")
            if end.startswith("FAULT") or row["dis"] != 1:
                raise RuntimeError(end or "Tilt test ended unexpectedly")
            print(end or "Tilt test stopped")
            return
        print(f'Pitch {row["pitch_deg"]:+6.2f}°  wheel command '
              f'{row["shaft_rad_s"] * 1600 / math.tau:+6.0f} steps/s', flush=True)


def save_run(folder, data, crc):
    body = memoryview(data)[:-4]
    if len(body) < RUN_HEADER.size or struct.unpack_from("<I", data, len(body))[0] != crc or zlib.crc32(body) != crc:
        raise ValueError("Run checksum mismatch")
    magic, duration, frames, count, width, config, reason = RUN_HEADER.unpack_from(body)
    if (magic not in (b"BBRUN01\0", b"BBRUN02\0") or width != RUN_SAMPLE.size or count > frames or
            len(body) != RUN_HEADER.size + count * width):
        raise ValueError("Invalid run header or length")
    new_format = magic == b"BBRUN02\0"
    if new_format and int.from_bytes(reason[80:88], "little") != int(folder.name, 16):
        raise ValueError("Run ID does not match the file")
    metadata = {
        "config": config.split(b"\0", 1)[0].decode(), "stop_reason": reason.split(b"\0", 1)[0].decode(),
        "duration_us": duration, "frames": frames, "stored_frames": count,
        "overwritten_frames": frames - count, "crc32": f"{crc:08x}",
    }
    folder.mkdir(exist_ok=True)
    raw = folder / "run.bbr"
    if raw.exists() and raw.read_bytes() != data:
        raise ValueError(f"A different run already exists in {folder}")
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        staging = Path(tmp)
        (staging / raw.name).write_bytes(data)
        (staging / "run.json").write_text(json.dumps(metadata, indent=2) + "\n")
        with (staging / "telemetry.csv").open("w", newline="") as output:
            writer = csv.writer(output)
            input_fields = ["requested_forward_milli", "requested_turn_milli"] if new_format else []
            writer.writerow(RUN_FIELDS + input_fields)
            sample_format = RUN_SAMPLE_V2 if new_format else RUN_SAMPLE
            for row in sample_format.iter_unpack(body[RUN_HEADER.size:]):
                imu_c = None if row[17] == -32768 else 25 + row[17] / 256
                chip_c = None if row[18] == -32768 else row[18] / 100
                writer.writerow((*row[:17], imu_c, chip_c, *row[19:]))
        for path in staging.iterdir():
            with path.open("rb") as completed:
                os.fsync(completed.fileno())
            path.replace(folder / path.name)
    for path in (folder, folder.parent):
        fd = os.open(path, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    if raw.read_bytes() != data:
        raise ValueError("Saved binary verification failed")
    return metadata


def collect_one(link, directory, progress=None):
    status = link.command("log next", ("LOG next ", "LOG empty", "LOG busy", "LOG unavailable"), seconds=10)
    if status in ("LOG empty", "LOG busy"):
        return status
    if not status.startswith("LOG next "):
        raise RuntimeError(f"Nano log queue: {status}")
    _, _, run_id, count, crc = status.split()
    size = int(count)
    if not re.fullmatch(r"[0-9a-f]{16}", run_id) or not RUN_HEADER.size < size <= 4*1024*1024 + RUN_HEADER.size + 4:
        raise ValueError("Invalid run ID or transfer length")
    folder = directory / run_id
    raw = folder / "run.bbr"
    identity = (run_id, size, crc)
    saved_partial = getattr(link, "partial_run", None)
    data = (bytearray(raw.read_bytes()) if raw.exists() else
            saved_partial[1] if saved_partial and saved_partial[0] == identity else bytearray())
    link.partial_run = (identity, data)
    if progress:
        progress(run_id, len(data), size)
    next_progress = time.monotonic() + .2
    misses = 0
    while len(data) < size:
        offset = len(data)
        if link.latest()["mode"] != "idle":
            return "LOG busy"
        block = b""
        if getattr(link, "burst_enabled", False) and misses < 3:
            block = link.read_burst(run_id, offset, size)
            misses = 0 if block else misses + 1
            if not block and misses < 3:
                continue
        if not block:
            response = link.command(f"log read {run_id} {offset}", ("LOG data ", "LOG busy", "LOG error"))
            if response == "LOG busy":
                return response
            prefix = f"LOG data {run_id} {offset} "
            if not response.startswith(prefix):
                raise RuntimeError(f"Interrupted log transfer: {response}")
            block = bytes.fromhex(response[len(prefix):])
            if not 0 < len(block) <= min(512, size - offset):
                raise ValueError("Invalid run block length")
        data.extend(block)
        if progress and time.monotonic() >= next_progress:
            progress(run_id, len(data), size)
            next_progress = time.monotonic() + .2
    if len(data) != size:
        raise ValueError("Invalid saved run length")
    link.partial_run = None
    metadata = save_run(folder, data, int(crc, 16))
    result = link.command(f"log ack {run_id} {crc}", ("LOG cleared ", "LOG busy", "LOG error"))
    if result == "LOG busy":
        return result
    if result != f"LOG cleared {run_id}":
        raise RuntimeError(f"Run saved locally. Nano did not confirm clearing it: {result}")
    print(f"Saved {folder} ({metadata['stored_frames']} frames, {metadata['stop_reason']}).", flush=True)
    return result


def collect(directory, port, once, writer=None):
    directory.mkdir(parents=True, exist_ok=True)
    print(f"Collecting completed runs in {directory}. Press Ctrl+C to close.", flush=True)
    warning = None
    while True:
        link = None
        try:
            ports = glob.glob("/dev/cu.usbmodem*")
            selected = port or (ports[0] if len(ports) == 1 else None)
            if not selected:
                raise RuntimeError("Waiting for one Nano on USB")
            link = Link(selected, writer)
            while True:
                status = collect_one(link, directory)
                warning = None
                if status == "LOG empty" and once:
                    return
                if status in ("LOG busy", "LOG empty"):
                    link.wait(.75)
        except (OSError, RuntimeError, ValueError) as err:
            if once:
                raise
            if str(err) != warning:
                warning = str(err)
                print(warning, file=sys.stderr, flush=True)
        finally:
            if link:
                link.close()
        time.sleep(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    ports = glob.glob("/dev/cu.usbmodem*")
    parser.add_argument("--port", default=ports[0] if len(ports) == 1 else None)
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument("--verify", action="store_true", help="USB-only STEP readback, sample timing and stale fault")
    scope.add_argument("--signals-only", action="store_true", help="USB-only STEP/DIR and DIS without the IMU")
    scope.add_argument("--preview", action="store_true", help="Display live pitch and command with the motors disabled")
    scope.add_argument("--tilt-wheels", action="store_true", help="Run the wheel response test on a stand")
    scope.add_argument("--collect", type=Path, metavar="DIR", help="Collect completed onboard runs whenever USB is connected")
    scope.add_argument("--stop", action="store_true", help="Disarm an ongoing balance run without resetting")
    scope.add_argument("--reset", action="store_true", help="Save the current run and restart the Nano")
    scope.add_argument("--ble-pin", action="store_true", help="Show the Nano's Bluetooth pairing PIN over USB")
    parser.add_argument("--init-logs", action="store_true", help="Allow a one-time log partition format with --verify")
    parser.add_argument("--once", action="store_true", help="Exit after collecting all currently queued runs")
    parser.add_argument("--log", type=Path, help="New telemetry CSV path")
    args = parser.parse_args()
    if args.init_logs and not args.verify:
        parser.error("Use --init-logs with --verify on the first C++ install from MicroPython")
    if args.once and not args.collect:
        parser.error("Use --once with --collect")
    if args.collect:
        try:
            if args.log:
                with args.log.open("x", newline="") as output:
                    writer = csv.DictWriter(output, FIELDS)
                    writer.writeheader()
                    collect(args.collect, args.port, args.once, writer)
            else:
                collect(args.collect, args.port, args.once)
        except KeyboardInterrupt:
            pass
        except (OSError, RuntimeError, ValueError) as err:
            parser.exit(1, f"{err}\n")
        return
    if not args.port:
        parser.error("Specify --port for the Nano USB serial device")
    handle = args.log.open("x", newline="") if args.log else None
    writer = csv.DictWriter(handle, FIELDS) if handle else None
    if writer:
        writer.writeheader()
    link = Link(args.port, writer, bench=not (args.stop or args.reset or args.ble_pin))
    try:
        if args.stop:
            print(link.require("stop", "STOP operator"))
        elif args.reset:
            link.send("reset")
            print("Save and restart requested.")
        elif args.ble_pin:
            print(link.require("ble pin", "BLE PIN "))
        elif args.preview:
            preview(link)
        elif args.tilt_wheels:
            tilt_wheels(link)
        else:
            report = verify(link, args.signals_only, args.init_logs)
            print(json.dumps(report, indent=2))
            if not args.signals_only and not report["stationary_gravity_plausible"]:
                parser.exit(2, "Stationary accelerometer failed. Keep motor battery off.\n")
    except (EOFError, KeyboardInterrupt):
        pass
    except (OSError, RuntimeError) as err:
        parser.exit(1, f"{err}\n")
    finally:
        try:
            if args.tilt_wheels:
                link.send("stop")
        finally:
            try:
                link.close()
            finally:
                if handle:
                    handle.close()


if __name__ == "__main__":
    main()
