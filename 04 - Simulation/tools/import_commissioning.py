"""Import the assembled robot's accepted calibration and stationary IMU statistics."""

import csv
import json
import math
from pathlib import Path
import re
import statistics

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT.parent / "05 - Firmware" / "MiniP5Lqr" / "robot_config.h"
COMMISSIONING = ROOT.parent / "03 - Bench Tests" / "Commissioning"


def project(values, axis):
    return sum(value * component for value, component in zip(values, axis, strict=True))


def render():
    config_id = re.search(r'kRobotConfigId\[\]\s*=\s*"([^"]+)"', FIRMWARE.read_text())[1]
    folder = COMMISSIONING / config_id
    path = folder / "measurements.json"
    config = json.loads(path.read_text())
    with (folder / "upright.csv").open(newline="") as capture:
        meta = json.loads(capture.readline().removeprefix("META "))
        rows = list(csv.DictReader(capture))

    registers = dict(meta["configured_registers"])
    if (config["id"] != config_id or meta["who_am_i"] != 0x68 or
            meta["capture_status"] != "complete" or meta["i2c_errors"] or
            len(rows) != meta["samples"] or not meta["original_registers_restored"] or
            any(registers[key] != value for key, value in {0x19: 4, 0x1A: 2, 0x1B: 0, 0x1C: 0}.items())):
        raise ValueError("Expected a complete commissioned MPU-6050 capture at 200 Hz, ±250 °/s and ±2 g")

    axes = [config[key] for key in ("forward", "pitch_axis", "up")]
    streams = {name: [] for name in ("accel", "gyro")}
    for row in rows:
        raw = tuple(int(row[f"{axis}_raw"]) for axis in "xyz")
        streams[row["sensor"]].append([project(raw, axis) for axis in axes])

    return {
        "source": str(path.relative_to(ROOT.parent)),
        **config,
        "sensor": "MPU-6050",
        "address": meta["address"],
        "gyro_scale_dps": 1 / 131,
        "accel_scale_g": 1 / 16384,
        "imu_hz": 200,
        "stationary_sample_hz": len(streams["gyro"]) * 1e6 / meta["elapsed_us"],
        "pitch_bias_dps": math.degrees(project(config["gyro_bias_rad_s"], config["pitch_axis"])),
        "gyro_noise_dps": [statistics.pstdev(axis) / 131 for axis in zip(*streams["gyro"])],
        "accel_noise_g": [statistics.pstdev(axis) / 16384 for axis in zip(*streams["accel"])],
    }


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    output = ROOT / "engine" / "data" / "assembled.json"
    expected = json.dumps(render(), indent=2) + "\n"
    if args.check:
        if output.read_text() != expected:
            parser.exit(1, "Re-import the accepted commissioning record.\n")
    else:
        output.write_text(expected)
