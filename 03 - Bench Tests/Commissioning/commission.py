"""Guide a MicroPython commissioning session and update the C++ robot configuration."""

import argparse
import csv
from datetime import datetime, timezone
import glob
import json
import math
from pathlib import Path
import shutil
import statistics
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
BENCH = HERE.parent
SKETCH = BENCH.parent / "05 - Firmware" / "MiniP5Lqr"
sys.path.insert(0, str(BENCH / "IMU"))
from run_capture import capture, PREPARE_BOARD


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def unit(v):
    length = math.hypot(*v)
    if length < .02:
        raise ValueError("The poses did not establish a usable axis")
    return tuple(x / length for x in v)


def mean_axes(rows):
    return tuple(map(statistics.mean, zip(*(axes for _, axes in rows))))


def read_capture(path):
    lines = path.read_text().splitlines()
    meta = json.loads(next(line[5:] for line in lines if line.startswith("META ")))
    if (meta["who_am_i"] not in (0x68, 0x6C) or meta["capture_status"] != "complete" or meta["i2c_errors"] or
            not meta["original_registers_restored"]):
        raise ValueError(f"Unclean IMU capture in {path.name}. Check the IMU and wiring.")
    temperatures = meta["temperature_samples"]
    if not temperatures or any(not -10 < row[2] < 60 for row in temperatures):
        raise ValueError(f"IMU temperature is outside the indoor bench screening range in {path.name}")
    scales = ({"accel": 1 / 16384, "gyro": math.radians(1 / 131)}
              if meta["who_am_i"] == 0x68 else {"accel": .000061, "gyro": math.radians(.0175)})
    first = lines.index("time_us,sensor,x_raw,y_raw,z_raw")
    events = []
    streams = {"accel": [], "gyro": []}
    for time, sensor, *counts in csv.reader(lines[first + 1:]):
        raw = tuple(map(int, counts))
        if sensor == "accel" and max(map(abs, raw)) >= 32623:
            raise ValueError(f"Accelerometer clipped in {path.name}")
        scale = scales[sensor]
        row = int(time), tuple(count * scale for count in raw)
        streams[sensor].append(row)
        events.append((sensor, *row))
    if len(events) != meta["samples"]:
        raise ValueError(f"Incomplete sample file {path.name}")
    for sensor, rows in streams.items():
        times = [time for time, _ in rows]
        rate = len(times) * 1e6 / meta["elapsed_us"]
        if not 195 <= rate <= 230 or any(not 0 < b - a < 20_000 for a, b in zip(times, times[1:])):
            raise ValueError(f"{sensor} sampling was irregular in {path.name} ({rate:.1f} Hz)")
    events.sort(key=lambda row: (row[1], row[0]))
    return streams, events


def pose(port, folder, name, prompt):
    input(f"{prompt} Hold still and press Enter. ")
    path = folder / f"{name}.csv"
    capture(BENCH / "IMU" / "capture_mpu6050.py", path, port, duration_us=2_000_000)
    streams, _ = read_capture(path)
    accel = mean_axes(streams["accel"])
    gyro = mean_axes(streams["gyro"])
    if (not .93 < math.hypot(*accel) < 1.07 or math.hypot(*gyro) >= math.radians(3) or
            max(map(statistics.pstdev, zip(*(v for _, v in streams["gyro"])))) >= math.radians(1) or
            max(map(statistics.pstdev, zip(*(v for _, v in streams["accel"])))) >= .035):
        raise ValueError(f"The {name} hold was unstable or disagreed with gravity. Check the raw capture.")
    return accel, gyro


def measure_mount(port, folder):
    vertical, bias = pose(port, folder, "upright", "Set the chassis upright with the axle level.")
    front, _ = pose(port, folder, "forward", "Lean the chassis about 15 degrees forward around the wheel axle.")
    back, _ = pose(port, folder, "backward", "Lean the chassis about 15 degrees backward around the wheel axle.")
    flat, _ = pose(port, folder, "flat", "Rest the chassis in the flat pose you will start each trial from.")
    up, flat = unit(vertical), unit(flat)
    delta = tuple(b - f for b, f in zip(back, front))
    forward = unit(tuple(x - dot(delta, up) * u for x, u in zip(delta, up)))
    axis = tuple(up[(i + 1) % 3] * forward[(i + 2) % 3] -
                 up[(i + 2) % 3] * forward[(i + 1) % 3] for i in range(3))

    def pitch(a):
        return math.degrees(math.atan2(-dot(a, forward), dot(a, up)))

    front_deg, back_deg = pitch(front), pitch(back)
    if (not 7 < front_deg < 30 or not -30 < back_deg < -7 or
            max(abs(dot(front, axis)), abs(dot(back, axis))) > .10 or
            abs(dot(flat, up)) >= .5 or abs(dot(flat, axis)) >= .2):
        raise ValueError("Pose geometry disagrees with pitch around the wheel axle. Repeat the holds.")
    return dict(up=up, forward=forward, pitch_axis=axis, gyro_bias_rad_s=bias, flat=flat,
                forward_deg=front_deg, backward_deg=back_deg)


FILTER_REPLAY = r'''
#include <iostream>
#include <cstring>
#include "control.h"
using namespace balancebot;
int main() {
    const Profile *profile = nullptr;
    for (const auto &candidate : kProfiles) {
        if (!std::strcmp(candidate.name, "mid")) profile = &candidate;
    }
    if (!profile) return 1;
    Estimator estimator;
    float tau, hz, dt, axial, vertical, norm, rate;
    if (!(std::cin >> tau >> hz)) return 1;
    while (std::cin >> dt >> axial >> vertical >> norm >> rate) {
        estimator.sample(*profile, dt, axial, vertical, norm, rate, tau, hz);
        std::cout << estimator.theta / kRad << ' ' << estimator.q / kRad << '\n';
    }
}
'''


def replay_filter(events, config, folder):
    tau, hz = config["accel_tau_s"], config["rate_hz"]
    replay = [f"{tau} {hz}\n"]
    references = []
    accel = None
    previous = None
    integrated = 0.0
    for sensor, time, v in events:
        if sensor == "accel":
            accel, accel_time = v, time
            continue
        if accel is None or time - accel_time >= 20_000:
            continue
        rate = dot(tuple(x - b for x, b in zip(v, config["gyro_bias_rad_s"])), config["pitch_axis"])
        axial, vertical = dot(accel, config["forward"]), dot(accel, config["up"])
        reference = math.degrees(math.atan2(-axial, vertical))
        g = math.hypot(*accel)
        if previous is None:
            dt = .005
            integrated = reference
        else:
            dt = (time - previous) * 1e-6
            integrated += math.degrees((rate + last_rate) * .5 * dt)
        previous, last_rate = time, rate
        replay.append(f"{dt} {axial} {vertical} {g} {rate}\n")
        references.append((time, reference, integrated, math.degrees(rate), g))

    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "filter"
        subprocess.run(["c++", "-std=c++11", "-O2", "-x", "c++", "-", "-I", str(SKETCH),
                        "-o", str(exe)], input=FILTER_REPLAY, text=True, check=True)
        result = subprocess.run([str(exe)], input="".join(replay), text=True,
                                capture_output=True, check=True)
    rows = [(*row, *map(float, estimate.split()))
            for row, estimate in zip(references, result.stdout.splitlines(), strict=True)]
    with (folder / "filter-replay.csv").open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(("time_us", "accel_pitch_deg", "gyro_pitch_deg", "gyro_rate_dps", "accel_g",
                         "fused_pitch_deg", "fused_rate_dps"))
        writer.writerows(rows)

    # Check all three held angles against gravity. Allow noise and lag during the hand motion.
    for label, low, high in (("upright", -3, 3), ("forward", 7, 30), ("backward", -30, -7)):
        still = [row for row in rows if low <= row[1] <= high and abs(row[3]) < 2 and .93 < row[4] < 1.07]
        agreements = [row for row in still if abs(row[1] - row[2]) < 5 and abs(row[1] - row[5]) < 3]
        if len(agreements) < 100:
            raise ValueError(f"Filter check failed at {label}. See filter-replay.csv and repeat the tilt holds.")
    print("Verified the recorded forward, backward and upright holds against gravity and gyro integration.")


def wheel_test(remote, port, folder, side, phase):
    path = folder / f"wheel-{side}-{phase}.jsonl"
    cmd = [remote, "connect", port, "resume", "exec",
           PREPARE_BOARD + f"\nBENCH_SIDE={side!r}\nBENCH_PHASE={phase!r}",
           "run", str(BENCH / "Stepper Signals" / "check_powered_motor.py")]
    with path.open("x") as output:
        subprocess.run(cmd, stdout=output, check=True)
    return [json.loads(line) for line in path.read_text().splitlines() if line.startswith("{")]


def measure_wheels(remote, port, folder):
    prepared = wheel_test(remote, port, folder, "left", "prepare")
    if not prepared or not prepared[-1].get("motor_disabled"):
        raise ValueError("Nano did not report the driver-disabled state")
    directions = []
    try:
        input("Secure the chassis with both wheels clear. Verify DIS high and turn on the motor battery. Press Enter when ready. ")
        for side in ("left", "right"):
            input(f"Watch the {side} top tread. It will jog at DIR 0 first, then DIR 1. Press Enter to start. ")
            results = wheel_test(remote, port, folder, side, "quarter_turn")
            completed = [row["label"] for row in results if row["event"] == "completed"]
            if completed != ["quarter_dir_0", "quarter_dir_1"] or results[-1].get("dis_gpio_level") != 1:
                raise ValueError(f"The {side} wheel cycle did not finish disabled")
            level = input("Which DIR made the top tread move toward the front? Enter 0 or 1, or Enter alone to stop. ").strip()
            if level not in ("0", "1"):
                raise ValueError("No verified forward direction was recorded")
            directions.append(int(level))
    finally:
        print("Switch off the motor battery.", flush=True)
    input("Press Enter once the motor battery is off. ")
    return directions


def render_config(config):
    def scalar(x):
        return f"{x:.9e}f"

    def vector(v):
        return "{" + ", ".join(map(scalar, v)) + "}"

    left, right = config["forward_dir"]
    trim = f"{scalar(config['trim_deg'])} * kRad" if "trim_deg" in config else "kProfiles[1].trim"
    return f'''// Generated by 03 - Bench Tests/Commissioning/commission.py after bench measurements.
#pragma once
#include "control.h"

namespace balancebot {{
constexpr bool kRobotCommissioned = true;
constexpr char kRobotConfigId[] = "{config['id']}";
constexpr char kRobotMount[] = "mid";
constexpr bool kRobotUsePd = {str(config.get("controller") == "PD").lower()};
constexpr float kRobotTrim = {trim};
constexpr Vec kRobotUp{vector(config['up'])};
constexpr Vec kRobotForward{vector(config['forward'])};
constexpr Vec kRobotGyroBias{vector(config['gyro_bias_rad_s'])}; // rad/s in sensor axes
constexpr Vec kRobotFlat{vector(config['flat'])};     // unit gravity vector in sensor axes
constexpr int kRobotForwardDir[2] = {{{left}, {right}}}; // left, right
constexpr float kRobotAccelTau = {scalar(config['accel_tau_s'])};
constexpr float kRobotRateHz = {scalar(config['rate_hz'])};
}}
'''


def write_robot_config(config):
    destination = SKETCH / "robot_config.h"
    with tempfile.TemporaryDirectory(dir=SKETCH.parent) as temp:
        updated = Path(temp) / destination.name
        updated.write_text(render_config(config))
        updated.replace(destination)
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="Nano USB port if more than one is connected")
    parser.add_argument("--accel-tau", type=float, default=1.5, help="Accelerometer correction time in seconds")
    parser.add_argument("--rate-hz", type=float, default=13., help="Pitch rate low-pass cutoff in Hz")
    parser.add_argument("--controller", choices=("LQR", "PD"), help="Firmware feedback mode")
    parser.add_argument("--export-config", type=Path, metavar="MEASUREMENTS_JSON",
                        help="Regenerate the firmware config from an accepted record without USB")
    parser.add_argument("--trim-deg", type=float, help="Measured balance pitch in degrees relative to upright")
    args = parser.parse_args()
    if args.trim_deg is not None and not abs(args.trim_deg) < 45:
        parser.error("Measured balance pitch must be between -45 and 45 degrees")
    if args.export_config:
        if args.trim_deg is not None:
            parser.error("Set measured trim in the accepted record before exporting it")
        config = json.loads(args.export_config.read_text())
        if args.controller:
            config["controller"] = args.controller
        print(f"Updated {write_robot_config(config)}. Rebuild to use it.")
        return

    ports = glob.glob("/dev/cu.usbmodem*")
    port = args.port or (ports[0] if len(ports) == 1 else None)
    remote = shutil.which("mpremote")
    if not port or not remote or not shutil.which("c++"):
        parser.error("Connect one MicroPython Nano (or set --port) and use an environment with mpremote and c++")
    if not .025 <= args.accel_tau <= 5 or not 4 <= args.rate_hz <= 100:
        parser.error("Use an accelerometer time of 0.025–5 s and a rate cutoff of 4–100 Hz")

    run_id = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H%M%S%fZ")
    folder = HERE / run_id
    try:
        input("Connect USB and leave the motor battery off. Press Enter to start the IMU checks. ")
        folder.mkdir()
        config = dict(id=run_id, mount="mid", controller=args.controller or "LQR", accel_tau_s=args.accel_tau, rate_hz=args.rate_hz,
                      **measure_mount(port, folder))
        if args.trim_deg is not None:
            config["trim_deg"] = args.trim_deg
        input("Hold upright. During the next capture, tilt slowly forward, then backward, then return upright. "
              "Hold each pose for about two seconds. Press Enter to start. ")
        motion = folder / "filter-motion.csv"
        capture(BENCH / "IMU" / "capture_mpu6050.py", motion, port, duration_us=15_000_000)
        _, events = read_capture(motion)
        replay_filter(events, config, folder)
        config["forward_dir"] = measure_wheels(remote, port, folder)
        (folder / "measurements.json").write_text(json.dumps(config, indent=2) + "\n")
        destination = write_robot_config(config)
        print(f"Saved commissioning record {folder}\nUpdated {destination}. Rebuild to use it.")
    except (ValueError, KeyError, StopIteration, OSError, subprocess.CalledProcessError, EOFError, KeyboardInterrupt) as err:
        parser.exit(1, f"Commissioning stopped before publishing a new configuration. {err}\n"
                    f"Any partial measurements are in {folder}\n")


if __name__ == "__main__":
    main()
