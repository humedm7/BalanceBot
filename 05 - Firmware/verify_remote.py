"""Check the production drive reference and the MINI P5 planar drive simulation."""

from dataclasses import replace
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "04 - Simulation" / "engine"))

from balancebot.config import Config
from balancebot.simulation.balance import run

HARNESS = r'''
#include <iostream>
#include "drive_reference.h"
using namespace balancebot;

constexpr int64_t period = 5000;

void driveCommand(DriveReference &drive, int i) {
    if (i % 20 != 0) return;
    if (i >= 100 && i < 1100) drive.set(1, 0, i * period);
    else if (i >= 1400 && i < 2300) drive.set(-1, 0, i * period);
    else if (i < 2300) drive.set(0, 0, i * period);
}

int main(int argc, char **) {
    if (argc > 1) {
        DriveReference drive;
        int frame;
        float position, pitch;
        while (std::cin >> frame >> position >> pitch) {
            driveCommand(drive, frame);
            drive.update(frame * period, position, pitch);
            std::cout << drive.position << ',' << drive.velocity << ',' << drive.acceleration << std::endl;
        }
        return 0;
    }
    DriveReference drive;
    DriveReference steer;
    Drive pulse[2];
    int totalLeft = 0, totalRight = 0;
    for (int i = 0; i <= 2800; ++i) {
        const auto now = i * period;
        driveCommand(drive, i);
        if (i % 20 == 0 && i < 160) steer.set(0, 1, now);
        drive.update(now, drive.position, 0);
        steer.update(now, 0, 0);
        const auto turn = steer.differential(0);
        if (fabsf(steer.differential(kMaxSpeed - .03f)) > .031f) return 1;
        if (i == 80 && turn > -1) return 2;
        if (fabsf(drive.acceleration) > DriveReference::kLinearAcceleration + .001f) return 5;
        if (i == 500 && fabsf(drive.velocity - DriveReference::kLinearSpeed) > .001f) return 6;
        if (i == 2620 && (drive.velocity != 0 || drive.acceleration != 0)) return 7;
        if (i == 270 && turn != 0) return 3;
        uint16_t edges[17];
        const float common = i < 160 ? 0.f : drive.velocity / kRadius;
        const float differential = steer.differential(common);
        const auto left = pulse[0].plan((common + differential) / kStep, edges);
        const auto right = pulse[1].plan((common - differential) / kStep, edges);
        if (i < 160) {
            totalLeft += left;
            totalRight += right;
        }
    }
    steer.set(0, 1, 9000000);
    steer.update(9000000, 0, 20.f * kRad);
    if (steer.differential(0) != 0) return 4;
    steer.set(0, -1, 9005000);
    steer.update(9005000, 0, 0);
    if (steer.differential(0) <= 0) return 8;
    std::cout << totalLeft << ' ' << totalRight << '\n';
}
'''


class RemoteReference:
    """Run the firmware reference against the simulated axle estimate."""

    def __init__(self, process):
        self.process = process
        self.x = self.v = self.a = 0.

    def update(self, time, measured_position, pitch_error):
        self.process.stdin.write(f"{round(time / .005)} {measured_position} {pitch_error}\n")
        self.process.stdin.flush()
        self.x, self.v, self.a = map(float, self.process.stdout.readline().split(","))


def simulate(binary, config):
    with subprocess.Popen([binary, "replay"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as process:
        try:
            return run(config, drive_reference=RemoteReference(process))
        finally:
            process.stdin.close()


def main():
    with TemporaryDirectory() as directory:
        source = Path(directory) / "remote.cpp"
        source.write_text(HARNESS)
        binary = source.with_suffix("")
        subprocess.run(["c++", "-std=c++17", "-O2", "-I", ROOT / "05 - Firmware" / "MiniP5Lqr",
                        source, "-o", binary], check=True)
        left, right = map(int, subprocess.check_output([binary], text=True).split())
        base = Config(controller="LQR", battery="mid", actuator="Two-phase", duration=14., seed=20261201)
        result = simulate(binary, base)
        # Raise rolling drag and apply a short opposing force near the axle.
        rough = [simulate(binary, replace(base, crr=.09, push_n=-3., push_height=.025,
                                          push_time=3., push_duration=.08, com_x_offset=offset))
                 for offset in (0., .0025)]
    t = result.trace
    at = lambda time: min(range(len(t["t"])), key=lambda i: abs(t["t"][i] - time))
    advance = t["x"][at(5.5)] - t["x"][at(.5)]
    retreat = t["x"][at(11.5)] - t["x"][at(7.)]
    peak_tilt = max(abs(t["pitch"] - t["pitch_physical_ref"]))
    assert t["t"][-1] == base.duration, "The model fell or stopped early"
    assert advance > .35 and retreat < -.30, (advance, retreat)
    steady = [t["velocity"][i] for i, instant in enumerate(t["t"]) if 2.5 < instant < 5.4]
    assert max(steady) - min(steady) < .085, (min(steady), max(steady))
    assert peak_tilt < 12, peak_tilt
    assert abs(t["velocity"][-1]) < .035, t["velocity"][-1]
    # Interpret the emitted differential STEP counts with a no-slip axle model.
    # The pitch simulation is planar, so this checks direction and travel but
    # leaves loaded tire scrub and yaw forces for the hardware test.
    from math import degrees, tau
    metre_per_step = .045 * tau / 1600
    # Use the channel ordering observed on the installed robot for right yaw.
    spin_degrees = degrees((right - left) * metre_per_step / .15825)
    assert left == -right and spin_degrees > 20, (left, right, spin_degrees)
    for case in rough:
        trace = case.trace
        peak = max(abs(trace["pitch"] - trace["pitch_physical_ref"]))
        cruise = trace["velocity"][(trace["t"] >= 3.75) & (trace["t"] < 5.4)]
        assert trace["t"][-1] == base.duration and peak < 12., (trace["t"][-1], peak)
        assert np.median(cruise) > .08 and abs(trace["velocity"][-1]) < .04
        print(f"Higher drag and bump, CoM offset {case.config.com_x_offset*1000:g} mm: "
              f"{np.median(cruise):.3f} m/s after bump, peak pitch error {peak:.2f}°.")
    print(f"Planar simulation: forward {advance:.3f} m, reverse {retreat:.3f} m, "
          f"peak pitch error {peak_tilt:.2f}°, final velocity {t['velocity'][-1]:.3f} m/s.")
    print(f"Differential-drive simulation: {spin_degrees:.1f}° right spin, zero axle translation. "
          "C++ steering headroom and timeout checks passed.")


if __name__ == "__main__":
    main()
