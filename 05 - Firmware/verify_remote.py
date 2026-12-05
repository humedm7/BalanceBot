"""Check the production drive reference and the MINI P5 planar drive simulation."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "04 - Simulation" / "engine"))

from balancebot.config import Config
from balancebot.simulation.balance import run

HARNESS = r'''
#include <iostream>
#include "drive_reference.h"
using namespace balancebot;

int main() {
    DriveReference drive;
    DriveReference steer;
    Drive pulse[2];
    constexpr int64_t period = 5000;
    for (int i = 0; i <= 2800; ++i) {
        const auto now = i * period;
        if (i % 20 == 0) {
            if (i >= 100 && i < 1100) drive.set(1, 0, now);
            else if (i >= 1400 && i < 2300) drive.set(-1, 0, now);
            else if (i < 2300) drive.set(0, 0, now);
            if (i < 160) steer.set(0, 1, now);
        }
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
        std::cout << drive.position << ',' << drive.velocity << ',' << drive.acceleration << ',' << left << ',' << right << '\n';
    }
    steer.set(0, 1, 9000000);
    steer.update(9000000, 0, 20.f * kRad);
    if (steer.differential(0) != 0) return 4;
    steer.set(0, -1, 9005000);
    steer.update(9005000, 0, 0);
    if (steer.differential(0) <= 0) return 8;
}
'''


class RemoteReference:
    """Replay the C++ reference in the contact and motor model."""

    def __init__(self, samples):
        self.samples = samples
        self.x = self.v = self.a = 0.

    def update(self, time, dt):
        self.x, self.v, self.a = self.samples[round(time / .005)][:3]


def main():
    with TemporaryDirectory() as directory:
        source = Path(directory) / "remote.cpp"
        source.write_text(HARNESS)
        binary = source.with_suffix("")
        subprocess.run(["c++", "-std=c++17", "-O2", "-I", ROOT / "05 - Firmware" / "MiniP5Lqr",
                        source, "-o", binary], check=True)
        samples = [tuple(map(float, row)) for row in csv.reader(subprocess.check_output([binary], text=True).splitlines())]
    result = run(Config(controller="LQR", battery="mid", actuator="Two-phase",
                        tilt_deg=0., duration=14., seed=20261201),
                 drive_reference=RemoteReference(samples))
    t = result.trace
    at = lambda time: min(range(len(t["t"])), key=lambda i: abs(t["t"][i] - time))
    advance = t["x"][at(5.5)] - t["x"][at(.5)]
    retreat = t["x"][at(11.5)] - t["x"][at(7.)]
    peak_tilt = max(abs(t["pitch"] - t["pitch_physical_ref"]))
    assert len(t["t"]) == len(samples), "The model fell or stopped early"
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
    left = sum(row[3] for row in samples[:160])
    right = sum(row[4] for row in samples[:160])
    # Use the channel ordering observed on the installed robot for right yaw.
    spin_degrees = degrees((right - left) * metre_per_step / .15825)
    assert left == -right and spin_degrees > 20, (left, right, spin_degrees)
    print(f"Planar simulation: forward {advance:.3f} m, reverse {retreat:.3f} m, "
          f"peak pitch error {peak_tilt:.2f}°, final velocity {t['velocity'][-1]:.3f} m/s.")
    print(f"Differential-drive simulation: {spin_degrees:.1f}° right spin, zero axle translation. "
          "C++ steering headroom and timeout checks passed.")


if __name__ == "__main__":
    main()
