"""Exercise the production lift gate and simulate the broadened capture envelope."""

from itertools import product
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "04 - Simulation" / "engine"))

from balancebot.config import Config
from balancebot.simulation.balance import run

HARNESS = r'''
#include <cassert>
#include "lift_start.h"
using namespace balancebot;

int main() {
    const auto rear = -82.f * kRad;
    const auto front = 87.f * kRad;
    assert(LiftStart::flatPose(rear, rear, 1.055f, 0, 0));
    assert(LiftStart::flatPose(front, rear, 1.055f, 0, 0));
    assert(!LiftStart::flatPose(rear, rear, 1, 0, .5f));
    assert(!LiftStart::flatPose(120.f * kRad, rear, 1, 0, 0));
    assert(LiftStart::uprightPose(2.9f * kRad, .5f * kRad, 1.095f, 39.f * kRad, 0));
    assert(!LiftStart::uprightPose(0, 0, 1, 60.f * kRad, 0));
    assert(!LiftStart::uprightPose(0, 4.f * kRad, 1, 0, 0));

    LiftStart lift;
    assert(!lift.update(0, true, true, false, true));
    assert(!lift.update(500000, true, true, true, false));
    assert(!lift.update(1495000, true, true, true, false));
    assert(lift.stage == LiftStart::waitFlat);
    assert(!lift.update(1500000, true, true, true, false));
    assert(lift.stage == LiftStart::readyToLift);

    // A quick lift and a clipped sample must not require returning to the floor.
    assert(!lift.update(1560000, true, true, false, false));
    assert(!lift.update(1570000, true, false, false, false));
    assert(lift.stage == LiftStart::lifting);
    assert(!lift.update(1700000, true, true, false, true));
    assert(!lift.update(1730000, true, false, false, true));
    assert(!lift.update(1735000, true, true, false, true));
    assert(!lift.update(1780000, true, true, false, true));
    assert(lift.update(1785000, true, true, false, true));

    // stop() resets the gesture after every balance session, regardless of transport.
    lift = {};
    assert(!lift.update(1900000, true, true, false, true));
    assert(!lift.update(2000000, true, true, true, false));
    assert(!lift.update(3000000, true, true, true, false));
    assert(!lift.update(3050000, false, true, false, true)); // Active bench or STEP interlock.
    assert(lift.stage == LiftStart::waitFlat);
    assert(!lift.update(3100000, true, true, false, true));

    // Returning to either side before engagement starts a new ground hold.
    assert(!lift.update(3200000, true, true, true, false));
    assert(!lift.update(4200000, true, true, true, false));
    assert(!lift.update(4300000, true, true, false, false));
    assert(!lift.update(4400000, true, true, true, false));
    assert(lift.stage == LiftStart::waitFlat);
}
'''


def main():
    with TemporaryDirectory() as directory:
        source = Path(directory) / "lift.cpp"
        source.write_text(HARNESS)
        binary = source.with_suffix("")
        subprocess.run(["c++", "-std=c++17", "-O2", "-I", ROOT / "05 - Firmware" / "MiniP5Lqr",
                        source, "-o", binary], check=True)
        subprocess.run([binary], check=True)
    print("Lift gate: both resting sides, missed samples, fast passes, interlocks and repeated lifts.")
    peak = 0.
    for pitch, rate in product((-3., 0., 3.), (-40., 0., 40.)):
        trace = run(Config(controller="LQR", battery="mid", actuator="Two-phase", tilt_deg=pitch,
                           rate_deg_s=rate, duration=3., seed=20261201)).trace
        error = trace["pitch"] - trace["pitch_physical_ref"]
        assert trace["t"][-1] >= 3., (pitch, rate)
        assert abs(error[-1]) < 1., (pitch, rate, error[-1])
        peak = max(peak, max(abs(error)))
    print(f"9/9 Mid LQR capture cases stayed upright and finished within 1° of trim. Peak error {peak:.2f}°.")


if __name__ == "__main__":
    main()
