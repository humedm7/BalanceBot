"""Compare the compiled control math to the simulator with deterministic replay."""

from dataclasses import replace
from math import radians
from pathlib import Path
import subprocess
import tempfile

import numpy as np

from export_lqr import HERE, render
from balancebot.config import BATTERIES, Config, plant
from balancebot.controllers.feedback import Controller
from balancebot.sensors.estimator import Estimate, Estimator
from balancebot.sensors.imu import ACCEL_SCALE, Sample

NATIVE = r"""
#include <iostream>
#include <iomanip>
#include "control.h"
using namespace balancebot;

int main() {
    const auto &profile = kProfiles[1];
    Estimator impact;
    // A clipped sample cannot set a new gravity reference. Once initialized,
    // a clipped frame integrates the gyro without accelerometer correction.
    impact.sample(profile, .005f, .5f, .866f, 1.f, 0.f, 1.5f, 13.f, false);
    if (impact.initialized) return 3;
    impact.sample(profile, .005f, 0.f, 1.f, 1.f, 0.f);
    impact.sample(profile, .005f, .5f, .866f, 1.f, 1.f, 1.5f, 13.f, false);
    if (fabsf(impact.theta - .0025f) > 1.e-7f) return 4;

    Estimator est;
    Drive drive;
    int b;
    char mode;
    std::cout << std::setprecision(10);
    while (std::cin >> mode >> b) {
        const auto &p = kProfiles[b];
        if (mode == 'r') {
            est = Estimator{};
            continue;
        }
        if (mode == 'e' || mode == 'p') {
            float dt, ax, ay, az, gyro, speed, accel;
            std::cin >> dt >> ax >> ay >> az >> gyro >> speed >> accel;
            est.observeCommand(speed, accel);
            est.sample(p, dt, ax, az, Vec{ax, ay, az}.norm(), gyro, 1.5f, mode == 'p' ? kPdRateHz : 13.f);
            std::cout << est.theta << ' ' << est.q << ' ' << est.lag << ' ' << est.shaft << '\n';
            continue;
        }
        float x, v, angle, rate, lag, speed, previous;
        std::cin >> x >> v >> angle >> rate >> lag >> speed >> previous;
        drive.speed = speed;
        drive.accel = previous;
        float target = drive.update(p, x, v, angle-p.trim, rate, lag, mode == 'P');
        uint16_t edges[17];
        int count = drive.plan(drive.speed / kStep, edges);
        for (int i = 0; i < std::abs(count); ++i) {
            if (edges[i] < 40 || edges[i] > 3740 || (i && edges[i]-edges[i-1] <= 4)) return 2;
        }
        std::cout << target << ' ' << drive.speed << ' ' << drive.accel << ' ' << count << '\n';
    }
}
"""


def main():
    header = HERE / "MiniP5Lqr" / "profiles.h"
    assert header.read_text() == render(), "LQR export does not match simulator"
    rng = np.random.default_rng(436)
    lines, outputs, labels = [], [], []
    for index, mount in enumerate(BATTERIES):
        for method in ("PD", "LQR"):
            c = replace(Config(), battery=mount, controller=method)
            p = plant(c)
            controller = Controller(c, p)
            estimator = Estimator(c, p, armed_bias=0.)
            lines.append(f"r {index}")
            for step in range(720):
                t = step * c.control_period
                command_speed = 6 * np.sin(t * 2.1)
                command_accel = 12.6 * np.cos(t * 2.1)
                if not step:
                    command_speed = 0
                angle = .12 * np.sin(2.8 * t)
                gyro = .336 * np.cos(t * 2.8)
                ax, ay, az = np.rint(np.array([-np.sin(angle), .02*np.sin(t), np.cos(angle)]) / ACCEL_SCALE).astype(int)
                gy = round(gyro / radians(c.gyro_scale_dps))
                sample = Sample(t, t, (0, gy, 0, ax, ay, az))
                result = estimator.update([sample], t, 0, command_speed, command_accel)
                lines.append(f"{'p' if method == 'PD' else 'e'} {index} .005 {ax * ACCEL_SCALE} {ay * ACCEL_SCALE} {az * ACCEL_SCALE} "
                             f"{gy*radians(c.gyro_scale_dps)} {command_speed} {command_accel}")
                outputs.append((result.theta, result.q, result.lag, result.shaft_speed))
                labels.append("estimator")
            for state in rng.uniform(-1, 1, size=(1400, 7)):
                x, v, theta, q, lag, speed, previous = state * [.25, .4, .24, 2., .017, 9.42, 450.]
                theta += p.trim
                if len(outputs) % 11 == 0:
                    x = v = q = speed = lag = 0.
                    theta = p.trim
                estimate = Estimate(x, v, theta, q, speed, lag, 0, 0, False)
                target = controller.update(estimate, (0, 0), previous, speed, 11).accel
                # Both controllers use the same exported command envelope.
                rate = previous + np.clip(target-previous, -140., 140.)
                next_speed = np.clip(speed + .005*rate, -3*np.pi, 3*np.pi)
                outputs.append((target, next_speed, (next_speed-speed)/.005, 0))
                labels.append(method)
                lines.append(f"{'P' if method == 'PD' else 'd'} {index} {x} {v} {theta} {q} {lag} {speed} {previous}")
    with tempfile.TemporaryDirectory() as temp:
        binary = Path(temp) / "verify"
        subprocess.run(["c++", "-std=c++11", "-O2", "-x", "c++", "-", "-I", str(header.parent),
                        "-o", str(binary)], input=NATIVE, text=True, check=True)
        result = subprocess.run([str(binary)], input="\n".join(lines), text=True,
                                capture_output=True, check=True)
    actual = np.array([[float(v) for v in line.split()] for line in result.stdout.splitlines()])
    expected = np.array(outputs)
    assert actual.shape == expected.shape
    est_rows = np.array(labels) == "estimator"
    estimator_max = np.max(np.abs(actual[est_rows] - expected[est_rows]), axis=0)
    # Angle, rate, phase-lag proxy, relative shaft speed.
    assert np.all(estimator_max < np.array([2e-6, 2e-6, 2e-6, 5e-6])), estimator_max
    control_max = np.max(np.abs(actual[~est_rows, :3] - expected[~est_rows, :3]), axis=0)
    assert np.all(control_max < np.array([1.3, .007, 1.3])), control_max
    assert np.max(np.abs(actual[~est_rows, 3])) <= 16
    print(f"{sum(est_rows)} estimator samples; max absolute errors {estimator_max}")
    print(f"{sum(~est_rows)} PD/LQR frames; max target, speed and acceleration errors {control_max}")


if __name__ == "__main__":
    main()
