"""Shared scenario interface for the command line and the browser worker."""
import argparse
from dataclasses import replace
import json
from math import degrees, isfinite
from pathlib import Path

import numpy as np

from .config import Config, plant
from .simulation.balance import run
from .simulation.self_right import Impulse, trial


SCENARIOS = ("tilt", "push", "startup", "floor")
STARTUP_WAIT = .65
TRACE_FIELDS = (
    "t", "x", "x_est", "x_ref", "pitch", "pitch_est", "pitch_rate", "pitch_physical_ref",
    "velocity", "l_absolute", "r_absolute", "voltage", "current", "torque", "pulse_frequency",
    "slip",
)


def supported_launch(c, side, floor_grip):
    # The timing screen found a clean capture at high grip, low mount and
    # front rest. Other mounts and floors run the same candidate for comparison.
    c = replace(c, speed_limit=43., mu_static=floor_grip, mu_kinetic=.81*floor_grip)
    kick = Impulse(((.30, -43.), (.40, 43.)), 260.)
    return trial(c, side, kick, frame_mu=.20, dt=.0005, duration=6.,
                 estimated=True, capture_deg=43., capture_brake=1., wait=STARTUP_WAIT,
                 approach_only=True, record=True)


def simulate(controller="LQR", scenario="tilt", battery="mid", amount=5., extra_mass_g=22.,
             voltage=11., *, seed=20261201, actuator="Two-phase", floor_grip=.8):
    if scenario not in SCENARIOS:
        raise ValueError("Unknown scenario")
    maximum = 8 if scenario in ("tilt", "startup") else 6
    if not isfinite(amount) or abs(amount) > maximum:
        raise ValueError("Scenario amplitude is outside the workbench range")
    if scenario == "floor" and amount not in (-1, 1):
        raise ValueError("Choose the front or rear resting side")
    c = Config(controller=controller, battery=battery, extra_mass_g=extra_mass_g, voltage=voltage,
               actuator=actuator, seed=seed, dt=.00025, duration=6.).checked()
    if scenario == "floor":
        if not .6 <= floor_grip <= 1.4:
            raise ValueError("Floor static friction must be between 0.6 and 1.4")
        result = supported_launch(c, 1 if amount > 0 else -1, floor_grip)
        data = np.asarray(result.pop("trace"))
        fields = ("t", "x", "z", "pitch", "pitch_rate", "velocity", "wheel_rad", "shaft_speed",
                  "normal", "frame_normal", "voltage", "current", "torque", "phase_losses", "active",
                  "x_est", "pitch_est", "x_ref")
        trace = dict(zip(fields, data.T))
        trace["l_absolute"] = trace["r_absolute"] = np.degrees(trace["wheel_rad"])
        trace["pulse_frequency"] = trace["shaft_speed"] * 1600/(2*np.pi)
        trace["pitch_physical_ref"] = np.full(len(data), degrees(plant(c).trim))
        metrics = {
            **result,
            "objective_recovered": result["outcome"] == "settled",
            "recovery_status": result["outcome"],
            "drift_m": float(trace["x"][-1] - trace["x_ref"][-1]),
            "phase_loss_events": result["phase_losses"],
            "voltage_min_v": result["min_voltage_v"],
            "settle_s": result["end_s"] if result["outcome"] == "settled" else None,
        }
    else:
        c = replace(c, tilt_deg=amount if scenario != "push" else 0.,
                    push_n=amount if scenario == "push" else 0.)
        result = run(c)
        trace = {key: result.trace[key] for key in TRACE_FIELDS}
        trace["z"] = np.full(len(trace["t"]), c.radius)
        trace["active"] = np.ones_like(trace["t"])
        metrics = result.metrics
        if scenario == "startup":
            # External restraint holds the specified small tilt while stationary
            # calibration and an arming check complete. The solver starts at release.
            prefix_t = np.arange(0, STARTUP_WAIT, c.control_period)
            length = len(prefix_t)
            for key, values in trace.items():
                initial = 0. if key == "active" else values[0]
                trace[key] = np.r_[np.full(length, initial), values]
            trace["t"] = np.r_[prefix_t, result.trace["t"]+STARTUP_WAIT]
            metrics["handoff_s"] = STARTUP_WAIT
            if metrics["settle_s"] is not None:
                metrics["settle_s"] += STARTUP_WAIT
    p = plant(c)
    if not all(np.all(np.isfinite(values)) for values in trace.values()):
        raise RuntimeError("Nonfinite simulation output")
    return {"controller": controller, "scenario": scenario, "battery": battery,
            "actuator": actuator, "amount": amount, "seed": seed, "extra_mass_g": extra_mass_g,
            "nominal_supply_v": voltage, "mass_kg": p.mass, "radius_m": p.radius,
            "trim_deg": degrees(p.trim), "metrics": metrics,
            "trace": {key: values.round(7).tolist() for key, values in trace.items()}}


def browser_run(options):
    return json.dumps(simulate(**json.loads(options)), allow_nan=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller", choices=("PD", "LQR"), default="LQR")
    parser.add_argument("--scenario", choices=SCENARIOS, default="tilt")
    parser.add_argument("--battery", choices=("low", "mid", "high"), default="mid")
    parser.add_argument("--amount", type=float, default=5.)
    parser.add_argument("--extra-mass-g", type=float, default=22.)
    parser.add_argument("--voltage", type=float, default=11.)
    parser.add_argument("--floor-grip", type=float, default=.8)
    parser.add_argument("--out", type=Path)
    args = vars(parser.parse_args())
    output = args.pop("out")
    result = simulate(**args)
    if output:
        output.write_text(json.dumps(result, allow_nan=False)+"\n")
    print(json.dumps(result["metrics"], indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
