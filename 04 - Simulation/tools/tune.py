"""Screen PD and LQR candidates for the assembled Mid robot."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from itertools import product
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "engine"))

from balancebot.config import ASSEMBLED, Config
from balancebot.simulation.balance import run


BASELINE = Config(q_pos=2.6, q_pitch=4., r_delta=25.)

CANDIDATES = {
    "PD": [
        {}, {"pid_pitch_kp": 330., "pid_pitch_kd": 35.},
        {"pid_pitch_kp": 450., "pid_pitch_kd": 43.},
        {"pid_pitch_kp": 480., "pid_pitch_kd": 46.},
        {"pid_pitch_kp": 500., "pid_pitch_kd": 50.},
        {"pid_pitch_kp": 400., "pid_pitch_kd": 36., "pid_rate_cutoff": 23.},
        {"pid_pitch_kp": 400., "pid_pitch_kd": 45., "pid_rate_cutoff": 23.},
        {"pid_pitch_kp": 420., "pid_pitch_kd": 40., "pid_rate_cutoff": 16.},
    ],
    "LQR": [
        {}, {"q_pos": 1.3, "r_delta": 30.},
        {"q_pos": 2., "q_pitch": 3., "r_delta": 30.},
        {"q_pos": 2., "q_pitch": 5., "q_rate": 1.5, "r_delta": 22.},
        {"q_pos": 2.6, "q_pitch": 6., "q_rate": 2., "r_delta": 27.},
        {"q_pos": 4., "q_pitch": 4., "q_rate": 1., "r_delta": 25.},
        {"q_pos": 2.6, "q_pitch": 5., "q_rate": 1.5, "r_delta": 15.},
        {"q_pos": 2.6, "q_pitch": 4., "q_rate": 1.5, "r_delta": 25., "rate_cutoff": 17.},
    ],
}
CASES = {
    "release-back": {"tilt_deg": -.48, "rate_deg_s": -2.},
    "release-forward": {"tilt_deg": .48, "rate_deg_s": 2.},
    "larger-lean-back": {"tilt_deg": -3.},
    "larger-lean-forward": {"tilt_deg": 3.},
    "light-push-back": {"push_n": -.8},
    "light-push-forward": {"push_n": .8},
    "push-back": {"push_n": -2.5, "voltage": 10.5, "mu_static": .65, "mu_kinetic": .5},
    "push-forward": {"push_n": 2.5, "voltage": 10.5, "mu_static": .65, "mu_kinetic": .5},
}


def evaluate(task):
    controller, candidate, case, actuator = task
    config = replace(BASELINE, controller=controller, actuator=actuator, duration=5.,
                     dt=.0005, **CANDIDATES[controller][candidate], **CASES[case])
    result = run(config)
    metrics = result.metrics
    return {
        "controller": controller, "candidate": candidate, "case": case, "actuator": actuator,
        "recovered": metrics["objective_recovered"], "failure": metrics["failure"],
        "settle_s": metrics["settle_s"], "drift_m": metrics["drift_m"],
        "max_lean_deg": metrics["max_lean_deg"], "phase_loss_events": metrics["phase_loss_events"],
        "peak_steps_per_s": float(abs(result.trace["pulse_frequency"]).max()),
    }


def main():
    tasks = [(controller, index, case, actuator)
             for controller, candidates in CANDIDATES.items()
             for index, case, actuator in product(range(len(candidates)), CASES, ("Reduced", "Two-phase"))]
    with ProcessPoolExecutor(max_workers=6) as pool:
        results = list(pool.map(evaluate, tasks, chunksize=2))
    (ROOT / "results" / "gain-screening.json").write_text(json.dumps({
        "calibration": ASSEMBLED["id"], "baseline": {
            key: getattr(BASELINE, key) for key in ("pid_pitch_kp", "pid_pitch_kd", "pid_rate_cutoff",
                "q_pos", "q_pitch", "q_rate", "q_speed", "r_delta", "rate_cutoff")},
        "cases": CASES, "candidates": CANDIDATES, "selected": {"PD": 0, "LQR": 2}, "runs": results,
    }, indent=2, allow_nan=False) + "\n")
    for controller, candidates in CANDIDATES.items():
        for index, candidate in enumerate(candidates):
            rows = [r for r in results if r["controller"] == controller and r["candidate"] == index]
            print(controller, index, sum(r["recovered"] for r in rows), "/", len(rows),
                  "max travel at end", round(max(abs(r["drift_m"]) for r in rows), 3),
                  "phase losses", sum(r["phase_loss_events"] for r in rows), candidate)


if __name__ == "__main__":
    main()
