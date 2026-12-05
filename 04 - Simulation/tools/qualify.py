"""Regenerate the qualification table and independently verify the linear design."""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from itertools import product
import json
import os
from pathlib import Path
import sys

import numpy as np
from scipy.linalg import expm

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "engine"))

from balancebot.config import ASSEMBLED, Config, geometry, plant
from balancebot.controllers.feedback import lqr_design
from balancebot.controllers.linear_design import linearization, linear_motor
from balancebot.dynamics.planar import Motion, contact, energy, integrate
from balancebot.simulation.balance import run
from balancebot.simulation.self_right import Impulse, trial
from balancebot.workbench import STARTUP_WAIT


def mechanics(c, p):
    # Finite-difference the smooth no-slip plant used for design. Damping and
    # motor phase are independently assembled for a symmetric two-wheel input.
    a, b = linearization(c, p)
    stiffness, damping = linear_motor(c)
    def rhs(y):
        x, v, theta, rate, shaft, phase = y
        state = Motion(x, v, p.trim+theta, rate, 0., v/p.radius, 0., v/p.radius)
        relative = v/p.radius-rate
        torque = stiffness*phase + (damping-.003)*(shaft-relative)-.003*relative
        sol = contact(p, state, torque/2, torque/2, 0., c.push_height, 1., 1., c.crr, True)
        return np.array([v, sol.dv, rate, sol.dq, 0., shaft-relative])
    h = 1e-6
    numeric = np.column_stack([(rhs(h*e)-rhs(-h*e))/(2*h) for e in np.eye(6)])
    assert np.allclose(a, numeric, rtol=1e-6, atol=1e-6)
    z = np.zeros((7, 7))
    z[:6, :6], z[:6, 6:] = a, b
    z = expm(z*c.control_period)
    pd = z[:6, :6] + z[:6, 6:] @ np.array([[0., 0., c.pid_pitch_kp, c.pid_pitch_kd, 0., 0.]])
    pd_eig = sorted(abs(np.linalg.eigvals(pd)))
    assert np.isclose(pd_eig[-1], 1) and pd_eig[-2] < 1
    aa, bb, q, s, k = lqr_design(c.battery, c.control_period, c.q_pos, c.q_pitch,
                                 c.q_rate, c.q_speed, c.r_delta)
    closed = aa-np.outer(bb,k)
    rho = max(abs(np.linalg.eigvals(closed)))
    riccati_residual = float(np.linalg.norm(s-q-aa.T@s@closed)/np.linalg.norm(s))
    assert rho < 1 and riccati_residual < 1e-8
    # A no-input, no-loss contact run should conserve total mechanical energy
    # and maintain no-slip rolling. Positive pitch grows in open loop.
    cfg = replace(c, crr=0., contact="Forced rolling")
    state = Motion(0., 0., p.trim+.05, 0., 0., 0., 0., 0.)
    initial = energy(p, state)
    for _ in range(600):
        state, _ = integrate(p, state, (0., 0.), 0., cfg, .00025)
    relative_error = abs(energy(p, state)-initial)/abs(initial)
    assert relative_error < 1e-6 and state.theta > p.trim+.05
    assert abs(state.wl*p.radius-state.v) < 1e-10
    return {"battery": c.battery, "mass_kg": p.mass, "body_com_xz_m": [p.cx,p.cz],
            "body_axle_inertia_kg_m2": p.inertia, "jacobian_max_abs_error": float(abs(a-numeric).max()),
            "pd_largest_nontranslation_pole": float(pd_eig[-2]), "lqr_spectral_radius": float(rho),
            "lqr_riccati_relative_residual": riccati_residual, "lqr_gain_scaled": k.tolist(),
            "conservative_energy_relative_error": relative_error}


def cases():
    # Matched cases between modes, including two physics timestep studies.
    for battery, mass, scenario, sign in product(("low","mid","high"), (0,22,35),
                                                  ("tilt","push","startup"), (-1,1)):
        yield "matrix", battery, scenario, sign, float(mass), 11., .8, 1., 20261201, .00025
    rng = np.random.default_rng(364)
    for i in range(18):
        yield ("variation", ("low","mid","high")[i%3], ("startup","push","tilt")[(i//3)%3],
               -1 if i%2 else 1, float(rng.uniform(0.,35.)), float(rng.uniform(10.5,11.8)),
               float(rng.uniform(.6,.9)), float(rng.uniform(.8,1.05)), 46610+i, .00025)
    for scenario, dt in product(("tilt","push","startup"), (.0005,.00025,.000125)):
        yield "timestep", "mid", scenario, 1, 22., 11., .8, 1., 20261201, dt
    for battery, scenario, sign in product(("low","mid","high"), ("large tilt","large push"),(-1,1)):
        yield "stress", battery, scenario, sign, 35., 10.5, .6, .8, 46600, .00025


def run_case(task):
    controller, case = task
    group, battery, scenario, sign, mass, voltage, mu, torque, seed, dt = case
    parameters = dict(controller=controller, battery=battery, actuator="Two-phase", seed=seed,
                      extra_mass_g=mass, voltage=voltage, mu_static=mu, mu_kinetic=mu*.75,
                      torque_scale=torque, dt=dt, duration=6.)
    if group == "variation":
        rng = np.random.default_rng(seed)
        parameters.update(extra_z_m=float(rng.uniform(.045,.135)),
                          extra_x_m=float(rng.uniform(-.028,.02)), phase_r=float(rng.uniform(1.4,1.6)),
                          imu_mount_deg=float(rng.uniform(-.22,.22)),
                          latency=float(rng.uniform(.001,.006)), noise=float(rng.uniform(1.,2.)))
    if scenario in ("tilt","startup","large tilt"):
        parameters["tilt_deg"] = sign*{"tilt": 5., "startup": 4., "large tilt": 8.}[scenario]
    else:
        parameters["push_n"] = sign*(5. if scenario == "large push" else 2.5)
    result = run(Config(**parameters))
    m = result.metrics
    time = result.trace["t"]
    return dict(group=group, scenario=scenario, sign=sign, config=parameters,
                recovered=m["objective_recovered"], status=m["recovery_status"], failure=m["failure"],
                settle_s=None if m["settle_s"] is None else m["settle_s"]+(
                    STARTUP_WAIT if scenario == "startup" else 0.),
                peak_lean_deg=m["max_lean_deg"], final_position_error_m=m["drift_m"],
                peak_abs_position_m=float(abs(result.trace["x"]).max()),
                pitch_rmse_deg=m["pitch_error_rms_deg"], pitch_estimate_rmse_deg=m["pitch_estimate_rmse_deg"],
                voltage_min_v=m["voltage_min_v"], phase_loss_events=m["phase_loss_events"],
                slip_duration_s=m["slip_duration_s"], pulse_peak_hz=float(abs(result.trace["pulse_frequency"]).max()),
                final_pitch_rate_rms_deg_s=m["criteria"]["pitch_rate"]["final_window_peak_abs"],
                final_speed_100ms_m_s=m["criteria"]["velocity"]["final_window_peak_abs"],
                completed_s=float(time[-1]))


def floor_case(task):
    controller, battery, side, mu, kick_id = task
    c = Config(controller=controller,battery=battery,actuator="Two-phase",speed_limit=43.,
               mu_static=mu,mu_kinetic=.81*mu)
    duration, reversal, acceleration = ((.225,.29,260.),(.25,.4,300.),(.17,.34,375.),(.30,.4,260.))[kick_id]
    m = trial(c,side,Impulse(((duration,-43.),(reversal,43.)),acceleration),
              frame_mu=.20, duration=2.5, dt=.0005, estimated=True, capture_deg=43.,
              capture_brake=1., wait=STARTUP_WAIT, approach_only=True)
    return dict(controller=controller,battery=battery,side=side,mu=mu,kick_id=kick_id,
                outcome=m["outcome"], closest_deg=m["closest_deg"], handoff_s=m["handoff_s"],
                phase_loss_events=m["phase_losses"], min_voltage_v=m["min_voltage_v"])


def main():
    design = [mechanics(Config(battery=b),plant(Config(battery=b))) for b in geometry()["positions"]]
    with ProcessPoolExecutor(max_workers=min(6, os.cpu_count() or 2)) as workers:
        runs = list(workers.map(run_case, product(("PD","LQR"),cases()), chunksize=2))
        print(f"Completed {len(runs)} upright and supported-start runs", flush=True)
        floor = list(workers.map(floor_case,product(("PD","LQR"),("low","mid","high"),(-1,1),(.8,1.15,1.4),range(4)),chunksize=2))
        print(f"Completed {len(floor)} floor-start sensitivity runs", flush=True)
    (ROOT/"results"/"qualification.json").write_text(json.dumps(
        dict(calibration=ASSEMBLED["id"], linear_checks=design, runs=runs, floor=floor),indent=2,allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
