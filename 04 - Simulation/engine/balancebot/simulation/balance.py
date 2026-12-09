"""Deterministic headless scenario runner and reusable simulated traces."""
from dataclasses import dataclass, replace
from itertools import count
from math import degrees, radians, sin, cos
from time import perf_counter

import numpy as np

from ..actuators.drive import Drive, MotorSample
from ..config import FALL_DEG, IMU_STALE_S, Config, geometry, nominal_controller_config, plant
from ..controllers.feedback import Controller
from ..controllers.linear_design import trim_lag
from ..dynamics.planar import Motion, contact, energy, integrate
from ..numerics import clamp
from ..sensors.estimator import Estimator
from ..sensors.imu import IMU
from .recovery_metrics import evaluate_recovery, physical_pitch


class Reference:
    def __init__(self, c):
        self.x, self.v, self.a = c.x0, 0., 0.
        self.c = c

    def update(self, time, dt=None, override=None):
        c = self.c
        dt = c.control_period if dt is None else dt
        if c.waveform == "ramp":
            target = c.speed if .5 <= time < c.duration*.6 else 0.
        elif c.waveform == "reverse":
            target = c.speed if .5 <= time < c.duration*.42 else -c.speed if c.duration*.42 <= time < c.duration*.79 else 0.
        else:
            target = c.speed
        if override is not None:
            target = override
        error = target-self.v
        desired_a = clamp(5.*error, -c.ramp, c.ramp)
        self.a += clamp(desired_a-self.a, -c.ramp_jerk*dt, c.ramp_jerk*dt)
        old_v = self.v
        self.v += self.a*dt
        self.x += .5*(old_v+self.v)*dt


@dataclass(slots=True)
class Result:
    config: Config
    trace: dict
    metrics: dict
    elapsed: float


def run(c=None, *, drive_reference=None):
    """Run the same sampled engine to completion (CLI, tests, batch validation)."""
    stream = run_steps(c, drive_reference=drive_reference)
    while True:
        try:
            next(stream)
        except StopIteration as finished:
            return finished.value


def run_steps(c=None, *, live=None, drive_reference=None):
    """Yield each control-rate record; return the usual Result at termination.

    With live controls, stream indefinitely until failure and retain no trace.
    The finite scenario path returns its full qualification record.
    """
    started = perf_counter()
    c = (Config() if c is None else c).checked()
    # Angle-only mode never accepts a drive reference; retain initial physical velocity.
    if c.controller == "PD":
        c = replace(c, speed=0., waveform="hold")
    p = plant(c)
    shape = geometry()["positions"][c.battery]
    hull = tuple(tuple(point) for point in shape["contact_hull_m"])
    initial = radians(c.tilt_deg) + p.trim
    initial_rate = radians(c.rate_deg_s)
    state = Motion(c.x0, c.v0, initial, initial_rate, 0., c.v0/p.radius, 0., c.v0/p.radius)
    imu = IMU(c, p)
    drive = Drive(c, state, trim_lag(c, p))
    control_config = nominal_controller_config(c)
    model = plant(control_config)
    estimator = Estimator(control_config, model, imu.stationary_calibration(), initial_lag=trim_lag(control_config, model))
    reference = Reference(c) if drive_reference is None else drive_reference
    controller = Controller(control_config, model)
    samples = MotorSample(0., 0., 0., 0., 0., 0., 0., 0), MotorSample(0., 0., 0., 0., 0., 0., 0., 0)
    ground = contact(p, state, 0., 0., 0., c.push_height, c.mu_static, c.mu_kinetic, c.crr,
                     c.contact == "Forced rolling")
    imu.capture(0., state, 0., 0., drive.speed, initial=True)
    rows = []
    cause = ""
    phase_injected = False
    slips = infeasible = 0
    missed = 0
    faults = []
    endpoint = round(c.duration/c.dt) if live is None else None
    stride = round(c.control_period/c.dt)
    push = 0.
    last_control_time = 0.
    for index in count():
        time = index*c.dt
        if index:
            imu.capture(time, state, ground.dv, ground.dq, drive.speed)
        if index % stride == 0 or index == endpoint:
            counts = drive.channels[0].count, drive.channels[1].count
            previous_mode = controller.config.controller
            if live is not None:
                controller = live.select(controller, model, estimator)
            estimate = estimator.update(imu.deliver(time), time, .5*sum(counts)*drive.step, drive.speed, drive.accel)
            if drive_reference is not None:
                reference.update(time, estimate.x, estimate.theta-model.trim)
            elif index:
                reference.update(time, time-last_control_time)
            if controller.config.controller == "LQR" and previous_mode != "LQR":
                reference.x, reference.v, reference.a = estimate.x, 0., 0.
            last_control_time = time
            left, right = samples
            previous = drive.accel
            action = controller.update(estimate, (reference.x, reference.v), previous, drive.speed, drive.bus,
                                       ref_accel=reference.a)
            if estimate.age >= IMU_STALE_S:
                cause = "sensor timeout"
            if abs(estimate.theta - model.trim) >= radians(FALL_DEG):
                cause = cause or "fall"
            if drive.tripped:
                cause = cause or "battery protection cutoff"
            if action.status.startswith("LQR fallback") and "solver fallback" not in faults:
                faults.append("solver fallback")
            if estimate.stale and "stale IMU" not in faults:
                faults.append("stale IMU")
            if index != endpoint and (live is None or not cause):
                drive.command(action.accel, c.control_period, c.accel_limit, jerk_limit=controller.jerk_limit)
            if live is not None:
                yield live.sample(time, state, p.radius, estimate, reference.x, p, drive, cause=cause,
                                  slip=ground.slipping, torque=left.torque + right.torque)
                if cause:
                    return
            else:
                missed += action.solve_ms > c.control_period*1000.
                raw = imu.last.counts
                rows.append(dict(
                    t=time, x=state.x, velocity=state.v, pitch=degrees(state.theta), pitch_rate=degrees(state.q), pitch_gravity=degrees(state.theta-p.slope),
                    x_est=estimate.x, v_est=estimate.v, pitch_est=degrees(estimate.theta+p.slope-model.slope), rate_est=degrees(estimate.q),
                    x_ref=reference.x, v_ref=reference.v, pitch_ref=degrees(model.trim+p.slope-model.slope), a_ref=reference.a, shaft_est=estimate.shaft_speed,
                    pitch_physical_ref=float(physical_pitch(p,c,reference.v,reference.a)),
                    pulse_measured_speed=estimator.pulse_speed, odometry_error=estimate.x-state.x,
                    pitch_target=degrees(model.trim+p.slope-model.slope+action.pitch_offset),
                    learned_trim_deg=degrees(action.learned_trim), scheduled_jerk_limit=controller.jerk_limit,
                    lag_est=degrees(estimate.lag), innovation=degrees(estimate.innovation), imu_age_ms=1000*estimate.age,
                    imu_stale=float(estimate.stale), imu_dropouts=imu.lost,
                    **{name: value for name, value in zip(("gx", "gy", "gz", "ax", "ay", "az"), raw)},
                    **{name: value for name, value in zip(("ax_filtered", "ay_filtered", "az_filtered"), estimator.filtered_accel)},
                    x_ddot=ground.dv, q_ddot=ground.dq, push=push, torque=left.torque+right.torque,
                    torque_limit=left.ceiling+right.ceiling, torque_request=left.requested+right.requested,
                    torque_margin=left.ceiling+right.ceiling-abs(left.torque+right.torque), voltage=drive.bus,
                    current=drive.bus_current, power=drive.bus*drive.bus_current, energy=drive.energy,
                    mechanical_energy=energy(p, state), soc=drive.soc,
                    normal_left=ground.normal/2, normal_right=ground.normal/2, rolling_force=ground.roll,
                    slip=float(ground.slipping), traction_feasible=float(ground.feasible),
                    shaft_command_speed=drive.speed, shaft_accel=drive.accel, command=action.accel,
                    pulse_frequency=drive.speed/drive.step, pulse_accel=drive.accel/drive.step,
                    saturating=float(abs(action.accel) >= controller.bound(drive.speed, drive.bus)-.01),
                    solver_ms=action.solve_ms, iterations=action.iterations, solver_slack=degrees(action.slack),
                    solver_residual=action.residual, solver_status=action.status,
                    **side_columns("l", state.left, state.wl, state, counts[0], drive, p, left, ground.fl),
                    **side_columns("r", state.right, state.wr, state, counts[1], drive, p, right, ground.fr),
                ))
                yield rows[-1]
            if cause:
                break
        if index == endpoint:
            break
        if c.phase_fault_deg and not phase_injected and time >= c.push_time:
            drive.fault_offsets[0] += radians(c.phase_fault_deg)
            phase_injected = True
        push = (c.push_n if c.push_time <= time < c.push_time+c.push_duration else 0.) if live is None else live.force(time)
        samples = drive.advance(state, c.dt, time)
        state, ground = integrate(p, state, tuple(sample.torque for sample in samples), push, c, c.dt)
        slips += ground.slipping
        infeasible += not ground.feasible
        if slips and "traction loss" not in faults:
            faults.append("traction loss")
        if sum(drive.losses) and "stepper phase loss" not in faults:
            faults.append("stepper phase loss")
        # Evaluate first impact at physics rate. A floor-normal support reaction
        # of zero indicates lift-off, outside this planar contact model.
        if abs(state.x) >= c.travel_limit:
            cause = "travel limit"
        elif ground.normal == 0.:
            cause = "wheel lift-off"
        elif abs(state.theta) > .23:
            st, ct = sin(state.theta), cos(state.theta)
            if min(p.radius-x*st+z*ct for x, z in hull) <= 0.:
                cause = "P5 frame impact"
        if cause:
            endpoint = index+1
    trace = {key: np.array([row[key] for row in rows]) for key in rows[0]}
    runtime = perf_counter()-started
    return Result(c, trace, metrics(trace, cause, faults, slips, infeasible, missed, c), runtime)


def side_columns(side, absolute, rate, state, count, drive, p, motor, force):
    index = side == "r"
    wheel_speed = p.radius*rate
    return {f"{side}_{name}": value for name, value in dict(
        absolute=degrees(absolute), shaft=degrees(absolute-state.theta),
        shaft_command=degrees(drive.offset[index]+count*drive.step), lag=degrees(drive.offset[index]+drive.fault_offsets[index]+count*drive.step-(absolute-state.theta)),
        phase_loss=drive.losses[index], shaft_speed=rate-state.q, wheel_speed=rate, steps=count,
        rpm=(rate-state.q)*30/np.pi, force=force, torque=motor.torque, torque_available=motor.ceiling,
        current_a=motor.ia, current_b=motor.ib,
        slip_ratio=(wheel_speed-state.v)/max(.06, abs(wheel_speed), abs(state.v)),
    ).items()}


def metrics(t, cause, faults, slips, infeasible, missed, c):
    lean = t["pitch"]-t["pitch_ref"]
    error = t["x"]-t["x_ref"]
    velocity_error = t["velocity"]-t["v_ref"]
    rms = lambda values: float(np.sqrt(np.mean(values**2)))
    solve = t["solver_ms"][t["solver_ms"] > 0.]
    loss = int(t["l_phase_loss"][-1]+t["r_phase_loss"][-1])
    peak_jerk = float(np.max(np.abs(np.diff(t["shaft_accel"])), initial=0.)/c.control_period)
    return {
        "survived": not cause, "failure": cause or None, "events": faults,
        **evaluate_recovery(t, cause, c),
        "hardware_clean": bool(not cause and not loss and not slips and not infeasible),
        "max_lean_deg": float(max(abs(lean))),
        "drift_m": float(error[-1]), "pitch_error_rms_deg": rms(lean),
        "position_rmse_m": rms(error), "velocity_rmse_m_s": rms(velocity_error),
        "pitch_estimate_rmse_deg": rms(t["pitch"]-t["pitch_est"]),
        "odometry_rmse_m": rms(t["x_est"]-t["x"]),
        "odometry_final_error_m": float(t["x_est"][-1]-t["x"][-1]),
        "velocity_estimate_rmse_m_s": rms(t["v_est"]-t["velocity"]),
        "effort_peak_rad_s2": float(max(abs(t["shaft_accel"]))), "effort_rms_rad_s2": rms(t["shaft_accel"]),
        "shaft_speed_peak_rad_s": float(max(abs(t["shaft_command_speed"]))), "shaft_jerk_peak_rad_s3": peak_jerk,
        "shaft_jerk_limit_exceeded": peak_jerk > c.jerk_limit+1e-6,
        "voltage_min_v": float(min(t["voltage"])), "voltage_peak_v": float(max(t["voltage"])),
        "current_peak_a": float(max(abs(t["current"]))), "minimum_torque_margin_nm": float(min(t["torque_margin"][1:], default=0.)),
        "phase_loss_events": loss, "slip_duration_s": slips*c.dt, "traction_exceeded_s": infeasible*c.dt,
        "peak_slip_ratio": float(max(max(abs(t["l_slip_ratio"])), max(abs(t["r_slip_ratio"])))),
        "energy_j": float(t["energy"][-1]), "deadline_misses": int(missed),
        "solver_fallbacks": sum(str(status).startswith("LQR fallback") for status in t["solver_status"]),
        "solve_ms_p50_p95_p99_max": np.quantile(solve, [.5, .95, .99, 1.]).tolist() if len(solve) else None,
        "simulated_s": float(t["t"][-1]),
    }
