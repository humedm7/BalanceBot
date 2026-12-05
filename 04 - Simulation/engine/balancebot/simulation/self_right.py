"""Supported-start maneuvers and the transition to upright feedback."""

from collections import deque
from dataclasses import dataclass, replace
from itertools import count
from math import degrees, hypot, radians, sqrt

import numpy as np

from ..actuators.drive import Drive
from ..config import nominal_controller_config, plant
from ..controllers.feedback import Controller
from ..controllers.linear_design import trim_lag
from ..dynamics.frame_contact import clearance, hull_for, resting_pitch, rotate, step
from ..dynamics.planar import Motion
from ..numerics import clamp
from ..sensors.estimator import Estimate, Estimator
from ..sensors.imu import IMU
from .recovery_metrics import LIMITS


@dataclass(frozen=True)
class Maneuver:
    speed: float
    hold: float
    reverse: float = 0.
    brake: float = 0.


@dataclass(frozen=True)
class Impulse:
    """Stages of (duration in seconds, shaft-speed target in rad/s)."""

    stages: tuple[tuple[float, float], ...]
    accel_limit: float

    def acceleration(self, elapsed, side, drive):
        c, dt = drive.config, drive.config.control_period
        speed = drive.speed
        target = 0.
        for duration, stage_speed in self.stages:
            if 0. <= elapsed < duration:
                target = side*stage_speed
                break
            elapsed -= duration
        request = (target-speed)/dt
        limit = min(self.accel_limit, c.accel_limit)
        # Leave enough speed headroom to slew the acceleration back to zero.
        # This avoids an acceleration discontinuity at the common speed clamp.
        def braking_limit(remaining_speed):
            jdt = c.jerk_limit*dt
            return min(limit, sqrt(jdt*jdt+2.*c.jerk_limit*max(0., remaining_speed))-jdt)

        return clamp(request, -braking_limit(c.speed_limit+speed), braking_limit(c.speed_limit-speed))


def trial(*args, **kwargs):
    stream = trial_steps(*args, **kwargs)
    while True:
        try:
            next(stream)
        except StopIteration as finished:
            return finished.value


def trial_steps(config, side, maneuver, *, frame_mu=.35, dt=.001, duration=2.8, record=False, wait=.4,
          capture_deg=19., approach_only=False, capture_brake=0., estimated=False,
          balance_policy=None, on_settled=None, estimator_config=None, live=None):
    if (balance_policy is not None or on_settled is not None) and not estimated:
        raise ValueError("Learned capture and the settled transfer require estimated feedback.")
    c = replace(config, dt=dt).checked()
    p = plant(c)
    hull = hull_for(c.battery)
    theta = resting_pitch(c, side)
    position = np.array([0., clearance(c, theta), theta, 0.])
    v = np.zeros(4)
    drive = Drive(c, Motion(0., 0., theta, 0., 0., 0., 0., 0.))
    nominal = nominal_controller_config(c) if estimator_config is None else estimator_config
    model = plant(nominal)
    controller = Controller(nominal, model)
    if estimated:
        imu = IMU(c, p)
        estimator = Estimator(nominal, model, imu.stationary_calibration())
        acceleration = np.zeros(4)
    lag0 = trim_lag(nominal, model)
    trim = model.trim
    stride = round(c.control_period/dt)
    handoff = None
    handoff_pitch = handoff_rate = handoff_speed = None
    handoff_estimate_pitch = None
    reference = 0.
    reference_offset = 0.
    reference_speed = 0.
    best = abs(theta-p.trim)
    at_best_rate = 0.
    normal = frame = depth = max_depth = 0.
    clearance_error = frame_clearance = 0.
    first_tire = None
    max_torque = peak_current = peak_jerk = 0.
    peak_toward_rate = 0.
    min_voltage = drive.bus
    settled = 0.
    rate_window = deque()
    rate_squared = 0.
    rows = []
    outcome = "no capture"
    torque = 0.
    for index in count() if live is not None else range(round(duration/dt)+1):
        t = index*dt
        x, z, theta, wheel = position
        dx, dz, q, w = v
        state = Motion(x, dx, theta, q, wheel, w, wheel, w)
        if estimated:
            imu.capture(t, state, acceleration[0], acceleration[2], drive.speed, initial=index == 0,
                        dz_accel=acceleration[1])
        error = abs(theta-p.trim)
        if live is None:
            if error < best:
                best, at_best_rate = error, q
            peak_toward_rate = max(peak_toward_rate, -side*q)
            if normal > 1. and first_tire is None:
                first_tire = t
        if index % stride == 0:
            previous_mode = controller.config.controller
            if live is not None:
                controller = live.select(controller, model, estimator)
            if estimated:
                shaft_angle = .5*sum(channel.count for channel in drive.channels)*drive.step
                estimate = estimator.update(imu.deliver(t), t, shaft_angle, drive.speed, drive.accel)
                # The P5 has no frame-contact switch. Use specific force to
                # reject near free-fall, along with the IMU pitch window.
                supported = hypot(*estimator.filtered_accel) > .4
            else:
                lag = drive.offset[0]+drive.channels[0].count*drive.step-(wheel-theta)
                estimate = Estimate(x, dx, theta-p.slope+model.slope, q, drive.speed, clamp(lag, -.035, .035)+lag0, 0., 0., False)
                supported = normal > 1. and frame < 1.
            estimated_lean = estimate.theta-trim
            approaching = estimated_lean*estimate.q <= 0.
            if (t >= wait and handoff is None and abs(estimated_lean) < radians(capture_deg) and abs(estimate.q) < 7.
                    and supported and not estimate.stale
                    and (approaching or not approach_only)):
                handoff, reference = t, estimate.x
                reference_offset = x-estimate.x
                handoff_pitch, handoff_rate, handoff_speed = degrees(theta-p.trim), q, dx
                handoff_estimate_pitch = degrees(estimated_lean)
                if capture_brake:
                    reference_speed = estimate.v
            if t < wait:
                drive.armed = False
            elif not drive.tripped:
                drive.armed = True
            if handoff is not None:
                if live is not None and previous_mode != "LQR" and controller.config.controller == "LQR":
                    reference = estimate.x
                    reference_speed = 0.
                    reference_offset = x - estimate.x
                old_speed = reference_speed
                if t > handoff:
                    brake_step = capture_brake*c.control_period
                    reference_speed += clamp(-reference_speed, -brake_step, brake_step)
                    reference += .5*(old_speed+reference_speed)*c.control_period
                ref_accel = (reference_speed-old_speed)/c.control_period
                if balance_policy is None:
                    accel = controller.update(estimate, (reference, reference_speed), drive.accel, drive.speed,
                                              drive.bus, ref_accel=ref_accel).accel
                else:
                    accel = balance_policy(estimate, reference, reference_speed, ref_accel, drive)
            elif isinstance(maneuver, Impulse):
                accel = maneuver.acceleration(t-wait+1e-12, side, drive)
            else:
                elapsed = t-wait
                if elapsed < 0.:
                    target = 0.
                elif elapsed < maneuver.hold:
                    target = side*maneuver.speed
                elif elapsed < maneuver.hold+maneuver.brake:
                    target = -side*maneuver.reverse
                else:
                    target = 0.
                accel = (target-drive.speed)/c.control_period
                bound = controller.bound(drive.speed, drive.bus)
                accel = clamp(accel, -bound, bound)
            previous = drive.accel
            drive.command(accel, c.control_period, c.accel_limit, jerk_limit=controller.jerk_limit if handoff is not None else None)
            peak_jerk = max(peak_jerk, abs(drive.accel-previous)/c.control_period)
            if record:
                rows.append((t, x, z, degrees(theta), degrees(q), dx, w, drive.speed, normal, frame,
                             drive.bus, drive.bus_current, torque, sum(drive.losses), handoff is not None,
                             estimate.x, degrees(estimate.theta), reference + reference_offset))
            if live is not None:
                phase = "Calibrating" if t < wait else "Self-righting" if handoff is None else "Balancing"
                cause = "Battery protection cutoff" if drive.tripped else ""
                if abs(x) > c.travel_limit:
                    cause = "Travel limit"
                elif handoff is None and t >= duration:
                    cause = "No upright capture"
                elif handoff is not None and t-handoff > .3 and (frame > 1. or error > radians(43.)):
                    cause = "Chassis contact" if frame > 1. else "Fall"
                yield live.sample(t, state, float(z), estimate, reference, p, drive, phase=phase,
                                  cause=cause, torque=torque, slip=normal > 1. and abs(p.radius*w-dx) > .002)
                if cause:
                    return
        if live is None:
            # Same provisional stop criteria as upright validation, plus support/contact.
            rate = degrees(q)
            rate_window.append((t, rate*rate))
            rate_squared += rate*rate
            while rate_window and rate_window[0][0] < t-LIMITS['rate_window_s']-1e-10:
                rate_squared -= rate_window.popleft()[1]
            rate_rms = sqrt(max(0., rate_squared/len(rate_window)))
            inside = (handoff is not None and reference_speed == 0.
                      and error <= radians(LIMITS['pitch_deg'])
                      and rate_rms <= LIMITS['pitch_rate_rms_deg_s']
                      and abs(rate) <= LIMITS['pitch_rate_peak_deg_s']
                      and (c.controller == "PD" or (
                          abs(dx) <= LIMITS['stopped_velocity_m_s']
                          and abs(x-reference-reference_offset) <= LIMITS['position_m']))
                      and frame < 1. and normal > 1.)
            settled = settled+dt if inside else 0.
            if settled >= LIMITS['hold_s']:
                outcome = "settled"
                if on_settled is not None:
                    on_settled(t, state, drive, imu, estimator)
                break
            if drive.tripped:
                outcome = "battery protection"
                break
            if abs(x) > c.travel_limit:
                outcome = "travel limit"
                break
        left, right = drive.advance(state, dt, t)
        torque = left.torque + right.torque
        if live is None:
            max_torque = max(max_torque, abs(torque))
            min_voltage = min(min_voltage, drive.bus)
            peak_current = max(peak_current, drive.bus_current)
        push = live.force(t) if live is not None and handoff is not None else 0.
        position, next_v, normal, frame, depth = step(position, v, p, hull, torque, c, frame_mu, dt, push)
        if estimated:
            acceleration = (next_v-v)/dt
        v = next_v
        if live is None:
            max_depth = max(max_depth, depth)
            chassis_gap = position[1]+min(rotate(hull, position[2])[1])
            frame_clearance = max(frame_clearance, chassis_gap)
            clearance_error = min(clearance_error, chassis_gap, position[1]-p.radius)
    if handoff is not None and outcome == "no capture":
        outcome = "captured but unsettled"
    return dict(outcome=outcome, recovery_metric_version=2, settling_hold_s=settled, phase_current_a=c.phase_current, closest_deg=degrees(best), rate_at_closest_rad_s=at_best_rate,
                handoff_s=handoff, first_tire_s=first_tire, end_s=t, phase_losses=sum(drive.losses),
                handoff_pitch_deg=handoff_pitch, handoff_rate_rad_s=handoff_rate, handoff_speed_m_s=handoff_speed,
                handoff_estimate_pitch_deg=handoff_estimate_pitch,
                peak_torque_nm=max_torque, min_voltage_v=min_voltage, projection_m=max_depth,
                minimum_gap_m=clearance_error, peak_frame_clearance_m=frame_clearance,
                peak_current_a=peak_current, peak_jerk_rad_s3=peak_jerk,
                peak_toward_rate_rad_s=peak_toward_rate, trace=rows)
