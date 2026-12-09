"""The two upright feedback laws, using only onboard estimates."""

from functools import lru_cache
from math import radians

import numpy as np

from ..actuators.motor_model import torque_curve
from ..config import COMMAND_BUS_VOLTAGE, IMU_STALE_S, live_presets
from ..numerics import clamp
from .command import ControlSample
from .linear_design import INPUT_SCALE, STATE_SCALE, design, lean_per_acceleration, trim_lag


@lru_cache
def lqr_design(battery, control_period, q_pos, q_pitch, q_rate, q_speed, r_delta):
    # Gains are based on the nominal hardware profile for the selected battery
    # position, independent of the simulated load and disturbance.
    from ..config import Config, plant

    model = Config(battery=battery, control_period=control_period, q_pos=q_pos, q_pitch=q_pitch,
                   q_rate=q_rate, q_speed=q_speed, r_delta=r_delta)
    return design(model, plant(model))


def lqr_parameters(config):
    return (config.control_period, config.q_pos, config.q_pitch, config.q_rate,
            config.q_speed, config.r_delta)


def lqr_gain(config):
    args = lqr_parameters(config)
    preset = live_presets().get("lqr", {}).get(config.battery)
    if preset and tuple(preset["parameters"]) == args:
        return np.asarray(preset["gain"])
    return lqr_design(config.battery, *args)[-1]


class Controller:
    def __init__(self, config, plant):
        self.config = config
        self.plant = plant
        self.jerk_limit = config.jerk_limit
        self.lag = trim_lag(config, plant)
        # Firmware has no bus-voltage ADC. Use its fixed nominal envelope for
        # commands while leaving voltage sag and motor torque in the plant.
        self.command_bounds = tuple(self.bound(i / 4, COMMAND_BUS_VOLTAGE)
                                    for i in range(max(52, int(config.speed_limit * 4) + 2)))
        self.gain = None
        if config.controller == "LQR":
            self.gain = lqr_gain(config)

    def bound(self, shaft_speed, available_voltage):
        c = self.config
        torque = torque_curve(shaft_speed, available_voltage, c.phase_current, c)
        static = c.torque_constant * c.phase_current * c.torque_scale
        return c.accel_limit * clamp(torque / static, .10, 1.)

    def update(self, estimate, reference, previous, applied_speed, bus, *, ref_accel=0.):
        c, p = self.config, self.plant
        index = min(abs(applied_speed) * 4, len(self.command_bounds) - 1)
        lower = min(int(index), len(self.command_bounds) - 2)
        left, right = self.command_bounds[lower:lower + 2]
        limit = left + (right - left) * (index - lower)
        if estimate.age >= IMU_STALE_S:
            return ControlSample(0., "IMU timeout")
        # When the field is already nearly stationary, hold the current step.
        # This avoids repeatedly crossing adjacent microstep positions at trim.
        # A tilted or moving robot goes straight back to normal feedback.
        theta_target = p.trim + lean_per_acceleration(p) * ref_accel
        pitch_error = estimate.theta - theta_target
        near_position = self.gain is None or (
            abs(estimate.x-reference[0]) < .012 and abs(estimate.v-reference[1]) < .04
            and abs(reference[1]) < .001
        )
        if (c.quiet_hold and near_position and abs(pitch_error) < radians(.48)
                and abs(estimate.q) < radians(8.) and abs(applied_speed) < .47):
            return ControlSample(clamp(-applied_speed/c.control_period, -limit, limit), "Hold microstep")
        if self.gain is None:
            accel = c.pid_pitch_kp * (estimate.theta - p.trim) + c.pid_pitch_kd * estimate.q
        else:
            x, v = reference
            state = np.array([estimate.x-x, estimate.v-v, pitch_error, estimate.q,
                              applied_speed-v/p.radius, estimate.lag-self.lag])
            scaled = np.r_[state/STATE_SCALE, previous/INPUT_SCALE]
            accel = previous - INPUT_SCALE * (self.gain @ scaled)
        return ControlSample(clamp(accel, -limit, limit), c.controller)
