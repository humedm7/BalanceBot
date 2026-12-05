"""Actuator-aware linearization and discrete LQR design."""

from functools import lru_cache
from math import asin, cos, sin

import numpy as np

from ..actuators.motor_model import POLE_PAIRS, torque_curve
from ..config import G
from ..dynamics.planar import levers
from ..numerics import clamp


# Positions are terrain-aligned. State: x, v, pitch from trim, pitch rate,
# commanded relative shaft speed, electrical field angle minus rotor angle.
STATE_SCALE = np.array([.08, .35, .12, 1.6, 12., .024])
INPUT_SCALE = 220.


def linear_motor(c):
    cap = torque_curve(0., c.voltage, c.phase_current, c)
    if c.actuator == "Two-phase":
        return 100*c.torque_constant*c.phase_current*c.torque_scale, .024
    return 100*cap, .07*c.lag_scale + .003


def trim_lag(c, p):
    cap = (c.torque_constant*c.phase_current*c.torque_scale if c.actuator == "Two-phase"
           else torque_curve(0., c.voltage, c.phase_current, c))
    return asin(clamp(p.trim_torque/(2*max(1e-8, cap)), -.95, .95))/POLE_PAIRS


def lean_per_acceleration(plant):
    arm_x, arm_z = levers(plant, plant.trim)
    gravity_stiffness = plant.body_mass*G*(arm_x*sin(plant.slope)+arm_z*cos(plant.slope))
    rolling_mass = plant.mass + (plant.wheel_l+plant.wheel_r)/plant.radius**2
    # Quasistatic lean needed to accelerate the chassis and wheels, neglecting rolling loss.
    return (plant.body_mass*arm_z+plant.radius*rolling_mass)/gravity_stiffness


def linearization(c, p):
    _, h = levers(p, p.trim)
    mass = np.array([[p.mass + (p.wheel_l+p.wheel_r)/p.radius**2, p.body_mass*h],
                     [p.body_mass*h, p.inertia]])
    # Use trim gravity derivative in terrain coordinates and derivative of
    # regularized rolling force around zero speed.
    rolling = c.crr*p.mass*G*cos(p.slope)/.025
    stiffness, damping = linear_motor(c)
    phase_cos = cos(POLE_PAIRS*trim_lag(c, p))
    damping_loss = .024 if c.actuator == "Two-phase" else .003
    servo_damping = (damping-damping_loss)*phase_cos
    torque = np.array([0., -(servo_damping+damping_loss)/p.radius, 0., servo_damping+damping_loss,
                       servo_damping, stiffness*phase_cos])
    forces = np.outer([1./p.radius, -1.], torque)
    forces[0, 1] -= rolling
    arm_x, arm_z = levers(p, p.trim)
    forces[1, 2] += p.body_mass*G*(arm_x*sin(p.slope)+arm_z*cos(p.slope))
    a = np.zeros((6, 6))
    a[0, 1] = a[2, 3] = 1.
    a[[1, 3]] = np.linalg.solve(mass, forces)
    a[5, [1, 3, 4]] = [-1./p.radius, 1., 1.]
    b = np.eye(6)[:, [4]]
    return a, b


@lru_cache(maxsize=64)
def design(c, p):
    from scipy.linalg import expm, solve_discrete_are

    a, b = linearization(c, p)
    # Augment with last input. Penalizing its increment accounts for actuator slew rate.
    aug = np.zeros((7, 7))
    aug[:6, :6], aug[:6, 6:] = a, b
    zoh = expm(aug*c.control_period)
    ad, bd = zoh[:6, :6], zoh[:6, 6:]
    ad = ad*STATE_SCALE[None, :]/STATE_SCALE[:, None]
    bd = bd*INPUT_SCALE/STATE_SCALE[:, None]
    aa = np.zeros((7, 7))
    aa[:6, :6], aa[:6, 6:] = ad, bd
    aa[6, 6] = 1.
    bb = np.r_[bd[:, 0], 1.]
    q = np.diag([c.q_pos, c.q_speed, c.q_pitch, c.q_rate, c.q_command, .025, c.r_input])
    r = c.r_delta
    terminal = solve_discrete_are(aa, bb[:, None], q, [[r]])
    gain = bb@terminal@aa/(r+bb@terminal@bb)
    return aa, bb, q, terminal, gain
