"""Feedback estimates from timestamped IMU samples and emitted STEP pulses."""

from dataclasses import dataclass
from math import atan2, cos, exp, hypot, pi, radians, sin

from ..config import G, IMU_STALE_S
from ..dynamics.planar import levers
from ..numerics import clamp
from .imu import ACCEL_CLIP_G, ACCEL_SCALE


@dataclass(slots=True)
class Estimate:
    x: float
    v: float
    theta: float
    q: float
    shaft_speed: float
    lag: float
    innovation: float
    age: float
    stale: bool


class RateNotch:
    """Unity-DC digital biquad; used for rate feedback, never gyro integration.

    Coefficients use the configured IMU ODR. Reset on missing sample intervals;
    nominal small timestamp jitter is tolerated, but not variable-rate sampling.
    """
    def __init__(self, config):
        self.period = 1./config.imu_hz
        w = 2*pi*config.rate_notch_hz*self.period
        alpha = sin(w)/(2*config.rate_notch_q)
        self.enabled = config.rate_notch_hz > 0.
        self.b0 = 1./(1.+alpha)
        self.b1 = -2*cos(w)*self.b0
        self.a2 = (1.-alpha)*self.b0
        self.x1 = self.x2 = self.y1 = self.y2 = None

    def update(self, rate, dt):
        if not self.enabled:
            return rate
        if self.x1 is None or not .7*self.period <= dt <= 1.3*self.period:
            self.x1 = self.x2 = self.y1 = self.y2 = rate
            return rate
        value = self.b0*(rate+self.x2)+self.b1*(self.x1-self.y1)-self.a2*self.y2
        self.x2, self.x1, self.y2, self.y1 = self.x1, rate, self.y1, value
        return value


class Estimator:
    def __init__(self, config, plant, armed_bias=None, *, initial_lag=0.):
        self.config, self.plant = config, plant
        self.theta = self.q = self.previous_gyro = self.innovation = 0.
        self.last_time = None
        self.initial_angle = 0.
        self.lag = initial_lag
        self.w = 0.
        self.pulse_speed = 0.
        self.count_origin = None
        self.count_previous = None
        self.count_time = None
        self.lag_origin = initial_lag
        self.accel = 0.
        self.filtered_accel = (0., 0., 1.)
        self.bias = config.imu_bias_dps if armed_bias is None else armed_bias
        self.rate_notch = RateNotch(config)

    def update(self, samples, time, count_angle, command_speed, command_accel):
        c, p = self.config, self.plant
        period = c.control_period
        tau = .012*c.lag_scale
        # Count only pulses actually emitted, not commanded motor rotation. The
        # speed observer uses scheduled shaft speed to avoid pulse quantization
        # at low speeds. Filtered emitted pulse rate is a separate diagnostic.
        if self.count_origin is None:
            self.count_origin = count_angle
            self.count_previous = count_angle
            self.count_time = time
            self.w = command_speed
            self.pulse_speed = command_speed
        elapsed = time-self.count_time
        if elapsed > 0.:
            raw_speed = (count_angle-self.count_previous)/elapsed
            self.pulse_speed += (1.-exp(-elapsed/.035))*(raw_speed-self.pulse_speed)
            # Use the emitted pulse rate as a diagnostic; command-based velocity
            # remains the control observer (not a physical encoder).
            self.w += (1.-exp(-elapsed/tau))*(command_speed-self.w)
            self.count_previous, self.count_time = count_angle, time
        self.accel += (1.-exp(-period/.025))*(command_accel*p.radius-self.accel)
        for sample in samples:
            _, gy, _, ax, ay, az = sample.counts
            axial, lateral, vertical = ax*ACCEL_SCALE, ay*ACCEL_SCALE, az*ACCEL_SCALE
            gyro = radians(gy*c.gyro_scale_dps-self.bias)
            mount = radians(c.imu_mount_deg+c.imu_offset_deg)
            measured = atan2(-axial, vertical)-mount+p.slope
            clipped = max(abs(axial), abs(lateral), abs(vertical)) >= ACCEL_CLIP_G
            if self.last_time is None:
                if clipped:
                    continue
                self.theta, self.initial_angle, self.q = measured, measured, gyro
                self.rate_notch.update(gyro, 0.)
            else:
                dt = sample.time-self.last_time
                predicted = self.theta + .5*dt*(self.previous_gyro+gyro)
                # The compensation uses scheduled acceleration and IMU rate only.
                q_dot = clamp((gyro-self.previous_gyro)/dt, -100., 100.)
                mounting_lever = p.imu_z*cos(mount)-p.imu_x*sin(mount)
                corrected_axial = axial - (.75*self.accel+.55*mounting_lever*q_dot)/G
                angle = atan2(-corrected_axial, vertical)-mount+p.slope
                self.innovation = (angle-predicted+pi)%(2*pi)-pi
                confidence = clamp((.16-abs(hypot(axial, lateral, vertical)-1.))/.12, 0., 1.)
                trust = confidence*(1.-exp(-dt/c.filter_tau)) if c.filter == "Complementary" and not clipped else 0.
                self.theta = predicted + trust*clamp(self.innovation, -.1, .1)
                cutoff = c.pid_rate_cutoff if c.controller == "PD" else c.rate_cutoff
                gain = 1.-exp(-2*pi*cutoff*dt)
                self.q += gain*(self.rate_notch.update(gyro, dt)-self.q)
                # Estimate elastic phase lag from the body equation and commanded
                # translation. This is a bounded proxy and cannot resolve lost steps.
                s, h = levers(p, self.theta)
                motor_t = p.body_mass*G*(s*cos(p.slope)-h*sin(p.slope))-p.inertia*q_dot-p.body_mass*h*self.accel
                stiffness = max(.5, 100*c.torque_constant*c.phase_current*c.torque_scale)
                self.lag += (1.-exp(-dt/.05))*(clamp(motor_t/stiffness, -.017, .017)-self.lag)
            self.filtered_accel = tuple(.2*y + .8*x for x, y in zip(self.filtered_accel, (axial, lateral, vertical)))
            self.previous_gyro, self.last_time = gyro, sample.time
        age = time-self.last_time if self.last_time is not None else float("inf")
        angle = self.theta + self.q*min(age, .025)
        x = c.x0 + p.radius*(count_angle-self.count_origin-(self.lag-self.lag_origin) + angle-self.initial_angle)
        return Estimate(x, p.radius*(self.w+self.q), angle, self.q, self.w, self.lag,
                        self.innovation, age, age >= IMU_STALE_S)
