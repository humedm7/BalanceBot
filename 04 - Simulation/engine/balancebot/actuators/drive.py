"""Bipolar stepper pair and shared battery model."""

from dataclasses import dataclass
from math import ceil, cos, expm1, floor, pi, sin, tanh

from ..numerics import clamp
from .motor_model import POLE_PAIRS, envelope, fit_parameters
from .step_dir import FULL_STEP, PulseChannel


@dataclass(slots=True)
class MotorSample:
    torque: float
    ceiling: float
    requested: float
    ia: float
    ib: float
    electric_w: float
    lag: float
    lost: int


class Drive:
    """Motor pair with independent pulse/current histories and one shared battery."""
    def __init__(self, config, state, initial_lag=0., *, manual=False):
        self.config = config
        self.step = FULL_STEP/config.microsteps
        self.channels = PulseChannel(self.step), PulseChannel(self.step)
        self.offset = state.left - state.theta, state.right - state.theta
        self.electrical_zero = tuple(pi/4-POLE_PAIRS*offset for offset in self.offset)
        initial_phase = pi/4 + POLE_PAIRS*initial_lag
        self.currents = [[config.phase_current*cos(initial_phase), config.phase_current*sin(initial_phase)]
                         for _ in self.offset]
        self.speed = state.wl - state.q
        self.accel = 0.
        self.soc = config.battery_soc
        self.bus = config.voltage
        self.bus_current = 0.
        self.energy = 0.
        self.overcurrent_time = 0.
        self.tripped = False
        self.armed = manual or config.controller != "Disabled"
        if not self.armed:
            self.speed = 0.
        self.fault_offsets = [initial_lag, initial_lag]
        self.phase_zone = [0, 0]
        self.losses = [0, 0]
        self.detail = config.actuator == "Two-phase"
        self.fitted = tuple(fit_parameters()[name] for name in (
            "voltage_utilization", "dynamic_factor", "speed_loss", "resonance_dip"))

    def command(self, acceleration, dt, limit, *, jerk_limit=None):
        c = self.config
        target = clamp(acceleration, -limit, limit)
        jerk = c.jerk_limit if jerk_limit is None else min(c.jerk_limit, jerk_limit)
        self.accel += clamp(target - self.accel, -jerk*dt, jerk*dt)
        speed = clamp(self.speed + self.accel*dt, -c.speed_limit, c.speed_limit)
        self.accel = (speed - self.speed)/dt
        return self.accel

    def motor(self, i, rel, rel_speed, dt, time):
        c = self.config
        channel = self.channels[i]
        field_origin = self.offset[i] + self.fault_offsets[i]
        field = field_origin + channel.count*channel.step
        lag = field - rel
        zone = floor((POLE_PAIRS*lag + pi)/(2*pi))
        self.losses[i] += abs(zone - self.phase_zone[i])
        self.phase_zone[i] = zone
        channel.advance(self.speed if self.armed and not self.tripped else 0., dt, time)
        field = field_origin + channel.count*channel.step
        cap = c.torque_scale*envelope(rel_speed, self.bus, c.phase_current, c.phase_r, c.phase_l,
                                     c.torque_constant, c.emf_constant, c.microsteps, self.fitted)
        requested = c.torque_scale*c.torque_constant*c.phase_current*sin(POLE_PAIRS*lag)
        if not self.armed or self.tripped:
            self.currents[i] = [0., 0.]
            return MotorSample(0., cap, 0., 0., 0., 0., lag, self.losses[i])
        zero = self.electrical_zero[i]
        if self.detail:
            # Average winding voltage of a chopper with finite current-loop bandwidth.
            substeps = max(1, ceil(dt/min(.00014, c.phase_l/c.phase_r/5.)))
            h = dt/substeps
            decay = c.phase_r*h/c.phase_l
            alpha = -expm1(-decay)
            mean_weight = 1. - alpha/decay
            ia, ib = self.currents[i]
            sum_a = sum_b = sum_p = sum_t = 0.
            available = max(0., self.bus - .35)
            gain = c.phase_l/(.00038*c.lag_scale)
            for index in range(substeps):
                middle = (index+.5)*h
                target_phase = POLE_PAIRS*(field_origin+channel.count_at(time+middle)*channel.step)+zero
                target_a = c.phase_current*round(cos(target_phase), 3)
                target_b = c.phase_current*round(sin(target_phase), 3)
                shaft_phase = POLE_PAIRS*(rel+middle*rel_speed)+zero
                shaft_sin, shaft_cos = sin(shaft_phase), cos(shaft_phase)
                emf_a = -shaft_sin*c.emf_constant*rel_speed
                emf_b = shaft_cos*c.emf_constant*rel_speed
                va = clamp(c.phase_r*target_a + emf_a + gain*(target_a-ia), -available, available)
                vb = clamp(c.phase_r*target_b + emf_b + gain*(target_b-ib), -available, available)
                next_a = ia + alpha*((va-emf_a)/c.phase_r - ia)
                next_b = ib + alpha*((vb-emf_b)/c.phase_r - ib)
                mean_a = ia + mean_weight*((va-emf_a)/c.phase_r - ia)
                mean_b = ib + mean_weight*((vb-emf_b)/c.phase_r - ib)
                sum_a += mean_a
                sum_b += mean_b
                sum_p += va*mean_a + vb*mean_b
                sum_t += -shaft_sin*mean_a + shaft_cos*mean_b
                ia, ib = next_a, next_b
            self.currents[i] = [ia, ib]
            ia, ib, power = sum_a/substeps, sum_b/substeps, sum_p/substeps
            torque = c.torque_scale*c.torque_constant*sum_t/substeps
            torque += -.007*sin(4*POLE_PAIRS*rel) - .040*tanh(.3*rel_speed)
        else:
            # Damped phase model. The drive remains periodic in electrical phase:
            # crossing one electrical cycle loses four full steps of synchronism.
            # Average the endpoint-held quantization by sampling at the time
            # midpoint, including any STEP edge before it.
            halfway = channel.count_at(time+dt/2)*channel.step
            error = POLE_PAIRS*(field_origin+halfway-(rel+rel_speed*dt/2))
            damping = clamp(.035*c.lag_scale*(self.speed - rel_speed), -cap*.8, cap*.8)
            torque = clamp(cap*sin(error) + damping*cos(error), -cap, cap) - .03*tanh(.05*rel_speed)
            ia = c.phase_current*cos(POLE_PAIRS*field+zero)
            ib = c.phase_current*sin(POLE_PAIRS*field+zero)
            power = c.phase_r*(ia*ia + ib*ib) + torque*rel_speed
        return MotorSample(torque, cap, requested, ia, ib, power, lag, self.losses[i])

    def advance(self, state, dt, time):
        c = self.config
        next_speed = clamp(self.speed + self.accel*dt, -c.speed_limit, c.speed_limit)
        self.speed = (self.speed + next_speed)/2
        left = self.motor(0, state.left-state.theta, state.wl-state.q, dt, time)
        right = self.motor(1, state.right-state.theta, state.wr-state.q, dt, time)
        self.speed = next_speed
        self.update_supply(left.electric_w + right.electric_w, dt)
        return left, right

    def update_supply(self, motor_power, dt):
        c = self.config
        power = motor_power + .55
        current = power/max(self.bus, 4.5)
        self.soc = clamp(self.soc - current*dt/(3.*3600.), 0., 1.)
        ocv = c.voltage + 1.1*(self.soc - .8)
        target = clamp(ocv - c.battery_r*current, 0., c.voltage + 1.6)
        self.bus += (target-self.bus)*min(1., dt/.007)
        self.bus_current = current
        self.energy += power*dt
        if current > c.bms_continuous:
            self.overcurrent_time += dt
        else:
            self.overcurrent_time = max(0., self.overcurrent_time - 2*dt)
        self.tripped |= (current > c.bms_peak or self.overcurrent_time >= 2. or
                         self.bus < c.bms_cutoff or self.soc == 0.)
