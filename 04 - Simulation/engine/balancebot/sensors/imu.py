"""Simulated MPU-6050 samples with nominal noise, timing and mount effects."""

from collections import deque
from dataclasses import dataclass
from math import cos, pi, radians, sin

import numpy as np

from ..config import ASSEMBLED, G
from ..numerics import clamp

# The commissioning captures used ±2 g; the balance firmware uses ±4 g.
ACCEL_SCALE = 1 / 8192
ACCEL_CLIP_G = 3.99
# DLPF_CFG=2 bandwidths used to shape the measured stationary noise.
GYRO_BANDWIDTH_HZ = 98.
ACCEL_BANDWIDTH_HZ = 94.
GYRO_NOISE_DPS = np.array(ASSEMBLED["gyro_noise_dps"])
ACCEL_NOISE_G = np.array(ASSEMBLED["accel_noise_g"])


@dataclass(frozen=True, slots=True)
class Sample:
    time: float
    received: float
    counts: tuple[int, ...]


def specific_force(p, state, dv, dq, *, dz_accel=0.):
    c, s = cos(state.theta), sin(state.theta)
    sx = p.imu_x*c + p.imu_z*s
    sz = p.imu_z*c - p.imu_x*s
    ax = dv + sz*dq - sx*state.q**2 + G*sin(p.slope)
    az = dz_accel - sx*dq - sz*state.q**2 + G*cos(p.slope)
    return (c*ax - s*az)/G, 0., (s*ax + c*az)/G


class IMU:
    def __init__(self, config, plant):
        self.config, self.plant = config, plant
        self.rng = np.random.default_rng(config.seed)
        self.pending = deque()
        self.next_time = 0.
        self.last = None
        self.lost = 0
        self.received = 0
        bandwidth = np.array([GYRO_BANDWIDTH_HZ]*3 + [ACCEL_BANDWIDTH_HZ]*3)
        self.noise_pole = np.exp(-2 * pi * bandwidth / config.imu_hz)
        sigma_counts = np.r_[GYRO_NOISE_DPS/config.gyro_scale_dps,
                             ACCEL_NOISE_G/ACCEL_SCALE] * config.noise
        self.noise_step = sigma_counts * np.sqrt(1 - self.noise_pole**2)
        self.colored = self.rng.normal(size=6) * sigma_counts
        mount = radians(config.imu_mount_deg)
        self.mount_cos, self.mount_sin = cos(mount), sin(mount)

    def capture(self, time, state, dv, dq, drive_speed, *, initial=False, dz_accel=0., yaw_rate=0.):
        c = self.config
        if not initial and time + 1e-10 < self.next_time:
            return
        stamp = self.next_time
        jitter = c.jitter*self.rng.uniform(-1., 1.) if c.jitter else 0.
        self.next_time += max(.001, 1./c.imu_hz + jitter)
        if not initial and c.dropout and self.rng.random() < c.dropout:
            self.lost += 1
            return
        ax, ay, az = specific_force(self.plant, state, dv, dq, dz_accel=dz_accel)
        ax, az = self.mount_cos*ax - self.mount_sin*az, self.mount_sin*ax + self.mount_cos*az
        scale = c.gyro_scale_dps
        gy = state.q*180/pi + c.imu_bias_dps
        yaw_deg_s = yaw_rate*180/pi
        roll_projection = -yaw_deg_s*sin(state.theta + radians(c.imu_mount_deg))
        vertical_projection = yaw_deg_s*cos(state.theta + radians(c.imu_mount_deg))
        counts = (roll_projection/scale, gy/scale, vertical_projection/scale,
                  ax/ACCEL_SCALE, ay/ACCEL_SCALE, az/ACCEL_SCALE)
        if c.sensor == "White/colored" and c.noise:
            self.colored = self.noise_pole*self.colored + self.noise_step*self.rng.normal(size=6)
            counts = np.asarray(counts) + self.colored
        arrival = stamp + c.latency + max(0., jitter)/2
        self.pending.append(Sample(stamp, 0. if initial else arrival,
                                  tuple(round(clamp(a, -32768, 32767)) for a in counts)))

    def stationary_calibration(self):
        c = self.config
        # Simulated stationary pre-arm capture; no release state enters calibration.
        rng = np.random.default_rng([c.seed, 119])
        sigma = GYRO_NOISE_DPS[1]*c.noise if c.sensor != "Noise free" else 0.
        sample_count = max(1, round(.5*c.imu_hz))
        counts = np.rint(rng.normal(c.imu_bias_dps, sigma, sample_count)/c.gyro_scale_dps)
        return float(counts.mean()*c.gyro_scale_dps)

    def deliver(self, time):
        available = []
        while self.pending and self.pending[0].received <= time + 1e-10:
            self.last = self.pending.popleft()
            available.append(self.last)
            self.received += 1
        return available
