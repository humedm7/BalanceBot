"""Versioned SI configuration, validated at every simulation entry point."""
from dataclasses import dataclass, replace
from functools import lru_cache
import json
from math import asin, atan2, hypot, isfinite, pi, radians, sin, tan
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / "data"
G = 9.80665
BATTERIES = ("low", "mid", "high")
CONTROLLERS = ("PD", "LQR")
SENSORS = ("White/colored", "Noise free")
ACTUATORS = ("Reduced", "Two-phase")


@lru_cache
def assembled_calibration():
    return json.loads((DATA / "assembled.json").read_text())


ASSEMBLED = assembled_calibration()
FIRMWARE_STEPS_PER_REV = 1600
FIRMWARE_MAX_STEP_HZ = 2400
COMMAND_BUS_VOLTAGE = 11.
FALL_DEG = 45.
IMU_STALE_S = .020


@dataclass(frozen=True)
class Config:
    battery: str = "mid"
    controller: str = "LQR"
    actuator: str = "Reduced"
    sensor: str = "White/colored"
    contact: str = "Slip capable"
    filter: str = "Complementary"
    retune_model: bool = False
    seed: int = 20261123
    duration: float = 5.
    dt: float = .0005
    control_period: float = .005
    tilt_deg: float = 0.
    rate_deg_s: float = 0.
    x0: float = 0.
    v0: float = 0.
    speed: float = 0.
    ramp: float = .55
    ramp_jerk: float = 4.
    waveform: str = "hold"
    push_n: float = 0.
    push_time: float = 1.
    push_duration: float = .12
    push_height: float = .13
    phase_fault_deg: float = 0.
    extra_mass_g: float = 22.
    extra_x_m: float = -.012
    extra_z_m: float = .077
    mass_scale: float = 1.
    com_x_offset: float = 0.
    com_z_offset: float = 0.
    inertia_scale: float = 1.
    radius: float = .045
    wheel_inertia_scale: float = 1.
    slope_deg: float = 0.
    mu_static: float = .8
    mu_kinetic: float = .6
    crr: float = .02
    travel_limit: float = 3.
    voltage: float = 11.
    phase_current: float = 1.5
    microsteps: int = 8
    torque_scale: float = 1.
    lag_scale: float = 1.
    phase_r: float = 1.6
    phase_l: float = .003
    torque_constant: float = .295
    emf_constant: float = .295
    battery_r: float = .16
    battery_soc: float = .8
    bms_continuous: float = 3.
    bms_peak: float = 6.
    bms_cutoff: float = 8.
    noise: float = 1.
    gyro_scale_dps: float = 1 / 65.5  # Runtime range, distinct from commissioning.
    imu_hz: float = ASSEMBLED["imu_hz"]
    latency: float = .004
    jitter: float = .00012
    dropout: float = 0.
    imu_mount_deg: float = 0.
    imu_offset_deg: float = 0.
    imu_bias_dps: float = ASSEMBLED["pitch_bias_dps"]
    filter_tau: float = ASSEMBLED["accel_tau_s"]
    rate_cutoff: float = ASSEMBLED["rate_hz"]
    quiet_hold: bool = True
    rate_notch_hz: float = 0.
    rate_notch_q: float = 2.5
    speed_limit: float = FIRMWARE_MAX_STEP_HZ * 2 * pi / FIRMWARE_STEPS_PER_REV
    accel_limit: float = 450.
    jerk_limit: float = 28000.
    q_pos: float = 2.
    q_pitch: float = 3.
    q_rate: float = 1.
    q_speed: float = .4
    q_command: float = .15
    r_input: float = .22
    r_delta: float = 30.
    pid_pitch_kp: float = 400.
    pid_pitch_kd: float = 40.
    pid_rate_cutoff: float = 19.

    def checked(self):
        defaults = Config()
        for name, (low, high) in RANGES.items():
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value) or not low <= value <= high:
                raise ValueError(f"{name} must be between {low:g} and {high:g}")
            if isinstance(getattr(defaults, name), int) and not isinstance(value, int):
                raise ValueError(f"{name} must be an integer")
        if type(self.quiet_hold) is not bool:
            raise ValueError("quiet_hold must be true or false")
        if type(self.retune_model) is not bool:
            raise ValueError("retune_model must be true or false")
        for name, choices in CHOICES.items():
            if getattr(self, name) not in choices:
                raise ValueError(f"{name} must be one of {', '.join(map(str, choices))}")
        if self.rate_notch_hz and not 5 <= self.rate_notch_hz < .4*self.imu_hz:
            raise ValueError("Rate notch must be at least 5 Hz and below 40% of IMU sample rate")
        if self.mu_kinetic > self.mu_static:
            raise ValueError("Kinetic friction must be at most static friction")
        if self.bms_continuous > self.bms_peak:
            raise ValueError("BMS continuous current must be at most peak current")
        ratio = self.control_period / self.dt
        if abs(ratio - round(ratio)) > 1e-8:
            raise ValueError("Controller sample time must be an integer multiple of the physics timestep")
        if self.dt > .001 and self.actuator == "Two-phase":
            raise ValueError("Two-phase physics requires a timestep of 1 ms or less")
        return self


CHOICES = {
    "battery": BATTERIES, "controller": CONTROLLERS, "actuator": ACTUATORS,
    "sensor": SENSORS, "contact": ("Slip capable", "Forced rolling"),
    "filter": ("Complementary", "Gyro integration"), "waveform": ("hold", "ramp", "reverse"),
    "microsteps": (1, 2, 4, 8), "gyro_scale_dps": (1/131, 1/65.5, 1/32.8, 1/16.4),
}
RANGES = {
    "seed": (0, 2**32 - 1), "duration": (.1, 60), "dt": (.0000625, .002),
    "control_period": (.002, .025), "tilt_deg": (-45, 45), "rate_deg_s": (-300, 300),
    "x0": (-2, 2), "v0": (-1, 1), "speed": (-.75, .75), "ramp": (.05, 2),
    "ramp_jerk": (.2, 25), "push_n": (-60, 60), "push_time": (0, 55),
    "push_duration": (.005, 4), "push_height": (0, .4), "phase_fault_deg": (-90, 90),
    "extra_mass_g": (0, 60), "extra_x_m": (-.04, .04), "extra_z_m": (.025, .17),
    "mass_scale": (.65, 1.4), "com_x_offset": (-.035, .035), "com_z_offset": (-.025, .05),
    "inertia_scale": (.55, 1.65), "radius": (.034, .046), "wheel_inertia_scale": (.4, 2.5),
    "slope_deg": (-15, 15), "mu_static": (.005, 1.5), "mu_kinetic": (.002, 1.5),
    "crr": (0, .1), "travel_limit": (.2, 15), "voltage": (5, 25), "phase_current": (.3, 2),
    "torque_scale": (.15, 1.5), "lag_scale": (.3, 3), "phase_r": (.8, 3),
    "phase_l": (.001, .009), "torque_constant": (.12, .5), "emf_constant": (.12, .5),
    "battery_r": (.005, .8), "battery_soc": (.03, 1), "bms_continuous": (.4, 10),
    "bms_peak": (.5, 18), "bms_cutoff": (4.5, 13), "noise": (0, 20),
    "imu_hz": (50, 416), "latency": (0, .2), "jitter": (0, .003), "dropout": (0, .98),
    "imu_mount_deg": (-15, 15), "imu_offset_deg": (-8, 8), "imu_bias_dps": (-5, 5),
    "filter_tau": (.025, 5), "rate_cutoff": (4, 100), "rate_notch_hz": (0, 100), "rate_notch_q": (.7, 12), "speed_limit": (3, 95),
    "accel_limit": (20, 1100), "jerk_limit": (200, 100000),
    **{key: (.001, 30) for key in (
        "q_pos", "q_pitch", "q_rate", "q_speed", "q_command", "r_input", "r_delta")},
    "pid_pitch_kp": (0, 5000), "pid_pitch_kd": (0, 300), "pid_rate_cutoff": (4, 100),
}


@lru_cache
def geometry():
    return json.loads((DATA / "cad" / "p5.json").read_text())


@lru_cache
def live_presets():
    """Load build-time constants when running the packaged browser engine."""
    file = DATA / "live_presets.json"
    return json.loads(file.read_text()) if file.is_file() else {}


@dataclass(frozen=True)
class Plant:
    mass: float
    body_mass: float
    cx: float
    cz: float
    inertia: float
    wheel_l: float
    wheel_r: float
    radius: float
    slope: float
    imu_x: float
    imu_z: float

    @property
    def trim(self):
        ratio = self.radius*self.mass*sin(self.slope)/(self.body_mass*hypot(self.cx, self.cz))
        return self.slope - atan2(self.cx, self.cz) + asin(max(-1., min(1., ratio)))

    @property
    def trim_torque(self):
        return self.radius*self.mass*G*sin(self.slope)


def plant(config):
    model = geometry()["positions"][config.battery]
    base = model["body_mass_kg"] * config.mass_scale
    extra = config.extra_mass_g / 1000
    xb = model["body_com_m"][0] + config.com_x_offset
    if config.battery == ASSEMBLED["mount"]:
        # Infer one fore-aft CoM correction from the assembled level-floor trim.
        # Apply it to the nominal chassis before adding load perturbations.
        nominal = Config()
        base_mass = model["body_mass_kg"]
        extra_mass = nominal.extra_mass_g / 1000
        z_moment = base_mass * model["body_com_m"][2] + extra_mass * nominal.extra_z_m
        fitted_x = (-z_moment * tan(radians(ASSEMBLED["trim_deg"])) -
                    extra_mass * nominal.extra_x_m) / base_mass
        xb += fitted_x - model["body_com_m"][0]
    zb = model["body_com_m"][2] + config.com_z_offset
    mb = base + extra
    cx = (base * xb + extra * config.extra_x_m) / mb
    cz = (base * zb + extra * config.extra_z_m) / mb
    j = model["body_tensor_com_kg_m2"][1][1] * config.inertia_scale * config.mass_scale
    j += base * (xb**2 + zb**2) + extra * (config.extra_x_m**2 + config.extra_z_m**2)
    imu_x, _, imu_z = model["imu_m"]
    return Plant(mb + model["rotating_mass_kg"], mb, cx, cz, j,
                 *(value * config.wheel_inertia_scale for value in model["wheel_axial_kg_m2"]),
                 config.radius, radians(config.slope_deg), imu_x, imu_z)


def nominal_controller_config(config):
    if config.retune_model:
        return config
    nominal = Config()
    physical_priors = ("extra_mass_g", "extra_x_m", "extra_z_m", "mass_scale", "com_x_offset", "com_z_offset", "inertia_scale", "radius",
                       "wheel_inertia_scale", "torque_scale", "lag_scale", "phase_r", "phase_l",
                       "torque_constant", "emf_constant", "crr", "slope_deg")
    return replace(config, **{name: getattr(nominal, name) for name in physical_priors})

