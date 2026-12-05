"""Interactive session over the same integrators used by qualification."""
from dataclasses import replace
import json
from math import degrees, isfinite, radians

from .config import CONTROLLERS, Config, plant
from .controllers.feedback import Controller
from .simulation.balance import run_steps
from .simulation.self_right import Impulse, trial_steps
from .workbench import STARTUP_WAIT


class LiveControl:
    def __init__(self, controller):
        self.mode = controller
        self.push_start = self.push_end = self.push_n = 0.

    def select(self, controller, model, estimator):
        if controller.config.controller == self.mode:
            return controller
        config = replace(controller.config, controller=self.mode)
        estimator.config = config
        return Controller(config, model)

    def force(self, t):
        return self.push_n if self.push_start <= t + 1e-10 < self.push_end else 0.

    def sample(self, t, state, z, estimate, reference, p, drive, *, phase="Balancing",
               cause="", slip=False, torque=0.):
        return dict(
            t=round(t, 7), x=state.x, z=z, x_est=estimate.x,
            x_ref=reference if self.mode == "LQR" and phase == "Balancing" else None,
            pitch=degrees(state.theta), pitch_est=degrees(estimate.theta),
            pitch_rate=degrees(state.q), pitch_physical_ref=degrees(p.trim),
            velocity=state.v, l_absolute=degrees(state.left), r_absolute=degrees(state.right),
            voltage=drive.bus, current=drive.bus_current, torque=torque,
            pulse_frequency=drive.speed/drive.step, phase_losses=sum(drive.losses),
            slip=int(slip), force_n=self.force(t) if phase == "Balancing" else 0.,
            controller=self.mode, phase=phase, failure=cause,
        )


class LiveSession:
    def __init__(self, options):
        allowed = {"controller", "scenario", "amount", "battery", "extra_mass_g", "voltage", "floor_grip"}
        if options.keys() - allowed:
            raise ValueError("Unknown live setting")
        self.scenario = options.get("scenario", "tilt")
        angle = options.get("amount", 2.)
        if self.scenario not in ("tilt", "startup", "floor"):
            raise ValueError("Unknown starting pose")
        if not isfinite(angle) or abs(angle) > 8:
            raise ValueError("Initial lean must be within ±8 degrees")
        config = Config(
            controller=options.get("controller", "LQR"), battery=options.get("battery", "mid"),
            extra_mass_g=options.get("extra_mass_g", 22.), voltage=options.get("voltage", 11.),
            actuator="Two-phase", dt=.00025, seed=20261201, tilt_deg=angle,
        ).checked()
        self.controls = LiveControl(config.controller)
        self.plant = plant(config)
        self.battery = config.battery
        self.extra_mass_g = config.extra_mass_g
        self.control_period = config.control_period
        self.finished = False
        if self.scenario == "floor":
            grip = options.get("floor_grip", .8)
            if angle not in (-1, 1) or not .6 <= grip <= 1.4:
                raise ValueError("Choose a resting side and a supported floor grip")
            floor = replace(config, speed_limit=43., mu_static=grip, mu_kinetic=.81*grip)
            kick = Impulse(((.30, -43.), (.40, 43.)), 260.)
            self.stream = trial_steps(floor, int(angle), kick, frame_mu=.20, dt=.0005,
                                      duration=6., estimated=True, capture_deg=43.,
                                      capture_brake=1., wait=STARTUP_WAIT, approach_only=True,
                                      live=self.controls)
        else:
            self.stream = run_steps(config, live=self.controls)
            if self.scenario == "startup":
                self.stream = self.supported(self.stream, config)
        self.last = next(self.stream)

    def supported(self, stream, config):
        period = self.control_period
        tilt = degrees(self.plant.trim + radians(config.tilt_deg))
        for index in range(round(STARTUP_WAIT/period)):
            yield dict(
                t=round(index*period, 7), x=0., z=self.plant.radius, x_est=0., x_ref=None,
                pitch=tilt, pitch_est=tilt, pitch_rate=0.,
                pitch_physical_ref=degrees(self.plant.trim), velocity=0., l_absolute=0.,
                r_absolute=0., voltage=config.voltage, current=0., torque=0.,
                pulse_frequency=0., phase_losses=0, slip=0, force_n=0.,
                controller=self.controls.mode, phase="Calibrating", failure="",
            )
        for sample in stream:
            sample["t"] = round(sample["t"] + STARTUP_WAIT, 7)
            yield sample

    def initial_json(self):
        return json.dumps(dict(sample=self.last, battery=self.battery, scenario=self.scenario,
                               mass_kg=self.plant.mass, extra_mass_g=self.extra_mass_g,
                               period=self.control_period), allow_nan=False)

    def switch(self, mode):
        if mode not in CONTROLLERS:
            raise ValueError("Unknown controller")
        self.controls.mode = mode

    def push(self, force):
        if not isfinite(force) or abs(force) > 6:
            raise ValueError("Push must be within ±6 N")
        if self.last["phase"] != "Balancing" or self.finished:
            return False
        offset = STARTUP_WAIT if self.scenario == "startup" else 0.
        self.controls.push_start = self.last["t"] - offset
        self.controls.push_end = self.controls.push_start + .12
        self.controls.push_n = force
        return True

    def advance_json(self, steps):
        samples = []
        for _ in range(steps):
            if self.finished:
                break
            self.last = next(self.stream)
            samples.append(self.last)
            if self.last["failure"]:
                self.finished = True
                self.stream.close()
        return json.dumps(samples, allow_nan=False)


def open_live(options_json):
    return LiveSession(json.loads(options_json))
