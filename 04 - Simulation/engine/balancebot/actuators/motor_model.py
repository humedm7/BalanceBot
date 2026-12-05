"""Fitted speed-dependent torque envelope for the installed stepper."""

from functools import lru_cache
import json
from math import exp, pi, sqrt

from ..config import DATA

POLE_PAIRS = 50


@lru_cache
def fit_parameters():
    return json.loads((DATA / "motor" / "fit.json").read_text())["parameters"]


def envelope(omega, voltage, current, r, l, kt, ke, microsteps, fitted):
    """Steady q-axis current from the rotating voltage-vector constraint."""
    speed = abs(omega)
    utilization, dynamic, loss, dip = fitted
    headroom = max(0., utilization*voltage - .35)
    emf = ke*speed
    a = r*r + (POLE_PAIRS*l*speed)**2
    b = r*emf
    c = headroom*headroom - emf*emf
    available = c/(sqrt(b*b + a*c) + b) if c > 0. else 0.
    rpm = speed*60/(2*pi)
    moving = dynamic/(1. + loss*(rpm/750.)**2)
    static_blend = exp(-(rpm/16.)**2)
    resonance = 1. - dip*min(1., 2/microsteps)*exp(-((rpm - 60.)/13.)**2)
    return kt*min(current, available)*(moving + (1. - dynamic)*static_blend)*resonance


def torque_curve(omega, voltage, current, config, *, microsteps=None, variation=0.):
    fitted = fit_parameters()
    terms = [fitted[name] for name in ("voltage_utilization", "dynamic_factor", "speed_loss", "resonance_dip")]
    terms[1] *= 1. + .12*variation
    return config.torque_scale*envelope(omega, voltage, current, config.phase_r,
        config.phase_l*(1. - .2*variation), config.torque_constant, config.emf_constant,
        config.microsteps if microsteps is None else microsteps, terms)
