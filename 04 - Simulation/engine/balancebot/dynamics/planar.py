"""Planar rigid body, independent wheels and unilateral flat-surface contact."""
from dataclasses import dataclass
from math import cos, sin, tanh

from ..config import G


@dataclass(frozen=True, slots=True)
class Motion:
    x: float
    v: float
    theta: float
    q: float
    left: float
    wl: float
    right: float
    wr: float

    def advance(self, dv, dq, dwl, dwr, dt, rates=None):
        v, q, wl, wr = rates or (self.v, self.q, self.wl, self.wr)
        return Motion(self.x + dt*v, self.v + dt*dv, self.theta + dt*q, self.q + dt*dq,
                      self.left + dt*wl, self.wl + dt*dwl, self.right + dt*wr, self.wr + dt*dwr)


@dataclass(frozen=True, slots=True)
class Contact:
    dv: float
    dq: float
    dwl: float
    dwr: float
    fl: float
    fr: float
    normal: float
    roll: float
    slipping: bool
    feasible: bool

    @property
    def accelerations(self):
        return self.dv, self.dq, self.dwl, self.dwr


def levers(p, theta):
    c, s = cos(theta), sin(theta)
    return p.cx*c + p.cz*s, p.cz*c - p.cx*s


def contact(p, state, tl, tr, push, height, mu_s, mu_k, crr, forced=False):
    r, m, mb, jb, jl, jr = p.radius, p.mass, p.body_mass, p.inertia, p.wheel_l, p.wheel_r
    s, h = levers(p, state.theta)
    coupling = mb*h
    q2 = state.q*state.q
    gn = G*cos(p.slope)
    gt = -G*sin(p.slope)
    # Horizontal force at a material point initially height above the axle.
    b = mb*(gt*h + gn*s) - tl - tr + push*height*cos(state.theta)
    base = mb*s*q2 + m*gt + push
    normal_base = m*gn - mb*h*q2
    reduced_m = m - coupling*coupling/jb
    reduced_base = base - coupling*b/jb
    j_over_r2 = (jl + jr)/(r*r)
    slip_l, slip_r = r*state.wl - state.v, r*state.wr - state.v
    roll_factor = crr*tanh(state.v/.025)
    # Eliminate qddot and the two no-slip constraints. Solve rolling loss and normal
    # acceleration together so the friction test uses the corresponding dynamic load.
    free_v = (reduced_base + (tl + tr)/r)/(reduced_m + j_over_r2)
    normal_offset = normal_base - mb*s*b/jb
    normal_slope = mb*s*coupling/jb
    divisor = reduced_m + j_over_r2 + roll_factor*normal_slope
    dv = (reduced_base + (tl + tr)/r - roll_factor*normal_offset)/divisor
    if normal_offset + normal_slope*dv < 0.:
        dv = free_v
    dq = (b - coupling*dv)/jb
    normal = max(0., m*gn - mb*(s*dq + h*q2))
    f_l, f_r = (tl - jl*dv/r)/r, (tr - jr*dv/r)/r
    feasible = max(abs(f_l), abs(f_r)) <= mu_s*normal/2 and normal > 0.
    if forced or (feasible and max(abs(slip_l), abs(slip_r)) < 1e-8):
        return Contact(dv, dq, dv/r, dv/r, f_l, f_r, normal, -roll_factor*normal, False, feasible)

    # Smooth kinetic traction at low relative speed to limit chatter near sticking.
    static_l = abs(slip_l) < 1e-8 and abs(f_l) <= mu_s*normal/2
    static_r = abs(slip_r) < 1e-8 and abs(f_r) <= mu_s*normal/2
    direction_l = tanh(slip_l/.002) if abs(slip_l) > 1e-8 else (1. if f_l > 0. else -1.)
    direction_r = tanh(slip_r/.002) if abs(slip_r) > 1e-8 else (1. if f_r > 0. else -1.)
    # A wheel at zero relative speed needs the static constraint even while the
    # other slides. If that constraint is infeasible, switch both to kinetic.
    for _ in range(3):
        coeff = mu_k/2 * ((0. if static_l else direction_l) + (0. if static_r else direction_r))
        effective_m = reduced_m + ((jl if static_l else 0.) + (jr if static_r else 0.))/(r*r)
        drive = ((tl if static_l else 0.) + (tr if static_r else 0.))/r
        net = coeff - roll_factor
        dv = (reduced_base + drive + net*normal_offset)/(effective_m - net*normal_slope)
        if normal_offset + normal_slope*dv < 0.:
            dv = (reduced_base + drive)/effective_m
        dq = (b - coupling*dv)/jb
        normal = max(0., m*gn - mb*(s*dq + h*q2))
        f_l = (tl - jl*dv/r)/r if static_l else mu_k*normal*direction_l/2
        f_r = (tr - jr*dv/r)/r if static_r else mu_k*normal*direction_r/2
        excess_l = static_l and abs(f_l) > mu_s*normal/2
        excess_r = static_r and abs(f_r) > mu_s*normal/2
        if not (excess_l or excess_r):
            break
        if excess_l:
            direction_l, static_l = (1. if f_l > 0. else -1.), False
        if excess_r:
            direction_r, static_r = (1. if f_r > 0. else -1.), False
    return Contact(dv, dq, (tl - r*f_l)/jl, (tr - r*f_r)/jr, f_l, f_r,
                   normal, -roll_factor*normal, True, feasible)


def integrate(p, state, torques, push, config, dt):
    args = (*torques, push, config.push_height, config.mu_static,
            config.mu_kinetic, config.crr, config.contact == "Forced rolling")
    start = contact(p, state, *args)
    middle = state.advance(*start.accelerations, dt/2)
    rates = middle.v, middle.q, middle.wl, middle.wr
    mid = contact(p, middle, *args)
    return state.advance(*mid.accelerations, dt, rates), mid


def energy(p, state):
    s, h = levers(p, state.theta)
    return (.5*p.mass*state.v**2 + p.body_mass*h*state.v*state.q + .5*p.inertia*state.q**2
            + .5*(p.wheel_l*state.wl**2 + p.wheel_r*state.wr**2)
            + G*((p.mass*state.x + p.body_mass*s)*sin(p.slope) + p.body_mass*h*cos(p.slope)))
