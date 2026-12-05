"""Planar wheel and chassis contact for the supported starting pose."""

from functools import lru_cache
from math import cos, pi, sin, tanh

import numpy as np

from ..config import G, geometry, live_presets, plant
from ..numerics import clamp
from .planar import levers


@lru_cache
def hull_for(battery):
    return np.asarray(geometry()["positions"][battery]["contact_hull_m"][:-1])


def rotate(points, angle):
    x, z = points.T
    s, c = sin(angle), cos(angle)
    return x*c+z*s, z*c-x*s


def clearance(config, angle):
    p = plant(config)
    return max(p.radius, -min(rotate(hull_for(config.battery), angle)[1]))


def resting_pitch(config, side):
    """Frame and both tires contact the floor, with zero initial velocity."""
    preset = live_presets().get("rest", {}).get(config.battery)
    if preset and config.radius == preset["radius"] and side in (-1, 1):
        return preset["pitch"][str(side)]
    from scipy.optimize import brentq

    hull, radius = hull_for(config.battery), config.radius
    return side*brentq(lambda a: radius+min(rotate(hull, side*a)[1]), 0., pi/2)


def step(position, velocity, p, hull, torque, config, frame_mu, dt, push=0.):
    # Coordinates and velocities are axle x, axle z, pitch and common absolute wheel angle.
    theta, q = float(position[2]), float(velocity[2])
    arm_x, arm_z = levers(p, theta)
    mx, mz = p.body_mass*arm_z, -p.body_mass*arm_x
    imass = 1/p.mass
    iwheel = 1/(p.wheel_l+p.wheel_r)
    ax, az = -mx*imass, -mz*imass
    schur = 1/(p.inertia-(mx*mx+mz*mz)*imass)

    def response(fx, fz, moment, wheel):
        # Solve the coupled 3×3 chassis block by eliminating translation.
        pitch = (moment+ax*fx+az*fz)*schur
        return fx*imass+ax*pitch, fz*imass+az*pitch, pitch, wheel*iwheel

    gx, gz = -G*sin(p.slope), -G*cos(p.slope)
    dv = response(p.mass*gx + p.body_mass*arm_x*q*q + push,
                  p.mass*gz + p.body_mass*arm_z*q*q,
                  p.body_mass*(gx*arm_z-gz*arm_x)-torque+push*config.push_height*cos(theta), torque)
    vx, vz, vp, vw = (value + dt*delta for value, delta in zip(velocity.tolist(), dv))
    radius = p.radius
    x, z = rotate(hull, theta)
    wheel_gap = position[1]-radius
    # Select ground-facing hull vertices using predicted normal closing speed.
    gaps = position[1]+z
    predicted = gaps + dt*(vz-x*vp)
    candidates = [(wheel_gap, 0., 0., -radius, config.mu_static, config.mu_kinetic, True)]
    for i in np.flatnonzero(predicted < 1e-7):
        candidates.append((float(gaps[i]), -float(x[i]), float(z[i]), 0., frame_mu, .8*frame_mu, False))
    contacts = []
    for gap, npitch, tpitch, twheel, mu_s, mu_k, tire in candidates:
        if gap + dt*(vz+npitch*vp) > 1e-7:
            continue
        ni = response(0., 1., npitch, 0.)
        ti = response(1., 0., tpitch, twheel)
        mn = 1/(ni[1]+npitch*ni[2])
        mt = 1/(ti[0]+tpitch*ti[2]+twheel*ti[3])
        contacts.append((npitch, tpitch, twheel, ni, ti, mn, mt, -float(gap)/dt, mu_s, mu_k, tire))
    normal = [0.]*len(contacts)
    tangent = [0.]*len(contacts)
    # Projected impulse iteration, zero restitution. A gap permits closing motion
    # only up to first impact. A negative gap is corrected on the next timestep.
    # Both contact Jacobians are sparse. Apply their projections directly to
    # the four velocity components without allocating arrays each iteration.
    for _ in range(10):
        for i, (npitch, tpitch, twheel, ni, ti, mn, mt, target, mu_s, mu_k, _) in enumerate(contacts):
            new_n = max(0., normal[i]+mn*(target-(vz+npitch*vp)))
            dn = new_n-normal[i]
            vx, vz, vp, vw = vx+dn*ni[0], vz+dn*ni[1], vp+dn*ni[2], vw+dn*ni[3]
            normal[i] = new_n
            proposed = tangent[i]-mt*(vx+tpitch*vp+twheel*vw)
            limit = mu_s*new_n if abs(proposed) <= mu_s*new_n else mu_k*new_n
            new_t = clamp(proposed, -limit, limit)
            delta = new_t-tangent[i]
            vx, vz, vp, vw = vx+delta*ti[0], vz+delta*ti[1], vp+delta*ti[2], vw+delta*ti[3]
            tangent[i] = new_t
    v = np.array([vx, vz, vp, vw])
    tire_n = sum(value for value, contact in zip(normal, contacts) if contact[-1])
    if tire_n:
        roll = -config.crr*tanh(vx/.025)*tire_n
        for i, increment in enumerate(response(roll, 0., 0., 0.)):
            v[i] += increment
    new_position = position+dt*v
    depth = max(p.radius, -min(rotate(hull, new_position[2])[1]))-new_position[1]
    if depth > 0.:
        new_position[1] += depth
    return new_position, v, tire_n/dt, (sum(normal)-tire_n)/dt, max(0., depth)
