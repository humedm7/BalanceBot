"""Truth-only validation; never feed these reference values to the controller."""
from math import atan2, hypot, sin, cos, asin, degrees
import numpy as np
from ..config import G, plant

# Provisional engineering acceptance, not measured hardware specifications.
LIMITS = dict(pitch_deg=2., pitch_rate_rms_deg_s=10., pitch_rate_peak_deg_s=30., rate_window_s=.1, position_m=.05,
              stopped_velocity_m_s=.03, moving_velocity_m_s=.06, hold_s=.5)

def physical_pitch(p, c, v, a=0.):
    """Quasistatic no-slip pitch at desired speed/acceleration, no external push.
    Force balance includes rolling resistance; body equation includes axle acceleration.
    Returns NaN for an impossible equilibrium (not silently clamped).
    """
    gn, gt = G*cos(p.slope), G*sin(p.slope)
    mroll = p.mass+(p.wheel_l+p.wheel_r)/p.radius**2
    torque = p.radius*(mroll*a+p.mass*gt+c.crr*p.mass*gn*np.tanh(v/.025))
    ratio = torque/(p.body_mass*hypot(p.cx,p.cz)*np.hypot(gn, gt+a))
    with np.errstate(invalid='ignore'):
        return np.degrees(np.arctan2(gt+a,gn)-atan2(p.cx,p.cz)+np.arcsin(ratio))

def trailing(t, ok, eligible):
    # Duration measured between samples, never extrapolated past termination.
    good = np.asarray(ok, bool) & eligible
    if not len(good) or not good[-1]: return 0., None
    bad = np.flatnonzero(~good)
    i = int(bad[-1]+1) if len(bad) else 0
    return float(t[-1]-t[i]), float(t[i])

def evaluate_recovery(trace, cause, c):
    t = trace['t']; p=plant(c); L=LIMITS
    a=trace.get('a_ref',np.zeros_like(t)); v=trace['v_ref']
    physical=trace.get('pitch_physical_ref', physical_pitch(p,c,v,a))
    pitch=trace['pitch']-physical; rate=trace['pitch_rate']; x=trace['x']-trace['x_ref']
    vlim=np.where(abs(v)<.01,L['stopped_velocity_m_s'],L['moving_velocity_m_s'])
    eligible = (abs(a)<=.05)
    if c.push_n: eligible &= t>=c.push_time+c.push_duration-1e-9
    if c.phase_fault_deg: eligible &= t>=c.push_time-1e-9
    if c.waveform=='ramp': eligible &= t>=c.duration*.6-1e-9
    elif c.waveform=='reverse': eligible &= t>=c.duration*.79-1e-9
    # Rolling RMS distinguishes small microstep oscillation from sustained motion.
    starts=np.searchsorted(t,t-L['rate_window_s']-1e-9); idx=np.arange(len(t))+1
    sq=np.r_[0.,np.cumsum(rate**2)]; rate_rms=np.sqrt(np.maximum(0.,(sq[idx]-sq[starts])/(idx-starts)))
    # Compare 100 ms average translation speed to the stop criterion. Preserve
    # instantaneous velocity independently to expose wheel/step oscillation.
    window_duration = t - t[starts]
    v_average = np.divide(trace['x'] - trace['x'][starts], window_duration,
                          out=trace['velocity'].copy(), where=window_duration > 0) - v
    checks={'pitch':(pitch,L['pitch_deg']), 'pitch_rate':(rate_rms,L['pitch_rate_rms_deg_s']), 'pitch_rate_peak':(rate,L['pitch_rate_peak_deg_s']),
            'position':(x,L['position_m']), 'velocity':(v_average,vlim)}
    window=t>=t[-1]-L['hold_s']-1e-9
    duration_ok=trailing(t,np.ones_like(t,dtype=bool),eligible)[0]>=L['hold_s']-1e-8
    complete=not cause and t[-1]>=c.duration-c.dt/2-1e-9
    qualified=bool(complete and duration_ok)
    data={}; masks={}
    for name,(err,lim) in checks.items():
        mask=np.isfinite(err)&(abs(err)<=lim); masks[name]=mask
        seconds,start=trailing(t,mask,eligible)
        data[name]={'pass':bool(seconds>=L['hold_s']-1e-8) if qualified else None,
                    'final_error':float(err[-1]) if np.isfinite(err[-1]) else None,
                    'final_window_peak_abs':float(np.max(abs(err[window]))) if np.all(np.isfinite(err[window])) else None,
                    'limit_at_end':float(np.broadcast_to(lim,t.shape)[-1]),'trailing_s':seconds}
    balance_s,balance_start=trailing(t,masks['pitch']&masks['pitch_rate']&masks['pitch_rate_peak'],eligible)
    track_s,_=trailing(t,masks['position']&masks['velocity'],eligible)
    full_s,start=trailing(t,np.logical_and.reduce(list(masks.values())),eligible)
    passed=lambda s: bool(qualified and s>=L['hold_s']-1e-8)
    balance_only = c.controller == "PD"
    objective = passed(balance_s) if balance_only else passed(full_s)
    return dict(recovery_metric_version=2,recovery_eligible=qualified,criteria=data,
                recovery_objective="balance" if balance_only else "balance and tracking", objective_recovered=objective,
                recovery_status='failed' if cause else 'not assessed' if not qualified else 'recovered' if objective else 'unsettled',
                balance_recovered=passed(balance_s),tracking_recovered=passed(track_s),recovered=passed(full_s),
                balance_hold_s=balance_s,tracking_hold_s=track_s,settling_hold_s=full_s,
                settle_s=(balance_start if balance_only else start) if objective else None,
                physical_pitch_final_deg=float(physical[-1]) if np.isfinite(physical[-1]) else None,
                physical_pitch_rms_deg=float(np.sqrt(np.mean(pitch**2))) if np.all(np.isfinite(pitch)) else None,
                assumed_trim_error_final_deg=float(trace['pitch'][-1]-trace['pitch_ref'][-1]),
                hardware_clean=bool(not cause and trace['l_phase_loss'][-1]+trace['r_phase_loss'][-1]==0 and not np.any(trace['slip'])))
