"""Reproduce the tighter release-angle matrix and extended floor-launch comparisons."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
import json,sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "engine"))
from balancebot.workbench import simulate
from balancebot.config import Config
from balancebot.simulation.self_right import Impulse, trial
def go(task):
    mode,battery,extra,amount=task
    r=simulate(controller=mode,scenario='startup',battery=battery,extra_mass_g=extra,amount=amount)
    m=r['metrics']
    return dict(controller=mode,battery=battery,extra_mass_g=extra,release_deg=amount,
                recovered=m['objective_recovered'],settle_s=m['settle_s'],
                final_position_m=m['drift_m'],phase_loss_events=m['phase_loss_events'],
                slip_duration_s=m['slip_duration_s'],
                peak_trailing_pitch_rate_rms_deg_s=m['criteria']['pitch_rate']['final_window_peak_abs'])
def floor(task):
    mode, mu = task
    config = Config(controller=mode, battery="low", actuator="Two-phase", speed_limit=43.,
                    mu_static=mu, mu_kinetic=.81*mu)
    run = trial(config, 1, Impulse(((.30,-43.),(.40,43.)),260.), frame_mu=.20, duration=6.,
                dt=.0005, estimated=True, capture_deg=43., capture_brake=1., wait=.65,
                approach_only=True)
    return dict(controller=mode, mu=mu, **{key: run[key] for key in (
        "outcome", "closest_deg", "handoff_s", "end_s", "phase_losses", "min_voltage_v",
    )})


if __name__=="__main__":
    tasks=product(('PD','LQR'),('low','mid','high'),(0.,22.,35.),(-2.,2.))
    with ProcessPoolExecutor(4) as pool:
        rows=list(pool.map(go,tasks,chunksize=2))
        floor_rows = list(pool.map(floor, product(("PD","LQR"),(.8,1.10,1.15,1.20))))
    (ROOT / "results/floor-launch-retests.json").write_text(json.dumps(floor_rows, indent=2)+"\n")
    (ROOT / "results/small-angle-startup.json").write_text(json.dumps(rows,indent=2)+'\n')
    for m in ('PD','LQR'):
        ss=[r for r in rows if r['controller']==m]
        print(m, sum(r['recovered'] for r in ss),len(ss))
        print([r for r in ss if r['battery']=='mid' and r['extra_mass_g']==22.])
