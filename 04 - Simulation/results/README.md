# Assembled MINI P5 controller qualification

The model uses the accepted Mid calibration, a +2° trim inferred from the assembled balance point, and the firmware’s 2,400 STEP/s upright command bound. These archived simulation results used the earlier ±2 g sensor model. See the [powered USB trial summary](../../03%20-%20Bench%20Tests/Balance%20Tuning/USB%20Trials/README.md) for the later hands-free balance run.

## Controller selection

The [gain screen](gain-screening.json) evaluated eight PD and eight LQR candidates over 16 matched cases each. It covered ±0.48° releases, ±3° leans, and 0.8 N and 2.5 N pushes in both directions, using the reduced and two-phase actuator models. The larger pushes used 10.5 V and lower traction.

| Candidate | Objective met | Small releases | Selection |
|---|---:|---:|---|
| PD, Kp 400, Kd 40, rate filter 19 Hz | 12/16 | 4/4 | Retained. Alternatives did not improve pass count, and this setting had the lowest worst-case STEP demand among the tied candidates for small releases. |
| Earlier LQR weights | 9/16 | 4/4 | Comparison baseline. |
| LQR, position weight 2.0, pitch weight 3.0, increment penalty 30 | 11/16 | 4/4 | Selected for bench testing. Worst small-release demand fell from about 360 to 320 STEP/s. |

Both selected controllers recovered all four modeled 0.8 N pushes and fell in all four 2.5 N cases. The selected LQR traded some larger-disturbance performance for better light-push recovery. [Screening script](../tools/tune.py)

## Broader simulation checks

| Set | PD objective met | LQR objective met |
|---|---:|---:|
| Baseline matrix | 28/54 | 14/54 |
| Hardware variation | 9/18 | 5/18 |
| Timestep comparison | 6/9 | 3/9 |
| Larger disturbances | 6/12 | 1/12 |
| Small-angle starts | 16/18 | 9/18 |

The objective requires pitch within 2° of trim, trailing 100 ms pitch-rate RMS at or below 10°/s and instantaneous rate below 30°/s over the final 0.5 s. The LQR objective also requires position within 5 cm and mean speed within 3 cm/s. At the calibrated Mid mount and nominal mass, both controllers met their objectives for ±2° supported releases. PD ended about 90 mm backward and 77 mm forward. LQR ended within 1.5 mm in both directions.

The analytical and finite-difference Jacobians agree. The largest nominal PD pole magnitude excluding neutral translation is 0.97704. The largest LQR pole magnitude is 0.99248 across the three mounts. The firmware host replay checks both controllers against the simulation at the exported command bounds. [Full qualification](qualification.json) · [Small-angle data](small-angle-startup.json)

## Experimental floor self-right

Two of 144 floor-start sensitivity trials reached the capture gate. In the eight extended retests, both controllers captured at an assumed friction coefficient of 1.15 only. PD reached the travel limit, and LQR remained unsettled at 6 s. The kick exceeds the hardware command envelope and is separate from the firmware’s flat-to-upright arming gesture. [Extended floor retests](floor-launch-retests.json)
