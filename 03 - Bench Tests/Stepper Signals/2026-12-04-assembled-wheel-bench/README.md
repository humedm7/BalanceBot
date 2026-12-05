# Assembled wheel bench test

**File availability.** The files named below are retained in the original project archive.

The Nano ran MicroPython 1.29.0 with the IMU disconnected, the shared D6 pull-up installed, and both wheels clear of the floor. The operator switched on the motor battery after the Nano drove DIS high. Carrier settings were 1/8 step and 1.5 A/phase.

| Check | Commands | Result |
|---|---|---|
| Slow direction check | 400 STEP pulses per wheel at 200 STEP/s per side, then the reverse burst | The operator saw both wheels turn. |
| Paired speed sweep | 1,600 pulses per wheel per burst. Ramped to 800, 1,600 and 3,200 STEP/s in both directions, equivalent to peak commands of about 30, 60 and 120 rpm. | Both RMT transmissions completed in each of the six bursts. The operator reported that the sweep looked good and saw an apparent change in the relative direction of the two wheels. |
| End state | No further STEP commands | The Nano reported DIS high and both STEP outputs low. |

Each rate used left/right DIR levels `(0, 1)`, then `(1, 0)`. Both levels changed together between bursts. Individual forward levels remain pending. The logs contain commanded pulses and RMT completion times. Measuring actual speed or missed motion requires a wheel mark and video.

Slow direction log (`direction.jsonl`) · Speed sweep log (`speed-sweep.jsonl`) · [Test script](../check_powered_motor.py) · [Guided individual direction checks](../../Commissioning/README.md)
