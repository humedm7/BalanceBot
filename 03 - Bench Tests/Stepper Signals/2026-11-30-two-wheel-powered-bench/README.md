# Two-wheel powered bench test

**File availability.** The files named below are retained in the original project archive.

Both 17HS19-2004S1 motors ran together with their wheels attached and the chassis unassembled. The two purple PSC carriers used Rev C wiring with the Nano's shared D6 disable signal. The test used 1/8 microstepping and the nominal 1.5 A per-phase setting. One recording shows both wheels.

| Check | Command | Video observation |
|---|---|---|
| Direction and return | 400 microsteps per wheel at 200 Hz, then the same command with both DIR levels reversed | Both wheels turned about a quarter turn in opposite directions as viewed in the video, then reversed and returned close to their starting marks. See 00:24–00:30. |
| Shared DIS | 600 pulses per wheel at 200 Hz. The Nano asserted DIS at 1.001 s and finished sending STEP at 3.002 s. | Both wheels turned about an eighth of a revolution and stopped together while STEP continued. See 00:31–00:35. |
| Unloaded speed sweep | Four bursts of 3,200 microsteps per wheel, with ramp-up and ramp-down | Both wheels completed roughly two revolutions per burst and reached about 15, 30, 60, and 120 rpm. See 00:36–01:02. |

## Video speed measurements

Compare frames where each wheel's tape mark returns to the same position during the constant-speed portion of the burst. The video runs at about 60 fps. The upper and lower wheels are identified by image position.

| STEP command | Video interval (s) | Frames per turn, upper / lower | Approximate speed, both wheels |
|---:|---:|---:|---:|
| 400 Hz | 37.10–44.40 | 240 / 240 | 15 rpm |
| 800 Hz | 47.90–51.00 | 120 / 120 | 30 rpm |
| 1,600 Hz | 54.90–56.05 | 60 / 60 | 60 rpm |
| 3,200 Hz | 60.01–60.68 | 30 / 30 | 120 rpm |

The Nano finished with DIS high and both STEP outputs low. The top checked speed was 120 rpm with the wheels unloaded. Loaded torque, pullout speed, actual coil-current waveforms and assembled forward direction remain open. [How the simulator uses this run](../../../04%20-%20Simulation/MODEL.md#motor-drive-and-torque)

Two-wheel bench video (`two-wheel-bench.mp4`) · [Nano command and timing record](board-result.json)

## Multimeter and startup checks

These readings and observations are from the operator's follow-up bench checks.

| Check | Result |
|---|---|
| D2/D3 motor windings | Black–green and red–blue each measured 3.3 Ω. All cross-winding combinations read OL. |
| D4/D5 motor windings | Black–green and red–blue each measured 3.3 Ω. All cross-winding combinations read OL. |
| Lead correction | Leads and connections measured 1.9 Ω. If that was the shorted-probe baseline, each winding measured about 1.4 Ω after subtraction. |
| PSC supply | Both boards measured about 11 V at idle, rounded by the operator. |
| D6 without a commanded high | 0.018 V relative to ground. The D2/D3 wheel moved slightly at battery switch-on and moved back at switch-off. No visible motion on Nano reset. |
| D6 commanded high | About 3.3 V. Neither wheel visibly twitched during battery switch-on or switch-off. |
| Nano reset after commanding D6 high | No visible wheel motion. D6 returned to 0.017 V after reset. |

Commanded disable passed the bench check. After reset, D6 is low and releases the active-high disable signal. A hardware default that holds DIS high through reset remains pending before floor testing. The meter readings describe steady levels. Checking for a brief reset transient requires a scope or logic analyzer.
