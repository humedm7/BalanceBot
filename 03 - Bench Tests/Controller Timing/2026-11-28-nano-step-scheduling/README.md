# Nano STEP scheduling and DIS response

**File availability.** The files named below are retained in the original project archive.

The Nano ESP32 ran over USB with the IMU and Rev C loopback jumpers still connected. The battery and motor drivers were disconnected. The capture runner verified an empty MicroPython filesystem before running the script from RAM.

## 5 ms command frames

Every 5 ms the script attempted to start four pulses on each STEP output with 1.25 ms spacing inside each burst. DIS stayed high. Both outputs transmitted together, and the hardware pulse counter measured one side per repeat. The automatic collection runs used MicroPython's normal garbage collector. The scheduled collection runs turned off automatic collection during the test and explicitly collected after STEP submission every 100 frames.

| Garbage collection | Pulse counter | Submitted / requested frames | STEP edges observed / requested | Skipped frames | Latest measured frame end |
|---|---|---:|---:|---:|---:|
| Automatic | Left | 998 / 1,000 | 3,992 / 4,000 | 2 | 1.618 ms |
| Automatic | Right | 998 / 1,000 | 3,992 / 4,000 | 2 | 1.608 ms |
| Scheduled | Left | 1,000 / 1,000 | 4,000 / 4,000 | 0 | 1.510 ms |
| Scheduled | Right | 1,000 / 1,000 | 4,000 / 4,000 | 0 | 1.507 ms |

All submitted pulses reached the counter. The automatic runs skipped a frame when either output was still busy at the next release. Each skip followed a submission that took 1.574–1.604 ms. Scheduling garbage collection after submission removed the observed skips in these repeats. Frame end measures software submission and explicit collection, when scheduled. Both runs used synthetic commands with the IMU connected and idle.

## Simulated fault during STEP transmission

The script started a 1,600-pulse train on one channel at a time and injected a fault while the train was active. It asserted DIS, verified the loopback, canceled transmission, and checked the hardware edge counter. There were three trials per channel.

| Measurement from fault handler entry | Observed across six trials |
|---|---:|
| DIS loopback verified high | 120–200 µs |
| STEP transmitter reported idle | 170–359 µs |
| Rising edges between fault snapshot and idle | 0 |
| Rising edges during the next 250 ms | 0 |

The measurements cover the Nano's software and GPIO loopback. Fault detection time, the powered driver's response to DIS, and full sensor-to-STEP controller timing still need their own tests.

Frame timing (`frame-timing.csv`) · [Pulse counts and fault trials](summary.json) · [Test script](../check_nano_step_scheduling.py)
