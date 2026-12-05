# USB cold-start IMU warm-up

**File availability.** The files named below are retained in the original project archive.

The host detected USB at 23:07:44 MST and started the capture after verifying an empty Nano filesystem. The IMU lay flat with motor power disconnected and the five loopback jumpers in place. The script read a fresh temperature on startup and then recorded one-second summaries for 10 minutes. It restored the IMU registers and left the board filesystem empty.

| Reading | Startup | First 30 s mean | Final 60 s mean | End |
|---|---:|---:|---:|---:|
| LSM6DSO indicated temperature | 23.32 °C | 23.71 °C | 24.02 °C | 23.74 °C |
| ESP32-S3 internal temperature | 22 °C | 24.0 °C | 29.0 °C | 29 °C |

The highest indicated IMU temperature was 24.45 °C. The LSM6DSO conversion is 25 °C plus the signed register count divided by 256. The two temperature channels report separate die readings. [LSM6DSO datasheet, section 4.3](https://www.st.com/resource/en/datasheet/lsm6dso.pdf)

| Gyro axis | First 30 s mean (°/s) | Final 60 s mean (°/s) | Change (°/s) |
|---|---:|---:|---:|
| X | +0.0416 | +0.0298 | −0.0118 |
| Y | −0.9243 | −0.9267 | −0.0023 |
| Z | −0.1431 | −0.1396 | +0.0036 |

Early windows showed brief increases in accelerometer and gyro variance. The full capture is retained. Using seconds 30–60 as the baseline reduces the X change to −0.0073 °/s and gives a Y change of +0.0004 °/s. Keep a constant gyro bias for current indoor bench conditions and recalibrate after mounting. This run spans about 1.1 °C of indicated IMU temperature, so the apparent slopes in the summary describe this warm-up only.

The capture returned 600 windows with zero I²C errors and 203–207 fresh readings per sensor per window. Sample gaps between summaries reached 26.7 ms while streaming over USB. See the separate [IMU timing capture](../../Controller%20Timing/2026-11-28-imu-step-timing/README.md) for sample cadence during STEP activity.

One-second capture (`raw.csv`) · [Summary and verification hashes](summary.json) · [Warm-up script](../capture_warmup.py)
