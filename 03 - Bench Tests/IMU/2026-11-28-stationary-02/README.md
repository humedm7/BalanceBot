# Stationary IMU capture 02

**File availability.** The files named below are retained in the original project archive.

This 30-second USB run provides the stationary timing and quiet-noise baseline.

| Check | Result |
|---|---|
| ESP32 firmware | MicroPython 1.29.0 |
| I²C / identity | GPIO11 SDA, GPIO12 SCL, configured at 400 kHz. Address 0x6B and WHO_AM_I 0x6C. |
| IMU register readback | CTRL3_C = 0x44, CTRL1_XL = 0x50, CTRL2_G = 0x54. Nominal 208 Hz, ±2 g, ±500°/s. |
| Fresh samples | 6,212 gyro and 6,212 accelerometer samples, 207.06 Hz each. |
| Observed sample gaps | Median 4.745 ms, p99 5.096 ms, maximum 7.533 ms on both streams. |
| I²C errors | 0. Original IMU registers restored and verified. |

The ESP32 timestamps its observation of ready status. Both streams can share a timestamp when both flags are set at the same poll. The statistics include polling and runtime jitter. There were 12 observed gaps longer than 1.5 nominal periods on each stream. Firmware should check sample age and use measured intervals between new samples.

Stationary gyro means were +0.046, −0.903, and −0.124 °/s on X, Y, and Z. Gyro residual RMS after subtracting those means was 0.034, 0.027, and 0.034 °/s. Mean acceleration magnitude was 1.0112 g. These are values for this bench pose and run. Repeat across warm-up and after mounting before setting the final orientation and upright zero.

- Raw data (`raw.csv`) contains interleaved sensor rows and raw signed counts.
- [Register readbacks and statistics](summary.json) includes the capture timing, scales, and data checksum.
- [Capture script](../capture_stationary.py) runs temporarily on the board with mpremote resume run.
