# IMU tilt sign

**File availability.** The files named below are retained in the original project archive.

The chat-cued 30-second USB capture used the existing fresh-sample script. It recorded 6,212 gyro samples and 6,212 accelerometer samples with zero I²C errors. The pre-test IMU registers were restored. The capture included the first flat hold, forward tilt, return to flat, and backward tilt. It ended before the final return to flat.

| Bench pose | Accel-derived angle about sensor Y relative to initial flat | Bias-corrected gyro Y rotation during entry |
|---|---:|---:|
| Initial flat | 0.00° | |
| Forward hold | −8.49° | −8.58° |
| Return to flat | +0.48° | +9.27° |
| Backward hold | +10.61° | +10.48° |

Sensor Y dominated each transition. With forward positive, use the negative of the bias-corrected sensor Y rate for this bench orientation. Compute the corresponding angle from the negative change in atan2(−ax, az) relative to the starting pose. The initial gravity vector was approximately [1.000, −0.012, −0.002] g in sensor X/Y/Z. Recheck the axis, sign, and upright offset after mounting.

The indicated angles characterize the direction and size of the bench movement. The target tilt was approximate. Initial gyro Y bias was −0.912°/s. The numerical summary records the analysis windows and the integrated angle on each axis.

Raw samples (`raw.csv`) · [Summary and capture metadata](summary.json) · [Acquisition used for this run](../capture_stationary.py) · [Tilt test runner](../capture_tilt.py)
