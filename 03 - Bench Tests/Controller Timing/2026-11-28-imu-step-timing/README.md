# IMU sampling with STEP active

**File availability.** The files named below are retained in the original project archive.

The ESP32 ran on USB with the LSM6DSO and Rev C loopback jumpers connected. The battery and motor drivers were disconnected. DIS stayed high. The runner cleared the board filesystem before the test, and the script verified the IMU register restoration afterward.

Three 4.5-second windows bracketed a dual RMT transmission. During the center window both STEP pins were active at a programmed 800 Hz per channel. Both trains completed.

| Window | Gyro / accel observed rate (Hz) | Gyro / accel p99 gap (ms) | Largest gap (ms) | I²C errors |
|---|---:|---:|---:|---:|
| STEP idle before | 207.05 / 207.05 | 4.899 / 4.899 | 5.063 | 0 |
| Both STEP outputs active | 207.05 / 207.05 | 4.867 / 4.867 | 5.027 | 0 |
| STEP idle after | 207.05 / 207.05 | 4.863 / 4.863 | 5.021 | 0 |

The timestamps measure observation of data-ready status on the ESP32. The test measures sampling alongside the digital pulse generators. A powered driver, mounted motor vibration, and the complete estimator and control loop are outside this setup.

Raw timestamps (`timestamps.csv`) · [Register and timing summary](summary.json) · [Test script](../check_imu_step_timing.py)
