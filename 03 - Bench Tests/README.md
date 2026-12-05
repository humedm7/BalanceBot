# MINI P5 bench tests

Run the bench scripts from the BalanceBot folder with the Mac’s `py313` environment. Use the USB dashboard for live MicroPython IMU monitoring and saved-capture replay. Choose **Disconnect** in its USB dialog before running a bench script that uses the Nano’s port. [BalanceBot Dashboard](../06%20-%20Dashboard/README.md#bench-and-firmware-use) · [C++ build and standalone operation](../05%20-%20Firmware/README.md)

## Assembled bench status

| Check | Current result | Evidence |
|---|---|---|
| Mounted MPU-6050 | Address and identity `0x68`, 200 Hz, ±2 g and ±250 °/s. The mounted axes, gyro bias, flat pose and filter replay passed commissioning. The operator measured a +2.0° balance point. | [Accepted calibration](Commissioning/2026-12-04T231241492850Z/measurements.json) |
| Shared driver disable | A 4.7 kΩ pull-up holds D6 high under USB bench conditions. The battery-only rail ramp and reset waveform still need verification. | [Reset check](../02%20-%20Circuit/README.md#verify-driver-disable-at-reset) |
| Assembled wheel motion | The failed right MP6500 was replaced. Both wheels reversed in upright stand jogs, with left DIR 0 and right DIR 1 moving forward. The unloaded sweep reached 3,200 commanded STEP/s in both directions. | [Commissioning record](Commissioning/README.md) · [Earlier assembled sweep](Stepper%20Signals/2026-12-04-assembled-wheel-bench/README.md) |
| C++ USB verification | The MPU-6050 and both STEP channels passed the disarmed USB tests. The stale-IMU test stopped STEP with DIS high. The installed build subsequently verified a 6,000-frame recorder. | [Current firmware](../05%20-%20Firmware/README.md#2-verify-the-c-build-over-usb) |
| Powered balance | After correcting both motor directions, the robot stayed armed for 118.6 seconds. The operator confirmed hands-free balance and reported that a wheel caught the USB cord at the end. | [USB trials](Balance%20Tuning/USB%20Trials/README.md) |

## Commission the assembled robot

Use the [guided MicroPython procedure](Commissioning/README.md). It writes the assembled robot’s [controller config](../05%20-%20Firmware/MiniP5Lqr/robot_config.h) and keeps a dated record of the measurements.

| Folder | Contents |
|---|---|
| [Commissioning](Commissioning/README.md) | Guided procedure and records for the mounted IMU, pitch filter and individual forward directions. |
| [IMU](IMU/) | Raw captures, diagnostic scripts, warm-up baseline and mounted fault record. |
| [Stepper Signals](Stepper%20Signals/) | Reset and DIS evidence, individual jogs, and assembled unloaded sweep. |
| [Controller Timing](Controller%20Timing/) | Recorded IMU/STEP timing and USB verification. |
| [Balance Tuning](Balance%20Tuning/README.md) | USB collector and records for physical balance runs. |

## Running USB captures

Use these standalone captures to diagnose the IMU outside a full commissioning run. Keep the motor battery off. The [capture runner](IMU/run_capture.py) holds DIS high and STEP low, runs the test from RAM, and saves it to the Mac. Choose a new output file for each run, and keep any capture that supports a bench finding alongside its dated record.

```sh
mkdir -p ~/Documents/Codex/BalanceBot-Logs
~/miniconda3/envs/py313/bin/python "03 - Bench Tests/IMU/run_capture.py" "03 - Bench Tests/IMU/capture_mpu6050.py" ~/Documents/Codex/BalanceBot-Logs/stationary-01.txt
```

The MPU-6050 capture records paired accelerometer and gyro samples at 200 Hz with raw X/Y/Z counts and timestamps. Its `META` record includes IMU and ESP32 die temperatures. Hold the chassis still for a stationary check or record the times of each pose for a tilt check. The earlier LSM6DSO capture scripts are linked from their dated test records.

## Powered wheel checks

Use these individual scripts for wheel troubleshooting. The [guided commissioning procedure](Commissioning/README.md) runs the direction checks when writing a config. For any powered check, secure the chassis, clear both wheels, and keep the motor switch within reach. Plug in USB and confirm DIS high before switching on motor power. Replace the example USB port with the actual Nano port. [Rev C reset check](../02%20-%20Circuit/README.md#verify-driver-disable-at-reset)

```sh
port=/dev/cu.usbmodem143101
stepper="03 - Bench Tests/Stepper Signals/check_powered_motor.py"
mpremote connect "$port" resume exec 'BENCH_SIDE="left"; BENCH_PHASE="prepare"' run "$stepper"
```

The default `prepare` phase drives DIS high and both STEP pins low. After switching on motor power, use single-wheel quarter turns to find the forward DIR level for each wheel. Check the **top tread moving toward the chassis front** and record the matching DIR value from each command log.

```sh
mpremote connect "$port" resume exec 'BENCH_SIDE="left"; BENCH_PHASE="quarter_turn"' run "$stepper"
mpremote connect "$port" resume exec 'BENCH_SIDE="right"; BENCH_PHASE="quarter_turn"' run "$stepper"
```

The paired `speed_sweep` phase commands 800, 1,600 and 3,200 STEP/s in both directions with ramps. Each test ends with DIS high and both STEP outputs low. Switch off the motor battery when finished. Use wheel marks and video to measure physical speed and detect missed steps.

```sh
mpremote connect "$port" resume exec 'BENCH_SIDE="both"; BENCH_PHASE="speed_sweep"' run "$stepper"
```

## Reference measurements

| Record | Use |
|---|---|
| [Stationary baseline](IMU/2026-11-28-stationary-02/README.md), [warm-up](IMU/2026-11-28-warmup-01/README.md), and [tilt](IMU/2026-11-28-tilt-sign-01/README.md) | Historical IMU noise, temperature, fresh-sample timing and bench orientation. |
| [IMU sampling with STEP active](Controller%20Timing/2026-11-28-imu-step-timing/README.md) and [MicroPython STEP scheduling](Controller%20Timing/2026-11-28-nano-step-scheduling/README.md) | Timing and software shutdown evidence from USB loopback. |
| [Rev C signal loopback](Stepper%20Signals/2026-11-28-rev-c-loopback/README.md) and [unassembled powered bench](Stepper%20Signals/2026-11-30-two-wheel-powered-bench/README.md) | Prior electrical checks, winding readings, measured unloaded speeds, and pre-pull-up reset behavior. |
