# Commission the assembled MINI P5

The [accepted record](2026-12-04T231241492850Z/measurements.json) supplies the installed sensor axes, flat pose, gyro bias, +2° balance trim and forward DIR levels. The current configuration selects LQR. [Superseded commissioning captures](Archive/README.md) are retained for troubleshooting.

Run this procedure from the BalanceBot folder with `py313` active so `mpremote` is available. The filter replay uses the Mac’s `c++` compiler. Keep the motor battery off through the IMU checks. [Bench status](../README.md#assembled-bench-status)

1. With both supplies disconnected, check the wiring against Rev C. With the old IMU isolated, use USB to verify about **3.3 V** at the IMU connector. Disconnect USB before connecting the replacement. Secure the replacement in its final orientation. Check the [driver disable reset waveform](../../02%20-%20Circuit/README.md#verify-driver-disable-at-reset) before powered tests. [Rev C wiring](../../02%20-%20Circuit/README.md)
2. Mark the chassis front and both tires. Confirm the carriers are set to **1/8 step** and **1.5 A/phase**. Connect USB to the Nano running MicroPython and leave the motor battery off. Run the guided script below. Add `--port` if more than one USB serial device is connected.

   ```sh
   ~/miniconda3/envs/py313/bin/python "03 - Bench Tests/Commissioning/commission.py"
   ```

3. Follow the prompts for upright, about 15° forward, about 15° backward, and the flat pose you’ll start trials from. Use a level or angle reference and rotate around the axle. The script captures the MPU-6050 at 200 Hz and measures mounted axes, stationary gyro bias and flat gravity. It checks the IMU identity, sampling, clipping, temperatures and stationary gravity, then replays the recorded hand tilt through the same C++ estimator. Review `filter-replay.csv` for pitch drift, reversal lag and gyro agreement. The initial filter settings are **1.5 s** and **13 Hz**. If testing other settings, use `--accel-tau` and `--rate-hz` and match the simulator settings before comparing results.
   For live tilt during capture, open the [commissioning angle view](http://127.0.0.1:8765/?commission) with the USB monitor running. Hold upright, select **Set upright zero**, then disconnect the dashboard’s USB monitor to free the port. Launch the commissioning command with `BALANCEBOT_CAPTURE_PREVIEW=http://127.0.0.1:8765` before the Python executable. The dashboard shows **Recording now** and streams tilt while the capture is active.

4. When prompted, secure the chassis with both wheels clear, verify DIS high, and turn on the motor battery. For each wheel, report which jog moved the **top tread toward the front**. The script runs DIR 0 first and DIR 1 second at 200 STEP/s. Check that both jogs moved and reversed. If unsure, leave the answer blank to stop and preserve your existing config. Switch the motor battery off when prompted.

The script saves raw captures, filter replay, wheel logs and measured settings in a dated run folder here. It updates [the controller config](../../05%20-%20Firmware/MiniP5Lqr/robot_config.h) only after the checks and both wheel observations succeed. Rebuild to use the new config. Keep the commissioning record so you can match its ID to the installed build. If a run fails, review its partial records and rerun when ready. [Mounted IMU diagnosis](../IMU/2026-12-04-mounted-fault/README.md) · [Individual wheel troubleshooting](../README.md#powered-wheel-checks)

## Reuse or replace the config

Keep the generated config for controller gain changes and routine firmware uploads. Repeat this bench procedure if the IMU or its mounting changes, you choose a different starting pose, or you change wheel or driver wiring. The current procedure is set up for the Mid battery position. A different battery position needs its matching controller profile before commissioning.

If the Nano is already running the controller, restore the MicroPython image with the motor battery off. On this Mac, the 16 MB backup is at `~/Documents/Codex/BalanceBot-Board-Backups/mini-p5-pcVfGS/micropython-1.29-flash.bin`. Collect any on-board logs before restoring the full flash image. After a successful bench run, follow the [firmware build and flash instructions](../../05%20-%20Firmware/README.md#build-and-flash) and [disarmed verification](../../05%20-%20Firmware/README.md#2-verify-the-c-build-over-usb).
