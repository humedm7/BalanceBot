# MINI P5 firmware plan

Use the [bench test index](../03%20-%20Bench%20Tests/README.md#assembled-bench-status) for the last verified board state and open hardware checks. Commission in MicroPython, then use the C++ Mid controller for powered trials. Both use hardware RMT for STEP and sample the MPU-6050 at 200 Hz. The standalone build and USB collector are implemented. The assembled robot has a bench commissioning record. Verify the firmware over USB before starting powered balance tests. [MicroPython timing](../03%20-%20Bench%20Tests/Controller%20Timing/2026-11-28-nano-step-scheduling/README.md) · [C++ USB timing](../03%20-%20Bench%20Tests/Controller%20Timing/2026-12-04-lqr-usb/README.md)

## 1. Commission in MicroPython

Follow the [guided bench procedure](../03%20-%20Bench%20Tests/Commissioning/README.md). It checks the mounted IMU, measures the upright and flat poses and gyro bias, replays the filter against the measured tilts, and records each wheel’s forward direction.

A successful run writes [robot_config.h](MiniP5Lqr/robot_config.h). The C++ build reads that file at compile time and validates its contents on every boot. A pending or invalid config leaves powered balance disabled. The [simulation export](MiniP5Lqr/profiles.h) supplies both PD and LQR coefficients and the common command bounds. The assembled config selects LQR and uses **+2.0°** from the calibrated chassis vertical, which is also the Mid model’s nominal trim. To select PD or restore LQR using the same measured hardware config, regenerate the header from the accepted record and rebuild.

```sh
~/miniconda3/envs/py313/bin/python "03 - Bench Tests/Commissioning/commission.py" \
  --export-config "03 - Bench Tests/Commissioning/2026-12-04T231241492850Z/measurements.json" --controller PD
```

Keep the config for gain updates and routine firmware uploads. For hardware changes, follow the [recommissioning instructions](../03%20-%20Bench%20Tests/Commissioning/README.md#reuse-or-replace-the-config). The USB tool checks the calibration ID, selected controller and the exported profile fingerprint against the running board.

## 2. Verify the C++ build over USB

Leave the motor battery off and follow the [build and flash instructions](#build-and-flash). If the dashboard is open, choose **Disconnect** in its USB dialog to release the port. Then run these checks from the BalanceBot folder.

```sh
~/miniconda3/envs/py313/bin/python "03 - Bench Tests/Balance Tuning/mini_p5_usb.py" --verify
~/miniconda3/envs/py313/bin/python "03 - Bench Tests/Balance Tuning/mini_p5_usb.py" --preview
```

Hold the chassis stationary for `--verify`. It reports the config ID and onboard log capacity and checks sensor identity, gravity, IMU freshness, STEP/DIR, DIS, timing and stale-IMU shutdown. Use `--signals-only` for a Nano pin check with the IMU disconnected.

On the first C++ upload from MicroPython, the log partition may still contain the old MicroPython filesystem. If verification reports unavailable storage on that first upload, rerun with `--verify --init-logs` and confirm the one-time format with the motor battery off. Routine controller uploads preserve the log partition.

During `--preview`, slowly pitch forward and backward by hand. For a steady lean just beyond trim, positive pitch error should request positive wheel acceleration and negative error should request negative wheel acceleration. Compare upright and tilt readings with the measurements from the bench run. These USB checks inhibit the lift gesture while the tool is running. After they exit, leave the robot flat for a fresh hold before lifting.

To watch the wheel response on a stand, secure the chassis upright with both wheels clear before switching on motor power. Disconnect the dashboard from USB and run the command below. Slowly tilt forward and backward near trim. The test shows the correction near rest without axle travel feedback. The test runs until you press Ctrl+C, the robot tilts **45°** from trim, or a USB, IMU, or STEP fault occurs. It uses the same motor speed bound as standalone balance.

```sh
~/miniconda3/envs/py313/bin/python "03 - Bench Tests/Balance Tuning/mini_p5_usb.py" --tilt-wheels
```

## 3. Start standalone balancing

Before using battery-only startup, verify both DIS inputs at power-up and reset with the Nano and drivers powered together. Keep the floor clear and the battery switch within reach. [DIS reset check](../02%20-%20Circuit/README.md#verify-driver-disable-at-reset)

1. **Set it down and power it on.** Let it rest on its front or back for about **1 second** with the motors disabled.
2. **Lift it onto its wheels at a comfortable speed.** Ease into upright and support it until the motors engage. The controller looks for pitch within **3° of trim** and spin at or below **40°/s** for **50 ms** near upright. The accelerometer and filtered pitch must agree within **3°**. These timing and rate checks do not apply to the middle of the lift. Brief bad samples suspend engagement and keep the completed flat hold.
3. **Release gently and film the run.** It keeps balancing while upright and healthy. There’s no fixed run duration and USB is optional. A filtered pitch error of **45°** or more in either direction from trim disables both drivers. The accelerometer measures up to ±4 g. If an impact saturates it during balance, the pitch filter uses the gyro for that sample. Stale IMU, STEP faults and missed control deadlines can also disable the drivers. For an intentional stop, support it and lower it past the cutoff while leaving power on for log saving.
4. **Set it down to go again.** After a fall or reset, give it another second on the ground before lifting. This works with USB, Bluetooth, or no remote connected. If a STEP transmit deadline was missed, the controller waits for the outstanding pulses to finish and verifies their counts before it can re-arm. A STEP readback mismatch requires a reboot with the motor battery off.

The control loop targets **200 Hz** and limits the command to about **2,400 STEP/s**. Full forward or reverse input requests **0.13 m/s** with a smooth acceleration ramp capped at **0.23 m/s²**. The balance controller can momentarily command faster wheel motion to catch the chassis. For the first floor run, keep a hand ready to catch the chassis and confirm both wheels move under the lean as you release. Compare physical axle travel with the STEP-based estimate in the log. [Control and shutdown logic](MiniP5Lqr/MiniP5Lqr.ino) · [Balance records](../03%20-%20Bench%20Tests/Balance%20Tuning/README.md)

Remote forward and reverse commands use a gradual acceleration ramp with a modeled lean target during acceleration and braking. Steering follows the observed orientation of the assembled robot. The drive timeout ramps the translation reference back to zero if commands stop arriving.

## Record and collect runs

The dashboard automatically collects completed runs while the Nano is idle over USB or Bluetooth. To collect from a terminal over USB, disconnect the dashboard and run the command below from the BalanceBot folder. Add `--once` to drain the queue and exit. [BalanceBot Dashboard](../06%20-%20Dashboard/README.md)

```sh
~/miniconda3/envs/py313/bin/python "03 - Bench Tests/Balance Tuning/mini_p5_usb.py" \
  --collect "03 - Bench Tests/Balance Tuning"
```

The collector creates a folder per run with the raw binary, a CSV and the config ID and stop reason. It verifies length and checksum before telling the Nano to clear the file. If the USB connection is interrupted, the collector retries after reconnecting. Collection pauses while the motors are engaged. Save side-view video alongside the run.

A run starts when balance engages. The Nano gives it one ID shared by USB, Bluetooth, and the onboard recorder. Each stream includes the accepted forward and turn inputs as signed thousandths of full travel. Zero indicates a centered or expired request. The Nano retains the last **30 seconds** of telemetry in a rolling buffer at 200 Hz (25 Hz if it must use internal RAM). After a fall or intentional stop, it saves the buffer to LittleFS with the drivers disabled. If a new recording would consume the last **256 KiB** of flash, the board skips that recording and preserves the older runs. Reconnect by USB or Bluetooth to copy and clear the queue.

Use **Connection → Save and restart** over USB or run `mini_p5_usb.py --reset` to finish the run before rebooting. If the RST button or sudden power loss interrupts a run, any live samples already stored on the receiving dashboard survive. A battery-only run interrupted before its flash save requires the optional **3.3 V CY15B104Q 4-Mbit SPI FRAM** for recovery. Connect it to the Nano’s 3V3, GND, D10/CS, D11/MOSI, D12/MISO and D13/SCK, with the module’s HOLD and WP inactive. The USB diagnostic `log fram` reports whether the device was detected. The controller queues FRAM writes for a separate task and recovers committed samples on boot. With the current board, lower the chassis past the fall cutoff and allow time to save before switching the battery off. [FRAM datasheet](https://www.infineon.com/assets/row/public/documents/10/49/infineon-cy15b104q-4-mbit-512-k-8-serial-spi-f-ram-datasheet-en.pdf)

## Build and flash

The project uses Arduino ESP32 Nano toolchain `espressif:esp32@3.3.5` and ESP-IDF I²C, RMT and PCNT APIs. Select Hardware CDC, GPIO pin numbering and the SPIFFS partition scheme. The log recorder mounts that data partition as LittleFS. The LQR gains and 11 V torque-envelope lookup come from the simulator. After accepting a new calibration, run `python "04 - Simulation/tools/import_commissioning.py"`. After changing the calibration or controller inputs, regenerate `profiles.h` by running `export_lqr.py` without `--check` before the checks below.

```sh
~/miniconda3/envs/py313/bin/python -B "05 - Firmware/export_lqr.py" --check
~/miniconda3/envs/py313/bin/python -B "05 - Firmware/verify_control.py"
"/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli" \
  compile --fqbn espressif:esp32:nano_nora:PinNumbers=byGPIONumber,USBMode=hwcdc,PartitionScheme=spiffs \
  --build-path /tmp/balancebot-mini-p5-build "05 - Firmware/MiniP5Lqr"
```

With the battery off, use the Nano's serial loader. From the BalanceBot folder on this Mac, set `port` to the Nano’s USB serial port and use the matching build files.

```sh
port=/dev/cu.usbmodem143101
build=/tmp/balancebot-mini-p5-build
~/miniconda3/envs/py313/bin/esptool --chip esp32s3 --port "$port" \
  --before usb-reset --after watchdog-reset write-flash \
  --flash-mode dio --flash-freq 80m --flash-size 16MB \
  0x0 "$build/MiniP5Lqr.ino.bootloader.bin" \
  0x8000 "$build/MiniP5Lqr.ino.partitions.bin" \
  0xe000 "$HOME/Documents/Arduino/hardware/espressif/esp32/tools/partitions/boot_app0.bin" \
  0x10000 "$build/MiniP5Lqr.ino.bin"
```

If automatic USB reset fails while the Nano is running MicroPython, use `mpremote connect "$port" resume exec 'import machine; machine.bootloader()'`, then repeat the write with `--before no-reset`. The [bench procedure](../03%20-%20Bench%20Tests/Commissioning/README.md#reuse-or-replace-the-config) gives the MicroPython backup location. [Waveshare flashing guide](https://docs.waveshare.com/ESP32-S3-Nano#firmware-flashing-and-erasing)
