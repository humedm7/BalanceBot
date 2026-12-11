# BalanceBot Dashboard

Double-click the Mac launcher, or run this from the BalanceBot folder. Leave the Terminal window open while using the dashboard. [Open BalanceBot Dashboard.command](Open%20BalanceBot%20Dashboard.command)

```sh
~/miniconda3/envs/py313/bin/python -B "06 - Dashboard/dashboard.py"
```

The dashboard opens at [localhost](http://127.0.0.1:8765). It uses the same Python environment as the bench tools and binds to the Mac’s loopback interface. With no Nano detected, **Live monitor** shows demo data. The library remains available offline.

## Connect and operate the robot

1. Switch the motor battery off and reconnect USB. Run [Install BalanceBot Update.command](Install%20BalanceBot%20Update.command). It installs only the app image and verifies the existing log partition.
2. For wireless use, choose **Connect Bluetooth** and select **BalanceBot**. Current firmware connects without a pairing PIN. The PIN button is for earlier firmware.
3. On the floor, power the robot flat, wait about 1 second, and lift it into balance before using **Remote control**. Ease into upright and support it until the motors engage. After a fall, set it down for another second and lift it again. Up and down drive forward and back. Left and right steer, or spin when stationary. The touch joystick combines both axes. Releasing the input or losing the connection returns the speed targets to zero.

Open the [private phone dashboard](https://balancebot-mini-p5-control.humedm.chatgpt.site) in Chrome on Android or a browser with Web Bluetooth support on iPhone, such as Bluefy. Choose **Connect Bluetooth** and keep the control page in the foreground. Use one controller at a time. The Mac needs no Wi-Fi connection to the robot. The phone needs internet to load the private Site and talks directly to the robot over Bluetooth afterward.

Support the robot before choosing **Stop & save run** in Live monitor or Remote control. This disables the drivers and closes the recording.

Both dashboards have **Live monitor**, **Simulator**, **Remote control**, and **Run library** in the same navigation. The connection stays open when switching views. During a run, the receiving dashboard saves the live stream in the background. When the robot is idle, it transfers the higher-rate onboard recording under the same run ID. The Mac clears the Nano copy after verifying the saved disk file. The phone clears it after the shared Site confirms that it has the same full recording. If the phone is offline, the recording stays on the Nano until it can confirm the upload over a connection. Live and onboard recordings include the forward and turn inputs accepted by the controller.

Recent firmware sends completed files in short Bluetooth bursts. A new balance run pauses the transfer, and the dashboard resumes from the last received byte. If the shared Site already has the full file, the phone can match its SHA-256 to the Nano copy and clear it without downloading it again.

The **Nano transfer queue** lists the recordings still on the robot, the active download and its progress, files waiting for Site sync, and verified files cleared from the Nano. The phone starts the next queued download while an earlier file waits for its Site confirmation. A new balance run pauses Bluetooth downloads while uploads already underway can finish.

The private Site is the shared run library. Sign into it on any device to replay runs and download CSVs. The Mac uploads its existing Nano recordings and older USB trials automatically. The Site uploads recordings already saved in the current browser the next time you open it. If a different browser contains older runs, open the Site in that browser once to sync them. Local recordings and `.bbruns` import and export remain available as backups.

For a new Mac, configure the Site's owner service credential once with `python "06 - Dashboard/cloud_archive.py" --configure`. The prompt hides the value and stores it in a user-only file under `~/Library/Application Support/BalanceBot`. The dashboard connects to that Site in a background thread. `--no-cloud` enables local-only operation.

## Download recordings without opening the dashboard

On the configured Mac, the `com.balancebot.run-sync` login agent downloads missing recordings from the private Site into the Mac’s selected Bench Tests folder. It runs once at login. To refresh during an existing session, run this from the checkout:

```sh
~/miniconda3/envs/py313/bin/python -B "06 - Dashboard/cloud_archive.py" --pull "03 - Bench Tests/Balance Tuning"
```

The Mac needs internet and the configured Site credential for this download. The robot can be unplugged. Git pulls project code. Run files are excluded from Git.

## Build and deploy the Site

From the repo root, with Node dependencies for the simulator and the simulation Python requirements installed, run:

```sh
python '04 - Simulation/tools/build_site.py'
python '06 - Dashboard/Phone Site/build.py'
node '06 - Dashboard/Phone Site/worker/verify.mjs'
```

The Sites deployment packages the Worker in `Phone Site/dist`, the storage bindings in `.openai/hosting.json`, and the SQL migrations in `drizzle`. The GitHub repo contains the build source. The owner-only Site provides the production endpoint at `/api/cloud/runs`. It uses D1 for metadata and private R2 storage for the recordings. Browser uploads use the signed-in Site session. The Mac uses Sites service access. Neither credential belongs in Git.

The [simulator check](../05%20-%20Firmware/verify_remote.py) uses the production drive reference with the planar model. It checks forward and reverse tracking and stopping. The host test checks spin direction, steering headroom and the command timeout. Real steering, Bluetooth radio timing during balance, and iPhone pairing still need hardware checks.

## Bench and firmware use

- **MicroPython on the bench.** Plug in USB with the motor battery off. Open **Connect USB** and choose **Start IMU monitor** once the port is detected. The MPU-6050 streams acceleration, angular velocity, and die temperature from a temporary script in RAM. Hold the chassis upright and choose **Set upright zero** under Attitude to view the approximate commissioning pitch. Forward tilt is positive. The [commissioning angle view](http://127.0.0.1:8765/?commission) enlarges the reading and shows when the capture starts. The monitor holds the motor drivers disabled. [Bench tests](../03%20-%20Bench%20Tests/README.md)
- **Controller firmware.** Connect USB to view live attitude, sensor axes, temperatures, and driver state. The **Actuators** panel animates the left and right wheels from STEP counts and shows estimated RPM, direction, and DIR output. Use **Drive** to graph signed wheel speed over time. These views show STEP output and estimated motion from 1,600 steps per revolution. The dashboard also reads earlier builds’ live streams. Live die temperatures require the current C++ build, and older runs retain any temperatures already recorded in their CSV. Balance engagement remains the [flat-to-upright sequence](../05%20-%20Firmware/README.md#3-start-standalone-balancing).
- **Run library.** The dashboard reads IMU and commissioning captures in their original bench folders and adds controller runs downloaded from the Nano. Local captures in `Balance Tuning/USB Trials` are also available in the library. Open a capture to see its name above the playback controls, change signal channels, or download its CSV. In **Live monitor**, the download icon saves the samples currently buffered by the dashboard. Use **Import CSV** to inspect that file or another BalanceBot capture during the browser session. [Bench data sources](../03%20-%20Bench%20Tests/README.md#commission-the-assembled-robot)
- **Sync runs.** Live-only Mac recordings use `live.csv`. A verified Nano recording adds `run.bbr`, `run.json`, and `telemetry.csv` in the same run folder, and becomes the default playback source. [Balance Tuning records](../03%20-%20Bench%20Tests/Balance%20Tuning/README.md)

Choose **Disconnect** in the USB dialog to release the port before commissioning, running other serial tools, or flashing firmware.

Use `--port /dev/cu.usbmodem…` to launch with an explicit port, `--runs DIRECTORY` to point at another controller-run directory, or `--no-open` to start without opening the browser. The Mac launcher reads an optional absolute run directory from `~/Library/Application Support/BalanceBot/run-directory`.
