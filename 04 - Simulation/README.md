# MINI P5 simulation

Run the simulator locally using the commands below to load the HW-123 assembly and model. It compares **PD balance** with **LQR balance and position hold** using the same nonlinear plant and sampled sensor model. The viewer offers an interactive 3D view and an animated CAD side view that also works without WebGL. It animates the current CAD assembly from the solver's axle height, body pitch and individual wheel angles. The live simulator starts from tilt release, supported startup or an experimental floor self-right attempt. You can push the robot or switch controllers while it is running.

- [Controller design and dynamics](MODEL.md) · [Motor drive and torque assumptions](MODEL.md#motor-drive-and-torque)
- [Simulation qualification](results/README.md) and [complete case data](results/qualification.json)
- [Earlier simulation release and controllers](Archive/README.md)
- [Assembled robot commissioning](../03%20-%20Bench%20Tests/Commissioning/README.md) · [C++ firmware and standalone start sequence](../05%20-%20Firmware/README.md)

## Live controls

The physics targets wall-clock pace in the foreground. A slower device may advance the more costly floor contact model below that pace. The initial pose is available while the browser warms the solver. **Play** starts or resumes the run. **Pause** holds the clock and state. **Reset** returns to the selected starting conditions at time zero. Changing a starting condition prepares a fresh run for Play.

The two push buttons apply a 120 ms horizontal force at chassis height. The default 0.8 N push is a recovery test for the nominal Mid LQR setup. A 2.5 N push can reach the 2,400 STEP/s limit and cause a fall. Switch controllers with the radio buttons. Both the drive and the IMU estimate keep their state through the switch. Switching to LQR captures the current estimated axle position as the hold target. A floor launch continues balancing after upright capture. A fall, travel limit or unsuccessful launch stops the run until reset.

The live plots retain the last 12 seconds. CSV export includes the last two minutes of the current run, including controller changes and applied force.

## Mass and battery height

The [FreeCAD assembly](../01%20-%20Hardware/CAD/MINI-P5-Complete-Assembly.FCStd) supplies the geometry, including the HW-123 in the middle-right vertical slot. The [hardware ledger](../01%20-%20Hardware/mass_properties.csv) supplies 1,221.11 g of motors, wheels, pack, harness and boards. This includes the provisional 1.6 g HW-123 module mass. The PETG chassis adds 148.47 g at 66% effective solid volume, including approximately 44.0 g for the four rails. Estimated mass before extra installation hardware is **1.36958 kg**.

The default total is **1.39158 kg** with an estimated 22 g for holder screws, inserts, other fasteners, extra jumpers and ties. The sweep covers 0–35 g of extras and varies where that mass is placed. The battery and switch shift with the selected rails.

| Mount | Offset from Low | Whole CAD CoM above axle¹ | Simulated body CoM above axle² | Body pitch inertia about axle² | Trim² |
|---|---:|---:|---:|---:|---:|
| Low | 0 mm | 42.5 mm | 44.9 mm | 0.006992 kg m² | +0.72° |
| Mid | 12 mm | 46.7 mm | 49.2 mm | 0.008161 kg m² | +2.00°³ |
| High | 24 mm | 50.7 mm | 53.3 mm | 0.009427 kg m² | +0.61° |

¹ Includes the wheels and excludes the 22 g allowance. ² Uses the default 22 g allowance and models the wheels separately. ³ The Mid fore-aft CoM is fitted to the operator-measured +2° balance point. Other mounts use CAD trim estimates.

The [CAD extraction](tools/extract_cad.py) reads the chassis mass property from the assembly and integrates signed tetrahedra for component centroids and inertia. Each ledger mass is distributed over its component's modeled volume. The MPU-6050 chip center supplies the accelerometer lever arm. The assembled result depends on the actual print, wiring and battery location. The [mass export](engine/data/cad/p5.json) includes the 3D centroids, inertia and source hashes.

## Hardware sources and assumptions

| Input | Configuration and evidence |
|---|---|
| Motors and drive | Two 17HS19-2004S1 steppers with Rev C MP6500 carriers, 1.5 A/phase nominal, 1/8 microstep and 1,600 STEP pulses per revolution. The simulator distinguishes emitted STEP pulses, commanded motion and physical rotation. |
| Supply and winding | 11 V before modeled sag, based on about 11 V reported at the powered PSC boards at idle. Use 1.6 Ω and 3 mH nominal. Resistance stress reaches the conditional 1.4 Ω bench estimate. Loaded pack impedance, loaded torque and protection thresholds remain model assumptions. |
| Wheels and contact | The nominal 90 mm tire diameter sets the 45 mm rolling radius. Contact can slip. Positive pitch tips the top toward forward X. The motors have separate STEP histories and react against the chassis. A planar model omits steering, cross-slope and single-wheel impacts. |
| Inertial sensor | The runtime model and firmware use the MPU-6050 at 200 Hz, ±500°/s (65.5 counts/(°/s)) and ±4 g (8,192 counts/g). Clipped accelerometer samples leave pitch updates to the gyro. The model uses noise and bias from commissioning at ±250°/s and ±2 g, with an estimated 4 ms sensor and transport delay. |
| Control and position | The firmware and simulation use a 5 ms control period and the same 2,400 STEP/s command bound. LQR uses emitted STEP counts, motor command history and IMU attitude for odometry. Slip and phase loss can cause true position to diverge. |
| Startup | Supported startup approximates the release from a supported upright pose. The hardware firmware uses saved bench calibration and engages after a flat hold and manual lift. |

[Hardware and CAD](../01%20-%20Hardware/README.md) · [Rev C circuit](../02%20-%20Circuit/README.md) · [Two-wheel power and motion measurements](../03%20-%20Bench%20Tests/Stepper%20Signals/2026-11-30-two-wheel-powered-bench/README.md) · [MPU-6050 specifications and sources](../01%20-%20Hardware/Components/imu/README.md)

The assembled unloaded sweep reached a 3,200 STEP/s command. Physical speed was not measured independently of STEP rate. Upright simulation and firmware both cap commands at 2,400 STEP/s. Experimental floor self-righting has a separate simulated kick and is outside the verified hardware envelope. The live simulator uses the two-phase winding-current model. The historical 24 V, 2 A, half-step pullout fit helps limit controller commands. [Assembled sweep](../03%20-%20Bench%20Tests/Stepper%20Signals/2026-12-04-assembled-wheel-bench/README.md) · [Motor model and validation limits](MODEL.md#motor-drive-and-torque)

## Run locally

Run these from 04 - Simulation with Python and Node.js available.

```sh
python -m pip install -r requirements.txt
npm ci --prefix site
python tools/build_site.py
python -m http.server 8754 --directory site/dist
```

Open [localhost:8754](http://localhost:8754). The build checks the firmware profile against the Python model before bundling the LQR gains and floor resting poses. The browser exercises stationary balance and disturbance rejection in one plane. The firmware remote verification exercises the forward and reverse ramp against the planar model. The browser loads Pyodide and NumPy once per tab and uses those constants while advancing the same solver used by the command line. Run `python tools/check_live.py` to check the streaming behavior and its agreement with the batch solver.

```sh
cd engine
python -m balancebot.workbench --controller LQR --scenario startup --battery mid --amount 2 --out startup.json
```

After accepting a new assembled calibration, run `python tools/import_commissioning.py`. It reads the firmware-selected commissioning record and the matching stationary capture, then generates [the calibrated model input](engine/data/assembled.json). From the project root, run `python "05 - Firmware/export_lqr.py"` to regenerate the firmware profile header from the same simulation defaults.

After changing the assembly, [rebuild its HTML viewer](../01%20-%20Hardware/CAD/README.md#complete-assembly), then run `python tools/extract_cad.py` to regenerate the mass properties and simulator mesh. Run `python tools/qualify.py` for the math checks and matched sweeps, and `python tools/qualify_startup.py` for the startup follow-up.
