# Model and controller design

## Coupled mechanics

Let x be axle position and θ be body pitch, positive toward forward travel. With body mass m_b and CAD CoM at (c_x, c_z), the horizontal lever is s = c_x cos θ + c_z sin θ and the vertical lever is h = c_z cos θ − c_x sin θ. At rest on level ground, s = 0 and θ_trim = −atan2(c_x, c_z).

For straight rolling on level ground, the two simultaneous equations are

```text
(M + (J_L + J_R)/r²) ẍ + m_b h θ̈ = (τ_L + τ_R)/r + F_push + F_roll + m_b s θ̇²
m_b h ẍ + J_body,axle θ̈          = m_b g s − τ_L − τ_R + F_push h_push cos(θ)
```

M includes both wheels. The body inertia is about the axle. The two wheel inertias include the motor rotor polar inertia. The ground reaction and per-wheel traction determine when the tires slide. The floor-start integrator also advances axle height with unilateral tire and frame impulses. Surface friction requires a hardware measurement.

## Motor drive and torque

### Hardware inputs

| Quantity | Value used | Basis |
|---|---:|---|
| Motors and output geometry | Two 17HS19-2004S1 motors driving 45 mm-radius wheels directly | Installed motor labels and nominal 90 mm wheel diameter. The effective rolling radius under load is still open. |
| Step angle and driver settings | 1.8° per full step, 1/8 stepping, 1,600 STEP pulses per shaft revolution, nominal 1.5 A phase-current limit | Motor datasheet, Rev C PSC settings and unloaded bench configuration. |
| Winding parameters | 1.6 Ω and 3.0 mH per phase | Vendor nominal values, with ±10% on resistance and ±20% on inductance. The multimeter read 3.3 Ω on each winding with the leads included. Correcting to about 1.4 Ω assumes the reported 1.9 Ω came from a probe-short measurement. |
| Rotor inertia | 8.2 × 10⁻⁶ kg·m² per motor | Vendor value of 82 g·cm². The CAD extraction puts it on the rotating wheel side and removes it from the pitch-body inertia. |
| Holding-torque reference | 0.59 N·m at the vendor's rated 2.0 A per phase | Datasheet holding value. The model uses 0.59/2.0 = 0.295 N·m/A as an effective torque constant and the same numerical value in V·s/rad for back EMF. Both constants are inferred. |
| Supply | 11.0 V reference and 0.16 Ω lumped pack/path resistance | The voltage reference comes from about 11 V measured at both PSC boards at idle. The resistance is a model assumption for sag. |

[Installed motors](../01%20-%20Hardware/Components/motor/README.md) · [Rev C driver settings](../02%20-%20Circuit/README.md#byu-psc-carrier-v25) · [Two-wheel bench record](../03%20-%20Bench%20Tests/Stepper%20Signals/2026-11-30-two-wheel-powered-bench/README.md) · [Motor datasheet](../01%20-%20Hardware/Components/motor/References/17HS19-2004S1_Full_Datasheet.pdf)

### How the two-phase solver produces torque

1. The controller requests relative shaft acceleration. The drive applies acceleration, jerk and speed limits and emits discrete STEP edges. The two motors have separate STEP counts and winding states, with the same speed command in the straight-line model.
2. Each STEP edge advances the commanded electrical field. The driver approximation uses sine and cosine current targets with a 1.5 A amplitude and a nominal 0.38 ms regulator timescale. It integrates `L di/dt = v − R i − e` in each winding. Back EMF depends on the actual shaft speed relative to the chassis. Applied winding voltage is limited to the modeled bus voltage minus 0.35 V of headroom.
3. Torque follows the component of winding current perpendicular to the rotor field. Per motor, the electromagnetic contribution is `torque_scale × Kt × (−sin(φ) iA + cos(φ) iB)`, where φ is the rotor's electrical angle. The solver adds an assumed detent term with 0.007 N·m amplitude and an assumed speed-dependent drag term capped at 0.040 N·m. The model's ideal maximum electromagnetic torque from nominal current near zero speed is **0.443 N·m per motor**, before those terms. Actual modeled torque varies with rotor lag, winding current and speed.
4. Each motor's torque accelerates its wheel and reacts on the chassis in the opposite direction. Tire contact computes the force delivered to the floor and allows wheel slip. Phase-loss telemetry counts crossings of full electrical cycles in the field-to-rotor lag. Each such cycle corresponds to four full mechanical steps, or 32 microsteps at the Rev C setting.

The winding model uses averaged drive voltage. Actual chopper decay, temperature, motor-to-motor variation and loaded phase current are uncharacterized. The battery estimate uses 3 Ah capacity, a 0.55 W auxiliary load and a 7 ms sag response. The simulated protection thresholds are 3 A sustained for about two seconds, 6 A peak and 8 V undervoltage. The battery manual lists 7 A maximum continuous discharge. The solver thresholds are provisional inputs and physical BMS trip behavior remains open. [Two-phase drive source](engine/balancebot/actuators/drive.py) · [Default parameters](engine/balancebot/config.py) · [Battery manual](../01%20-%20Hardware/Components/battery/References/BLF-1203AB-user-manual.pdf)

### Historical envelope and verification limits

The controller reduces its acceleration command using a separate speed-dependent torque envelope. That envelope uses the [vendor pullout curve](../01%20-%20Hardware/Components/motor/References/17HS19-2004S1_Torque_Curve.pdf) recorded at **24 V, 2 A, half step**. The fit accounts for inductance, back EMF, moving torque and a resonance dip, then extrapolates to the Rev C settings. At 11 V and 1.5 A, the envelope gives roughly **0.30 N·m per motor at 60 rpm** and **0.32 N·m at 120 rpm**. These are model estimates used to scale the command. The live two-phase solver calculates delivered torque from winding currents and rotor phase. The reduced actuator option uses the envelope directly in its torque calculation. [Envelope implementation](engine/balancebot/actuators/motor_model.py) · [Fit data](engine/data/motor/fit.json) · [Controller acceleration bound](engine/balancebot/controllers/feedback.py)

Both unloaded wheels followed commands through **120 rpm (3,200 STEP pulses/s)**. The [qualification cases](results/README.md) record the simulated peak pulse rates. Upright simulation and firmware both command up to 9.425 rad/s (90 rpm, 2,400 STEP/s). They interpolate the same torque envelope at a fixed 11 V reference because the Nano has no bus-voltage measurement. The plant still models voltage sag. The experimental floor kick uses 43 rad/s and is outside the hardware envelope. The qualification varies the plant’s effective torque scale, with a separate 80%-torque stress group. The controller and estimator use nominal motor parameters in those sweeps. Loaded shaft torque, pullout speed, tire friction and battery sag remain the key hardware measurements, particularly for floor self-righting.

## Inertial sensor

The HW-123 model assumes the MPU-6050 at 200 Hz using `DLPF_CFG = 2` and `SMPLRT_DIV = 4`. The nominal 94 Hz accelerometer and 98 Hz gyro bandwidths shape the simulated noise. Its amplitude and pitch-axis bias come from the accepted stationary capture, projected onto chassis axes. The signal path approximates the chip filter as about 3 ms of delay and adds an assumed 1 ms for transport. The acceleration model applies the centripetal and tangential terms at the chip's CAD location on the tray. Channels are expressed in robot axes. The mounted axes, gyro bias, and flat pose are recorded in the [assembled calibration](engine/data/assembled.json). [MPU-6050 product specification](https://product.tdk.com/en/search/sensor/mortion-inertial/imu/info?part_no=MPU-6050) · [Register map](https://dfimg.dfrobot.com/enshop/image/data/SEN0142/RM-MPU-6000A.pdf)

## PD balance

```text
u = Kp (θ_est − θ_trim) + Kd q_est
```

The selected gains are Kp = 400 s⁻² and Kd = 40 s⁻¹. The gyro-rate low pass is 19 Hz. Positive lean requests positive shaft acceleration to move the axle under the falling CoM. The controller low-pass filters the measured gyro rate. Position is outside the PD feedback law. The 200 Hz zero-order-hold model has a neutral translation pole at 1 and all remaining PD poles inside the unit circle. PD can leave a persistent change in position after recovering pitch.

## LQR balance and position hold

Linearize the coupled mechanics and average the motor field near upright. The six states are position, velocity, pitch error, pitch rate, commanded relative shaft speed, and phase lag. The mass matrix includes the rolling wheel inertia and the m_b h coupling term. The design uses the matrix exponential for a 5 ms zero-order hold and adds previous acceleration as a seventh state. The control input of the augmented design is the increment of acceleration. The discrete algebraic Riccati equation gives the gain. In the scaled coordinates below, Q = diag(2.0, 0.4, 3, 1, 0.15, 0.025, 0.22) and R = 30. The gyro-rate low pass is 13 Hz.

```text
scale(y) = y / [0.08 m, 0.35 m/s, 0.12 rad, 1.6 rad/s, 12 rad/s, 0.024 rad]
scaled previous acceleration = u_previous / (220 rad/s²)
u = u_previous − (220 rad/s²) K [scaled state error, scaled previous acceleration]
```

The verification checks the analytical Jacobian against a central finite difference of the rigid-body dynamics, the Riccati residual and sampled poles, and lossless mechanical energy and rolling consistency. LQR gains use the modeled chassis and nominal extra mass for each mount, with a fore-aft CoM correction at Mid to reproduce the assembled +2° trim. Perturbing payload, power, traction or IMU timing during a run leaves those gains fixed. The pole calculation assumes unsaturated actuation and exact state estimates. The nonlinear runs test the estimated, quantized and limited implementation.

## Near-zero command

Both controllers use the same near-zero actuator hold. With estimated pitch within 0.48° of trim, rate below 8°/s, and commanded shaft speed below 0.47 rad/s, it slews the motor field to a stop and holds the issued microstep. In LQR, the estimate must also be within 12 mm and 0.04 m/s of the position and velocity references, with the reference stopped. Outside those conditions, the regular control law applies. This reduced repeated microstep crossings near upright in matched tests.

## Startup and handoff

**Supported startup** holds the simulated robot near upright for 0.65 s with the drive disabled so the model can estimate stationary gyro bias. Release coincides with arming and feedback starts from the estimated tilt. LQR holds the release position. PD catches pitch. Tests include releases on both sides, all three mounts and extra mass variation. On hardware, the C++ controller gets gyro bias and axes from the [MicroPython commissioning record](../03%20-%20Bench%20Tests/Commissioning/README.md).

**Floor self-right** starts with the tires and chassis on the ground, then applies a drive-and-reverse sequence. The capture condition uses the estimated angle, approach rate, IMU freshness and specific force. After capture, LQR eases commanded speed to zero and holds the resulting stop location. The floor sweep varies kick timing, resting side, battery mount and friction.
