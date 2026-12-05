# BalanceBot MINI P5 circuit

The MINI P5 uses a Bioenno BLF-1203AB battery and switch harness, two purple BYU PSC V2.5 carrier boards with red Pololu MP6500 digital-current-control driver modules marked **MD33B / 0J11019**, a Waveshare ESP32-S3-Nano, and an HW-123 GY-521 MPU-6050 IMU. See the [hardware bill of materials](../01%20-%20Hardware/README.md) for part numbers, photos, and CAD.

Revision C shows the assembled harness and the added R1 pull-up. Confirm the installed connections against the diagram before powering the robot.

See the [assembly routing notes](../01%20-%20Hardware/CAD/README.md#complete-assembly) for battery lead placement around the revised holders.

## Revision C wiring

![BalanceBot MINI P5 wiring diagram, Revision C](BalanceBot-MINI-P5-Wiring-Diagram-Rev-C.svg)

[Open the full-size SVG](BalanceBot-MINI-P5-Wiring-Diagram-Rev-C.svg)

| Connection | Revision C endpoints |
|---|---|
| Switched power | Battery discharge positive → inline fuse → switch → both PSC `+` terminals and Nano `VIN`. |
| Common ground | Battery discharge return, both PSC `−` terminals and control-header `GND` pins, Nano `GND`, and IMU `GND`. |
| Charge lead | Dedicated battery charging connection. See the [external charger record](../01%20-%20Hardware/Components/battery_charger/README.md) for label and catalog ratings. |
| IMU power and I²C | Nano `3V3` → IMU `VCC`, `A4` / GPIO11 → `SDA`, and `A5` / GPIO12 → `SCL`. |
| Left driver | Nano `D2` / GPIO5 → `STP` and `D3` / GPIO6 → `DIR`. |
| Right driver | Nano `D4` / GPIO7 → `STP` and `D5` / GPIO8 → `DIR`. |
| Shared disable | Nano `D6` / GPIO9 → `DIS` on both carriers. R1 is **4.7 kΩ** from Nano `3V3` to that shared net. High DIS disables both drivers. |
| Motor outputs | Each carrier’s `MOTOR` header connects to its own stepper. Rev C shows `B2`, `B1`, `A2`, `A1` left to right in the component-side view. Verify the header order and coil pairs against the hardware. |

The HW-123 VCC supply branches directly from Nano 3V3. R1 connects 3V3 to the shared D6/DIS line. Leave XDA, XCL and INT open. With the module's AD0 pulled low, expect address `0x68` and register `0x75` to read `0x68`. AD0 high selects bus address `0x69`. The installed board responded at `0x68` and passed the mounted axis and filter checks. [HW-123 specifications](../01%20-%20Hardware/Components/imu/README.md) · [Assembled calibration](../03%20-%20Bench%20Tests/Commissioning/2026-12-04T231241492850Z/measurements.json)

## Power and connections

Bioenno specifies 10–14.6 V open circuit. This is within the Nano’s 6–21 V external supply range, the 7–30 V range printed on the purple V2.5 PCB, and the 7–18 V input range given in the PSC operating guide for its regulated 5 V circuit. The switch-harness photo shows no visible inline fuse. Rev C shows where the fuse belongs in the intended harness. [Battery manual](../01%20-%20Hardware/Components/battery/References/BLF-1203AB-user-manual.pdf) · [Switch photo](../01%20-%20Hardware/Components/switch_harness/Images/switch_harness_tape.jpeg) · [Waveshare specifications](https://docs.waveshare.com/ESP32-S3-Nano) · [PSC operating guide](https://psc.byu.edu/pololu-mp65-motor-driver)

The [Nano pinout](../01%20-%20Hardware/Components/nano/Images/waveshare-pinout.webp) identifies the Nano terminals. Match the labels printed on the IMU when connecting its single header. The black/green and red/blue coil groupings agree with the [installed motor model’s datasheet](../01%20-%20Hardware/Components/motor/References/17HS19-2004S1_Full_Datasheet.pdf).

Use the [bench test index](../03%20-%20Bench%20Tests/README.md) for signal checks and assembled wheel evidence. The [guided MicroPython commissioning procedure](../03%20-%20Bench%20Tests/Commissioning/README.md) uses those checks before writing the controller config.

## BYU PSC carrier V2.5

With the board upright and the screw terminal at the lower right, the four-position control header reads **STP, DIR, DIS, GND** from left to right. `STP` is the driver’s STEP input. The red module seats with its pin names aligned to the purple carrier markings. BYU shows the power terminal as `+` on the left and `−` on the right in that same view. Match the board labels before applying power. The carrier supplies its own 5 V circuitry. Keep its 5 V nodes off the Nano’s 3.3 V GPIO and IMU rails. [Installed carrier photo](../01%20-%20Hardware/Components/purple_carrier/Images/purple_carrier_view_01.jpeg) · [BYU carrier guide, page 1](../01%20-%20Hardware/Components/purple_carrier/References/BYU-PSC-MP6500.pdf)

| DIP 1 | DIP 2 | Microstep bank | Amperage bank, nominal phase-current limit |
|---|---|---|---:|
| OFF | OFF | Full step | 0.5 A |
| ON | OFF | 1/2 step | 1.0 A |
| OFF | ON | 1/4 step | 1.5 A |
| ON | ON | 1/8 step | 2.0 A |

**Selected settings for both carriers:** Set the MICROSTEP bank to ON / ON for **1/8 step** and the AMPERAGE bank to OFF / ON for **1.5 A per phase**. Configure the firmware for 1/8 microstepping. The AMPERAGE bank can be changed to ON / ON for **2.0 A per phase** if needed, subject to the installed motor’s current rating and adequate driver cooling. The listed current settings are phase-current limits. Pololu specifies extra cooling above approximately 1.5 A continuous per phase for the red module. The simulation’s current and microstep settings are modeling inputs. [BYU switch tables](../01%20-%20Hardware/Components/purple_carrier/References/BYU-PSC-MP6500.pdf) · [Pololu MP6500 operating notes](https://www.pololu.com/product/2968)

## Before powering the motor circuit

1. With the battery disconnected, trace the switch, polarity, Nano VIN feed, and return paths. Confirm whether the inline fuse shown in Rev C is installed. [Battery manual](../01%20-%20Hardware/Components/battery/References/BLF-1203AB-user-manual.pdf) · [Pololu power and motor connections](https://www.pololu.com/product/2968)
2. Confirm the motor-header order and coil pairing. Use a meter if the motor leads or harness pinout are uncertain. Connect or disconnect motor plugs with driver power off.
3. For an unloaded bench repeat, secure both motors with their wheels free, initialize both STEP lines low and DIS high, then explicitly enable the drivers for the low-speed test. Confirm the Rev C pin assignments and microstep settings before commanding motion. [Waveshare Nano pinout](../01%20-%20Hardware/Components/nano/Images/waveshare-pinout.webp)

## Verify driver disable at reset

R1 is installed. D6 read high in **40 of 40** USB-only samples with the Nano pin set to input and its internal pull-up off. The earlier **0.017 V** reset measurement predates R1. [Original reset measurements](../03%20-%20Bench%20Tests/Stepper%20Signals/2026-11-30-two-wheel-powered-bench/README.md#multimeter-and-startup-checks)

With the battery off and the Nano powered by USB, probe **DIS relative to signal GND at each carrier** while pressing Nano RST. Expect about **3.3 V**. Use a scope to confirm neither input drops below the MP6500’s **2.1 V** high threshold during reset. For powered USB bench tests, establish the 3.3 V rail and verify DIS high before switching on the motor battery. Check the complete rail ramp separately before using battery-only startup. [BYU PSC operating guide](https://psc.byu.edu/pololu-mp65-motor-driver#page=1) · [MP6500 electrical characteristics](https://www.pololu.com/file/0J1447/MP6500_r1.0.pdf#page=4)

## Component references

- [Purple BYU PSC carrier](../01%20-%20Hardware/Components/purple_carrier/README.md) and [red Pololu MP6500 driver](../01%20-%20Hardware/Components/red_driver/README.md)
- [Waveshare Nano](../01%20-%20Hardware/Components/nano/README.md) and [HW-123 IMU](../01%20-%20Hardware/Components/imu/README.md)
- [Battery and leads](../01%20-%20Hardware/Components/battery/README.md), [switch harness](../01%20-%20Hardware/Components/switch_harness/README.md), and [external charger](../01%20-%20Hardware/Components/battery_charger/README.md)
- [Stepper motors](../01%20-%20Hardware/Components/motor/README.md) and [motor connectors](../01%20-%20Hardware/Components/motor_wire_assembly/README.md)

The [simulation motor model](../04%20-%20Simulation/MODEL.md#motor-drive-and-torque) uses the Rev C phase-current limit and microstep setting. Simulated startup assumes a disabled pre-arm interval.
