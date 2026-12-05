# BalanceBot MINI P5 hardware

This library documents the MINI P5 stepper hardware. The November 24, 2026 measurements are the baseline for the component models and mass ledger. The [measurement index](components.json) points to each component's `specs.json` and defines the provenance tags. The HW-123 uses its supplied STEP and a provisional module mass. CAD dimensions are in millimeters.

## Bill of materials

| Component | Qty | Installed mass |
|---|---:|---|
| [Waveshare ESP32-S3-Nano, SKU 26745](Components/nano/README.md) | 1 | 5.45202 g with headers |
| [HW-123 GY-521 MPU-6050](Components/imu/README.md) | 1 | 1.6 g estimated installed |
| [BYU PSC MP6500 carrier V2.5](Components/purple_carrier/README.md) | 2 | 11.02755 and 10.88448 g |
| [Pololu MP6500 digital-current-control driver, MD33B / 0J11019](Components/red_driver/README.md) | 2 | 2.447 and 2.57055 g with pins |
| [Bioenno BLF-1203AB LiFePO₄ pack](Components/battery/README.md) | 1 | 400 g with both attached leads |
| [Battery power lead](Components/battery_power_lead/README.md) | 1 | Included in battery |
| [Battery charging lead](Components/battery_charge_lead/README.md) | 1 | Included in battery |
| [Separate switch harness](Components/switch_harness/README.md) | 1 | 31.00601 g |
| [StepperOnline 17HS19-2004S1 NEMA 17 stepper](Components/motor/README.md) | 2 | Approximately 350 g each |
| [Motor leads and four-contact connectors](Components/motor_wire_assembly/README.md) | 2 | Included provisionally in motor scope |
| [Pololu W3D06A 90 × 10 mm wheels, #1435 black](Components/wheel/README.md) | 2 | 27.933 and 28.192 g with hubs and fasteners |
| [Printed split-clamp hub](Components/wheel_hub/README.md) | 2 | Included in wheel assembly |
| [Printed chassis parts and mounting hardware](Chassis/README.md) | See print bill | Outside this subtotal |

The [external battery charger](Components/battery_charger/README.md) has its own label and specifications. Use the [Revision C wiring guide](../02%20-%20Circuit/README.md) for connections and DIP settings, and the [bench test index](../03%20-%20Bench%20Tests/README.md) for electrical measurements and verified motor response.

The [mass ledger](mass_properties.csv) totals **1.22111261 kg** before chassis and extra hardware. The digits reflect the input arithmetic. The [complete assembly](CAD/README.md#complete-assembly) adds approximately **0.14847 kg** of printed chassis, giving **1.36958 kg** before the loose fasteners and padding. The 90 mm wheels have a **45 mm nominal radius**. The effective rolling radius under load remains a measurement for the assembled robot.

## CAD and evidence

- [Complete MINI P5 assembly](CAD/README.md#complete-assembly) combines the revised holders with the released chassis and includes three battery heights and mass properties. [Offline 3D viewer](CAD/BalanceBot-Assembly-Viewer.html)
- [Battery holder print ZIP](Chassis/BalanceBot-MINI-P5-Battery-Holders-Print.zip) includes both holder sets for the existing chassis. The [chassis guide](Chassis/README.md) gives the print quantities and mounting rows.
- [Local interface studies](Interfaces/README.md) cover the motor/hub/wheel, driver stack, and battery exit. The hub is screwed tight to the wheel and is part of the installed wheel assembly.
- [CAD rebuild and checks](CAD/README.md) explains the FreeCAD workflow. Use the named STEP in each component README for layout.
- [Source archive and vendor manifest](Sources/README.md) record where the measurements, images, vendor files, and attributions came from.
- [Current simulation inputs](../04%20-%20Simulation/README.md#hardware-sources-and-assumptions) link the current motor, CAD and bench records. The [chassis source release](Sources/Released%20P5%20Chassis/README.md) supplies the reused frame and tray geometry.

The assembled Mid configuration and confirmed forward wheel levels are recorded in the [accepted calibration](../03%20-%20Bench%20Tests/Commissioning/2026-12-04T231241492850Z/measurements.json).
