# StepperOnline 17HS19-2004S1 NEMA 17 stepper motor

[Installed STEP](CAD/installed.step) · [Dimension register](specs.json)

The builder confirmed both installed motor labels read StepperOnline 17HS19-2004S1. The STEP uses the existing R14 reference model labeled StepperOnline 17HS19-2004S1, normalized with the raised motor boss at Z = 0 and shaft pointing toward +Z. The shaft diameter is 5 mm. The reference CAD has a 2 mm boss height and 22 mm shaft projection from that boss. Motor mass is approximately 350 g each as reported. The vendor lists 390 g, while the hardware mass ledger uses the reported estimate of approximately 350 g per installed assembly.

The vendor specifies 0.59 N·m holding torque at a rated 2.0 A per phase, 1.6 Ω per phase at 25 °C, 3.0 mH per phase at 1 kHz, 82 g·cm² rotor inertia, and 1.8° per full step. The [Rev C circuit](../../../02%20-%20Circuit/README.md#byu-psc-carrier-v25) uses a nominal 1.5 A phase-current limit and 1/8 stepping. Loaded torque at that setting and the installed supply voltage remains unmeasured. The datasheet pairs black/green for phase A and red/blue for phase B and lists a 2.54 mm four-position Harwin housing. Use the datasheet pinout when checking the installed connector and windings.

- [Manufacturer specifications](https://www.omc-stepperonline.com/nema-17-bipolar-59ncm-84oz-in-2a-42x48mm-4-wires-w-1m-cable-connector-17hs19-2004s1)
- [Manufacturer datasheet (PDF)](References/17HS19-2004S1_Full_Datasheet.pdf)
- [Manufacturer pullout-curve PDF](References/17HS19-2004S1_Torque_Curve.pdf)
- [As-built motor/wheel photo](../../Images/assembled_motor_wheel.jpeg)
- [Motor leads and connector](../motor_wire_assembly/README.md)
- [Two-wheel bench results and winding readings](../../../03%20-%20Bench%20Tests/Stepper%20Signals/2026-11-30-two-wheel-powered-bench/README.md)
- [Motor parameters and torque calculation](../../../04%20-%20Simulation/MODEL.md#motor-drive-and-torque)
