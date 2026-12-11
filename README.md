# BalanceBot

The assembled MINI P5 uses the Mid battery position, two 17HS19-2004S1 steppers, 90 mm wheels and Rev C wiring with the shared DIS pull-up. Start with the [bench status](03%20-%20Bench%20Tests/README.md#assembled-bench-status) and [guided MicroPython commissioning](03%20-%20Bench%20Tests/Commissioning/README.md). The accepted commissioning record supplies the same +2° trim to the [simulator](04%20-%20Simulation/README.md) and [firmware](05%20-%20Firmware/README.md). After both motor directions were corrected, a powered run stayed armed for 118.6 seconds and the operator reported hands-free balance. [Bench evidence](03%20-%20Bench%20Tests/Balance%20Tuning/USB%20Trials/README.md)

- [01 · Hardware](01%20-%20Hardware/README.md) is the source of truth for the stepper-driven build's bill of materials, installed CAD, dimensions, and reference files. [Battery holder print ZIP](01%20-%20Hardware/Chassis/BalanceBot-MINI-P5-Battery-Holders-Print.zip) · [3D assembly viewer](01%20-%20Hardware/CAD/BalanceBot-Assembly-Viewer.html)
- [02 · Circuit](02%20-%20Circuit/README.md) contains the full wiring diagram, carrier settings and DIS reset check.
- [03 · Bench tests](03%20-%20Bench%20Tests/README.md) contains commissioning, diagnostic scripts and dated measurements.
- [04 · Simulation](04%20-%20Simulation/README.md) covers the assembled Mid LQR baseline, comparison with PD, startup scenarios and qualification results.
- [05 · Firmware](05%20-%20Firmware/README.md) contains the C++ controller, [assembled robot config](05%20-%20Firmware/MiniP5Lqr/robot_config.h), and the [flat-to-upright start sequence](05%20-%20Firmware/README.md#3-start-standalone-balancing).
- [06 · BalanceBot Dashboard](06%20-%20Dashboard/README.md) covers live USB and Bluetooth monitoring, the simulator, remote control, and shared run replay. [Mac launcher](06%20-%20Dashboard/Open%20BalanceBot%20Dashboard.command)
- [07 · Report and presentation](07%20-%20Report%20and%20Presentation/README.md) contains the final slides, demo, report source, and the two telemetry extracts used in the presentation.

Open the [private Run library](https://balancebot-mini-p5-control.humedm.chatgpt.site/#runs) to replay or download recordings. On the configured Mac, a login job downloads missing runs into the configured [Balance Tuning archive](03%20-%20Bench%20Tests/Balance%20Tuning/README.md). The source repo contains the accepted calibration summary, code, hardware assets, and generated simulation results. Historic bench traces, videos, and backup snapshots stay in the original project archive.
