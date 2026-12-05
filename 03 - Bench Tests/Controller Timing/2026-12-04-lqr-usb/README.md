# Mid LQR USB verification

The Nano temporarily ran an earlier C++ Mid LQR build with the battery off. The USB check ran after the original mounted IMU responded at `0x6B`. The Nano was subsequently restored to MicroPython 1.29.0 for bench diagnosis.

| Check | Result |
|---|---|
| IMU timing during STEP sweep | Gyro and accelerometer each 206.11 Hz. Largest logged sample age 4.01 ms, with zero reported I²C errors. |
| Control scheduling | Nominal 5 ms frame, maximum 5.54 ms in this sweep, zero frames over 6 ms. |
| STEP and DIR | Both Nano STEP pads counted 4,200 rising edges with zero net steps. Both opposing DIR level pairs were logged. |
| Disable | D6 was high in the sweep and stale-input telemetry. |
| Stale IMU injection | The controller reported the fault, stopped transmitting at 33 counted edges per side, and returned to idle. |
| Arming | Rejected before mounted axes and wheel directions were configured. |
| Stationary acceleration | Failed the gravity check. Z clipped near +2 g. [Mounted IMU fault record](../../IMU/2026-12-04-mounted-fault/README.md) |

The earlier side-rest sweep produced one host verification error despite matching STEP counts. Both STEP pad readbacks and stale shutdown passed on the repeat. This run measures sampling, scheduling and GPIO response in USB bench modes. The full armed sensor-to-STEP latency and physical balance still require the later trials.

[Current USB verification procedure](../../../05%20-%20Firmware/README.md#2-verify-the-c-build-over-usb) · [MicroPython commissioning](../../Commissioning/README.md)
