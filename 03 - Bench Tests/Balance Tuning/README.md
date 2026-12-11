# Balance run records

After commissioning and disarmed verification, start each run with the [flat-to-upright sequence](../../05%20-%20Firmware/README.md#3-start-standalone-balancing). The board saves a run after the motors disengage if its log partition is initialized. See [USB trials](USB%20Trials/README.md) for the earlier Mac captures. The Mac dashboard automatically downloads completed runs over USB or Bluetooth into this directory. The board retains the most recent 30 seconds of each run. Each run gets its own folder. [BalanceBot Dashboard](../../06%20-%20Dashboard/README.md) · [Command-line collector](../../05%20-%20Firmware/README.md#record-and-collect-runs)

## Record video and notes

Put the side-view video and notes next to the downloaded `telemetry.csv`, `run.json` and `run.bbr`. The JSON records the config ID, duration, stop reason and any overwritten frames. Note the firmware revision, initial lean, surface, and any push or release events. The config ID identifies the bench record with the mounted axes, forward DIR levels and filter settings.

Capture the wheel marks and a fixed distance reference in the video. Use the initial lift or a recognizable movement to align it with the telemetry. If the start rolled out of the buffer on a long run, match a visible correction or use the optional Mac-side live trace. Record any separate voltage or current measurements alongside it.

## Review before the next run

1. Start with a gentle hand release near upright. Compare pitch recovery, rate, estimated travel and actual travel before changing gains.
2. If the wheels drive away from the lean, check mounted pitch sign and the two physical forward DIR levels before retuning. Compare the wheel marks with STEP counts to distinguish missed motion or slip from a position-estimate error.
3. Once small releases are repeatable, test small pushes and position hold on the same surface. Track return to the target, peak pitch and any control or sensor faults. Treat [floor self-righting](../../04%20-%20Simulation/results/README.md#experimental-floor-self-right) as a separate future experiment.

## Published recordings and results

- [Run 4afac758 live telemetry CSV](../../07%20-%20Report%20and%20Presentation/Data/4afac758d12332a7/site-live.csv)
- [Disturbance comparison plot](BalanceBot%20disturbance%20comparison.png)
- [Floor-start probe summary](Floor%20Probe%202026-12-05T070851Z/README.md)
