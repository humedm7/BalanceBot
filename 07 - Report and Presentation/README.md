# BalanceBot report and presentation

- [Presentation](Presentation.pptx) includes the speaker script, click cues, and embedded demo.
- [Standalone demo](BalanceBot%20demo%20and%20dashboard.mp4) shows the robot catching a lean. The synchronized dashboard view uses tilt estimated from the camera. The second view replays actual IMU readings saved later in the same run.
- [Report source](Report/main.tex) uses the accompanying [CAD figure](Report/cad.pdf) and [telemetry figure](Report/telemetry.pdf).

## Recorded data

| Capture | Use |
| --- | --- |
| [4afac758, December 5](Data/4afac758d12332a7/site-live.csv) | Separate manual push test used for the reported IMU pitch and step-based axle position results. Contains 213 armed samples. |
| [2cefd3f1, December 10](Data/2cefd3f16a3124f5/site-live.csv) | Saved live readings used in the demo replay. Contains 39 armed samples from 55.9 to 62.3 seconds into the run. |

The [dashboard run library](https://balancebot-mini-p5-control.humedm.chatgpt.site/#runs) requires access to the private site. The embedded demo plays from the presentation file.
