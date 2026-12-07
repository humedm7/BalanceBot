# Floor-start probe

The MINI P5 started in its commissioned rearward flat pose with Mid LQR calibration `2026-12-04T231241492850Z-dir2`. The temporary USB probe preloaded the drivers for 100 ms, drove forward for 300 ms, reversed for 400 ms, then ramped the command down. The shaft command stayed within 2,400 STEP/s and the requested acceleration within 260 rad/s². The probe ended in at most 950 ms.

| Capture | Peak pitch rise before stop | Result |
|---|---:|---|
| Battery-off check (`dry.csv`) | <0.1° | Equal STEP counts and timed stop |
| First powered run (`powered-first.csv`) | 0.7° | IMU limit during reversal |
| Second powered run (`powered-repeat.csv`) | 1.1° | IMU limit during reversal |
| Third powered run (`powered-third.csv`) | 0.2° | Completed the full sequence while flat |
| Fourth powered run (`powered-fourth.csv`) | <0.1° | IMU limit before reversal |

Pitch rise is relative to the pre-trigger estimate. The approximately 49 Hz USB samples may miss the IMU sample that triggered the cutoff. The third run recorded left/right DIR levels 1/0 for forward and 0/1 for reverse. Those are commanded signals.

The simulation sweep (`sweep.csv`) includes 52 cases with a 2,400 STEP/s cap. None reached capture. The temporary probe build was removed from the Nano and the working balance firmware was restored.

The named CSV captures are available in the original project archive.
