# Assembled robot USB trials

**File availability.** The recordings listed below are available in the [private Run library](https://balancebot-mini-p5-control.humedm.chatgpt.site/#runs) and the original bench archive.

These approximately 50 Hz Mac-side captures record the powered balance trials. STEP-derived wheel speed and position are commands and odometry estimates. The wheels have no encoders.

| Capture | Finding |
|---|---|
| Early engagement (`2026-12-05T002829476412Z-usb-trial.csv`) | With +2.5° trim and the old ±3° arm window, control started near 0° and reached the 2,400 STEP/s command ceiling in about 0.1 s. |
| Fall after release (`2026-12-05T003641433517Z-usb-trial.csv`) | With +2° trim and the tighter window, the robot armed at +1.63° with zero wheel command. A disturbance preceded STEP output, then backward rotation grew and the earlier rotation-rate cutoff stopped the run. |
| Hands-free balance after DIR correction (`2026-12-05T065745899101Z-usb-trial.csv`) | With Mid LQR, +2° trim, and both DIR settings corrected, the robot stayed armed for 118.6 s and the operator confirmed hands-free balance. The operator reported a wheel catching the USB cord at the end. The board stopped on `FAULT accelerometer clipped`. |

The corrected run used configuration `2026-12-04T231241492850Z-dir2`. Its flash log partition was unavailable, so the saved capture is the Mac-side USB stream.
