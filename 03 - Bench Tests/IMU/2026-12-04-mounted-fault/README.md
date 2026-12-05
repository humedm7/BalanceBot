# Mounted LSM6DSO fault

The original [stationary bench capture](../2026-11-28-stationary-02/README.md) read **1.011 g** total. The December 4 mounted tests produced abnormal acceleration and reported high die temperatures. The operator also reported that the board felt very hot.

| Check | Result |
|---|---|
| IMU identity | Intermittent I²C discovery during bring-up. Once responding, the device reported `0x6C` at `0x6B`. |
| Initial stationary capture | Acceleration averaged `(+0.007, −0.924, +1.999) g` for a total of **2.202 g**. |
| Opposite-side check | One side read **1.66–1.69 g** total. On the opposite side, all 100 stationary samples reported **+1.9986 g** on Z and averaged **2.005 g** total. Independent reads of the Z register confirmed the clipped value. |
| Temperature after MicroPython restore | Two fresh readings reported **129–131 °C** on the IMU and **39 °C** on the Nano. |
| Mechanical and wiring retests | With the board loosened, indicated IMU temperature was **121 °C** and the Nano read **32 °C**. A later repower still reported **111 °C** at the IMU and **27 °C** at the Nano. |

The indicated IMU temperatures exceeded the specified operating range. Their absolute accuracy is uncertain. The observed heat and rail-clipped acceleration persisted across software changes and the loose-board test. Keep this module electrically disconnected and check the 3.3 V supply and harness before evaluating a replacement. [LSM6DSO datasheet](https://www.st.com/resource/en/datasheet/lsm6dso.pdf#page=11) · [Replacement checkout](../../Commissioning/README.md)
