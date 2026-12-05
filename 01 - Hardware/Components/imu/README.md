# HW-123 GY-521 MPU-6050 IMU

The Hongwei HW-123 is a six-axis accelerometer and gyroscope breakout marked **GY-521** and **ITG/MPU**. BalanceBot supplies the breakout's `VCC` from Nano `3V3` and uses the four-wire I²C connection. The MPU-6050 also exposes an internal die-temperature reading. [HW-123 product information](https://www.szhwmake.com/prod_view.aspx?FId=t3%3A95%3A3&Id=322&TypeId=95) · [TDK MPU-6050](https://product.tdk.com/en/search/sensor/mortion-inertial/imu/info?part_no=MPU-6050) · [Full wiring diagram](../../../02%20-%20Circuit/README.md)

| Item | Installed model |
|---|---|
| PCB envelope | 21.00 × 16.00 mm, 1.60 mm thick, from the supplied STEP |
| Board and top-side components | 3.70 mm from PCB underside to tallest component |
| Header | Eight straight pins, one row at 2.54 mm pitch. The nominal fitted strip and bare pins extend 8.54 mm below the PCB. |
| Mounting holes | Two Ø3.00 mm holes, 15.24 mm apart |
| Installed mass used in CAD | 1.6 g provisional. The HW-123 maker lists no module weight and the published value is for a comparable GY-521. |

The single header goes through the **middle-right vertical slot**, viewed from outside the logic tray. The PCB sits flush to the tray with the components facing out and the bare pins pointing inward. Allow additional space for the mating connectors and wire bends. [Comparable module mass, Table 3](https://afghangoat.hu/imports/publications/avionika_documentation_final.pdf#page=11)

The header pin order is `VCC`, `GND`, `SCL`, `SDA`, `XDA`, `XCL`, `AD0`, `INT`. Check the markings on the fitted board. With `AD0` low, the expected I²C address is `0x68`. With `AD0` high it is `0x69`. Register `WHO_AM_I` (`0x75`) should return `0x68` at either address. The temperature conversion is `TEMP_OUT / 340 + 36.53` °C with signed 16-bit `TEMP_OUT`. [MPU-6050 register map](https://dfimg.dfrobot.com/enshop/image/data/SEN0142/RM-MPU-6000A.pdf)

The assembled controller uses 200 Hz, ±2 g and ±250 °/s with DLPF setting 2. The mounted calibration records the sensor-to-chassis axes and bias. [Assembled calibration](../../../03%20-%20Bench%20Tests/Commissioning/2026-12-04T231241492850Z/measurements.json)

- [Installed STEP with pins](CAD/installed.step)
- [Supplied GY-521 source STEP](References/GY-521_MPU6050%20Accelerometer.step)
- [Dimensions, mass provenance, and electrical specs](specs.json)
