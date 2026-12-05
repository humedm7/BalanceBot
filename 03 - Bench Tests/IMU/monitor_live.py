"""Stream sensor-only readings from MicroPython RAM for the USB dashboard."""

import json
import struct
from esp32 import mcu_temperature
from machine import I2C, Pin
from time import sleep_ms, ticks_diff, ticks_ms


def monitor():
    bus = I2C(0, sda=Pin(11), scl=Pin(12), freq=400_000)
    for address in bus.scan():
        if address in (0x68, 0x69) and bus.readfrom_mem(address, 0x75, 1) == b"\x68":
            break
    else:
        raise RuntimeError("MPU-6050 did not respond at 0x68 or 0x69")

    registers = ((0x6B, 1), (0x6C, 0), (0x1A, 2), (0x1B, 0), (0x1C, 0))
    previous = [(reg, bus.readfrom_mem(address, reg, 1)) for reg, _ in registers]
    start = ticks_ms()
    try:
        for reg, value in registers:
            bus.writeto_mem(address, reg, bytes([value]))
        if any(bus.readfrom_mem(address, reg, 1)[0] != value for reg, value in registers):
            raise RuntimeError("MPU-6050 register readback failed")
        sleep_ms(100)
        while True:
            ax, ay, az, temp, gx, gy, gz = struct.unpack(">7h", bus.readfrom_mem(address, 0x3B, 14))
            print("MP", json.dumps([ticks_diff(ticks_ms(), start), ax, ay, az, gx, gy, gz, temp, mcu_temperature()]))
            sleep_ms(50)
    except KeyboardInterrupt:
        pass
    finally:
        for reg, data in reversed(previous):
            bus.writeto_mem(address, reg, data)


try:
    monitor()
except Exception as err:
    print("MP_ERROR", str(err))
