"""Capture fresh MPU-6050 samples at 200 Hz without writing to board flash."""

import gc
import json
import os
import struct
from esp32 import mcu_temperature
from machine import I2C, Pin
from time import sleep_ms, sleep_us, ticks_diff, ticks_us

BUS_HZ = 400_000
# Clock, sensor enables, DLPF, sample divider, gyro range, accel range, interrupt setup.
CONFIG = ((0x6B, 0x01), (0x6C, 0), (0x1A, 2), (0x19, 4),
          (0x1B, 0), (0x1C, 0), (0x37, 0), (0x38, 1))
SAMPLE_BYTES = 18
BLOCK_SAMPLES = 128


def main():
    preview = globals().pop("BENCH_CAPTURE_PREVIEW", False)
    duration_us = globals().pop("BENCH_CAPTURE_US", 30_000_000)
    bus = I2C(0, sda=Pin(11), scl=Pin(12), freq=BUS_HZ)
    addresses = bus.scan()
    for address in (0x68, 0x69):
        if address in addresses and bus.readfrom_mem(address, 0x75, 1) == b"\x68":
            break
    else:
        raise RuntimeError("MPU-6050 WHO_AM_I 0x68 missing on GPIO11/12")

    previous = [(reg, bus.readfrom_mem(address, reg, 1)[0]) for reg, _ in CONFIG]
    capacity = duration_us * 220 // 1_000_000 + 1
    gc.collect()
    blocks = [bytearray(BLOCK_SAMPLES * SAMPLE_BYTES)
              for _ in range((capacity + BLOCK_SAMPLES - 1) // BLOCK_SAMPLES)]
    status = bytearray(1)
    raw = bytearray(14)
    temperatures = []
    count = errors = 0
    next_temperature_us = 0
    result = "complete"
    try:
        for reg, value in CONFIG:
            bus.writeto_mem(address, reg, bytes([value]))
        readback = [(reg, bus.readfrom_mem(address, reg, 1)[0]) for reg, _ in CONFIG]
        if tuple(readback) != CONFIG:
            raise RuntimeError("MPU-6050 configuration readback failed")
        sleep_ms(250)
        bus.readfrom_mem_into(address, 0x3A, status)
        start = ticks_us()
        last_sample = 0
        while True:
            elapsed = ticks_diff(ticks_us(), start)
            if elapsed >= duration_us:
                break
            if elapsed - last_sample > 100_000:
                result = "data_ready_timeout"
                break
            if count >= capacity:
                result = "buffer_full"
                break
            try:
                bus.readfrom_mem_into(address, 0x3A, status)
                if status[0] & 1:
                    elapsed = ticks_diff(ticks_us(), start)
                    bus.readfrom_mem_into(address, 0x3B, raw)
                    block, offset = divmod(count, BLOCK_SAMPLES)
                    struct.pack_into("<I7h", blocks[block], offset * SAMPLE_BYTES,
                                     elapsed, *struct.unpack(">7h", raw))
                    count += 1
                    last_sample = elapsed
                    if preview and count % 20 == 0:
                        ax, ay, az = struct.unpack_from(">3h", raw)
                        print("PREVIEW", elapsed, ax, ay, az)
                    if elapsed >= next_temperature_us:
                        temp = struct.unpack_from(">h", raw, 6)[0]
                        temperatures.append((elapsed, temp, temp / 340 + 36.53, mcu_temperature()))
                        next_temperature_us = elapsed + 1_000_000
            except OSError:
                errors += 1
            sleep_us(150)
        elapsed_us = ticks_diff(ticks_us(), start)
    finally:
        for reg, value in reversed(previous):
            bus.writeto_mem(address, reg, bytes([value]))
        restored = all(bus.readfrom_mem(address, reg, 1)[0] == value for reg, value in previous)

    print("META", json.dumps({
        "address": address, "who_am_i": 0x68, "i2c_scan": addresses,
        "i2c_hz": BUS_HZ, "sda_gpio": 11, "scl_gpio": 12,
        "configured_registers": readback, "previous_registers": previous,
        "original_registers_restored": restored, "elapsed_us": elapsed_us,
        "capture_status": result, "samples": 2 * count, "i2c_errors": errors,
        "micropython": os.uname().release, "board": os.uname().machine,
        "temperature_fields": ["time_us", "imu_temp_raw", "imu_die_c", "esp32_die_c"],
        "temperature_samples": temperatures,
    }))
    print("time_us,sensor,x_raw,y_raw,z_raw")
    for index in range(count):
        block, offset = divmod(index, BLOCK_SAMPLES)
        t, ax, ay, az, _, gx, gy, gz = struct.unpack_from("<I7h", blocks[block], offset * SAMPLE_BYTES)
        print("%d,accel,%d,%d,%d" % (t, ax, ay, az))
        print("%d,gyro,%d,%d,%d" % (t, gx, gy, gz))


main()
