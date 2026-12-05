"""Run on the ESP32-S3 with mpremote resume run. CSV follows a META record."""
from esp32 import mcu_temperature
from machine import I2C, Pin
from time import sleep_ms, sleep_us, ticks_diff, ticks_us
import gc
import json
import os
import struct

RECORD_BYTES = 11
BUS_HZ = 400_000
POLL_PAUSE_US = 150
READY_TIMEOUT_US = 100_000
TEMPERATURE_PERIOD_US = 1_000_000
CONFIG = ((0x12, 0x44), (0x10, 0x50), (0x11, 0x54))


def main():
    duration_us = globals().pop("BENCH_CAPTURE_US", 30_000_000)
    sample_capacity = duration_us * 440 // 1_000_000
    bus = I2C(0, sda=Pin(11), scl=Pin(12), freq=BUS_HZ)
    addresses = bus.scan()
    for address in addresses:
        if address in (0x6A, 0x6B) and bus.readfrom_mem(address, 0x0F, 1) == b"\x6c":
            break
    else:
        raise RuntimeError("LSM6DSO WHO_AM_I 0x6c missing on GPIO11/12")

    previous = [(register, bus.readfrom_mem(address, register, 1)[0]) for register, _ in CONFIG]
    samples = bytearray(sample_capacity * RECORD_BYTES)
    status = bytearray(1)
    raw = bytearray(12)
    single = bytearray(6)
    temperature = bytearray(2)
    temperatures = []
    next_temperature_us = 0
    count = 0
    errors = 0
    result = "complete"
    restored = False
    try:
        for register, value in CONFIG:
            bus.writeto_mem(address, register, bytes([value]))
        readback = [(register, bus.readfrom_mem(address, register, 1)[0]) for register, _ in CONFIG]
        if tuple(readback) != CONFIG:
            raise RuntimeError("IMU configuration did not match readback: " + repr(readback))
        sleep_ms(250)
        # Discard any unread sample accumulated during settling.
        bus.readfrom_mem_into(address, 0x22, raw)
        gc.collect()
        start = last_sample = ticks_us()
        while count + 1 < sample_capacity:
            now = ticks_us()
            if ticks_diff(now, start) >= duration_us:
                break
            if ticks_diff(now, last_sample) > READY_TIMEOUT_US:
                result = "data_ready_timeout"
                break
            try:
                bus.readfrom_mem_into(address, 0x1E, status)
                # Consume each ready stream independently. A paired burst is
                # safe when both flags were already set at the status read.
                ready = status[0] & 0x03
                if ready:
                    ready_seen = ticks_us()
                    elapsed = ticks_diff(ready_seen, start)
                    if ready == 0x03:
                        bus.readfrom_mem_into(address, 0x22, raw)
                        channels = ((0, raw, 0), (1, raw, 6))
                    else:
                        sensor = 0 if ready == 0x02 else 1
                        bus.readfrom_mem_into(address, 0x22 if sensor == 0 else 0x28, single)
                        channels = ((sensor, single, 0),)
                    for sensor, data, offset in channels:
                        dest = count * RECORD_BYTES
                        x, y, z = struct.unpack_from("<3h", data, offset)
                        struct.pack_into("<IB3h", samples, dest, elapsed, sensor, x, y, z)
                        count += 1
                    last_sample = ready_seen
                elif status[0] & 0x04 and ticks_diff(now, start) >= next_temperature_us:
                    bus.readfrom_mem_into(address, 0x20, temperature)
                    temp_raw = struct.unpack_from("<h", temperature)[0]
                    elapsed = ticks_diff(now, start)
                    temperatures.append((elapsed, temp_raw, 25 + temp_raw / 256, mcu_temperature()))
                    next_temperature_us = elapsed + TEMPERATURE_PERIOD_US
            except OSError:
                errors += 1
            sleep_us(POLL_PAUSE_US)
        if count + 1 >= sample_capacity:
            result = "buffer_full"
        elapsed_us = ticks_diff(ticks_us(), start)
    finally:
        for register, value in reversed(previous):
            bus.writeto_mem(address, register, bytes([value]))
        restored = all(bus.readfrom_mem(address, register, 1)[0] == value for register, value in previous)

    print("META", json.dumps({
        "address": address, "who_am_i": 0x6C, "i2c_scan": addresses,
        "i2c_hz": BUS_HZ, "sda_gpio": 11, "scl_gpio": 12,
        "configured_registers": readback, "previous_registers": previous,
        "original_registers_restored": restored, "elapsed_us": elapsed_us,
        "capture_status": result, "samples": count, "i2c_errors": errors,
        "micropython": os.uname().release, "board": os.uname().machine,
        "temperature_fields": ["time_us", "imu_temp_raw", "imu_die_c", "esp32_die_c"],
        "temperature_samples": temperatures,
    }))
    print("time_us,sensor,x_raw,y_raw,z_raw")
    for index in range(count):
        elapsed, sensor, x, y, z = struct.unpack_from("<IB3h", samples, index * RECORD_BYTES)
        print("%d,%s,%d,%d,%d" % (elapsed, "accel" if sensor else "gyro", x, y, z))


main()
