"""Capture one-second IMU summaries continuously on the ESP32-S3."""
from machine import I2C, Pin
from time import sleep_us, ticks_diff, ticks_ms, ticks_us
import esp32
import gc
import json
import os
import struct

DURATION_SECONDS = 600
WINDOW_US = 1_000_000
POLL_PAUSE_US = 150
CONFIG = ((0x12, 0x44), (0x10, 0x50), (0x11, 0x54))
AXES = ("gx", "gy", "gz", "ax", "ay", "az")
HEADER = (
    "window_end_us,imu_temp_raw,esp32_temp_c,gyro_samples,accel_samples,i2c_errors,"
    "gyro_gap_max_us,accel_gap_max_us,"
    + ",".join(axis + "_" + stat for axis in AXES for stat in ("sum", "sumsq", "min", "max"))
)


class Window:
    def __init__(self):
        self.counts = [0, 0]
        self.gaps = [0, 0]
        # Per axis: raw count sum, sum of squares, minimum, and maximum.
        self.moments = [[0, 0, 32767, -32768] for _ in AXES]
        self.errors = 0

    def add(self, channel, observed, axes, prev):
        if prev[channel] is not None:
            self.gaps[channel] = max(self.gaps[channel], ticks_diff(observed, prev[channel]))
        prev[channel] = observed
        self.counts[channel] += 1
        for axis, value in enumerate(axes, channel * 3):
            stats = self.moments[axis]
            stats[0] += value
            stats[1] += value * value
            stats[2] = min(stats[2], value)
            stats[3] = max(stats[3], value)

    def row(self, elapsed, temperature, cpu_temperature):
        values = [elapsed, temperature, cpu_temperature, self.counts[0], self.counts[1],
                  self.errors, self.gaps[0], self.gaps[1]]
        for axis, stats in enumerate(self.moments):
            values.extend(stats if self.counts[axis // 3] else ("", "", "", ""))
        return ",".join(str(value) for value in values)


def main():
    bus = I2C(0, sda=Pin(11), scl=Pin(12), freq=400_000)
    for address in bus.scan():
        if address in (0x6A, 0x6B) and bus.readfrom_mem(address, 0x0F, 1) == b"\x6c":
            break
    else:
        raise RuntimeError("LSM6DSO identity check failed")

    previous = [(register, bus.readfrom_mem(address, register, 1)[0]) for register, _ in CONFIG]
    status = bytearray(1)
    raw = bytearray(12)
    single = bytearray(6)
    temp_buf = bytearray(2)
    prev = [None, None]
    rows = 0
    errors = 0
    result = "complete"
    try:
        for register, value in CONFIG:
            bus.writeto_mem(address, register, bytes([value]))
        readback = [(register, bus.readfrom_mem(address, register, 1)[0]) for register, _ in CONFIG]
        if tuple(readback) != CONFIG:
            raise RuntimeError("IMU configuration did not match readback")
        bus.readfrom_mem_into(address, 0x22, raw)
        # Clear any old temperature value before taking the startup reading.
        bus.readfrom_mem_into(address, 0x20, temp_buf)
        waiting_since = ticks_ms()
        while not bus.readfrom_mem(address, 0x1E, 1)[0] & 0x04:
            if ticks_diff(ticks_ms(), waiting_since) >= 1000:
                raise RuntimeError("IMU did not produce a fresh temperature reading")
            sleep_us(500)
        bus.readfrom_mem_into(address, 0x20, temp_buf)
        initial_temp = struct.unpack("<h", temp_buf)[0]
        print("META", json.dumps({
            "address": address, "who_am_i": 0x6c, "micropython": os.uname().release,
            "configured_registers": readback, "previous_registers": previous,
            "i2c_hz": 400000, "sda_gpio": 11, "scl_gpio": 12,
            "nominal_imu_odr_hz": 208, "duration_seconds": DURATION_SECONDS,
            "initial_imu_temp_raw": initial_temp, "initial_esp32_temp_c": esp32.mcu_temperature(),
        }))
        print(HEADER)
        gc.collect()
        # 600 s exceeds half the microsecond counter range on this board.
        # Use millisecond ticks for the run duration and adjacent microsecond
        # ticks for sample gaps, so both differences stay inside their range.
        start = ticks_ms()
        next_boundary = WINDOW_US
        window = Window()
        while rows < DURATION_SECONDS:
            now = 1_000 * ticks_diff(ticks_ms(), start)
            if now >= next_boundary:
                try:
                    bus.readfrom_mem_into(address, 0x20, temp_buf)
                    temp = struct.unpack("<h", temp_buf)[0]
                except OSError:
                    window.errors += 1
                    temp = ""
                print(window.row(now, temp, esp32.mcu_temperature()))
                rows += 1
                errors += window.errors
                window = Window()
                next_boundary += WINDOW_US
                continue

            try:
                bus.readfrom_mem_into(address, 0x1E, status)
                ready = status[0] & 0x03
                if ready:
                    observed = ticks_us()
                    if ready == 0x03:
                        bus.readfrom_mem_into(address, 0x22, raw)
                        window.add(0, observed, struct.unpack_from("<3h", raw, 0), prev)
                        window.add(1, observed, struct.unpack_from("<3h", raw, 6), prev)
                    else:
                        sensor = 0 if ready == 0x02 else 1
                        bus.readfrom_mem_into(address, 0x22 if sensor == 0 else 0x28, single)
                        window.add(sensor, observed, struct.unpack("<3h", single), prev)
            except OSError:
                window.errors += 1
            sleep_us(POLL_PAUSE_US)
    except KeyboardInterrupt:
        result = "interrupted"
    finally:
        for register, value in reversed(previous):
            bus.writeto_mem(address, register, bytes([value]))
        restored = all(bus.readfrom_mem(address, register, 1)[0] == value for register, value in previous)
        print("END", json.dumps({
            "status": result, "rows": rows, "i2c_errors": errors,
            "original_registers_restored": restored,
        }))


main()
