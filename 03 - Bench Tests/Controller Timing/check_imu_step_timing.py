"""Compare fresh IMU timing with both STEP generators idle and running."""
from esp32 import RMT
from machine import I2C, Pin
from time import sleep_ms, sleep_us, ticks_diff, ticks_us
import gc
import json
import struct

STEP_PINS = (5, 7)  # D2 and D4
DIS_GPIO = 9        # D6, active high
IMU_CONFIG = ((0x12, 0x44), (0x10, 0x50), (0x11, 0x54))
WINDOW_US = 4_500_000
CAPACITY = 2100
RECORD_BYTES = 5
STEP_HZ = 800
PULSES_PER_SIDE = 4000
HIGH_US = 4
MODES = ("idle_before", "dual_step", "idle_after")


def capture_timing(bus, address):
    events = bytearray(CAPACITY * RECORD_BYTES)
    status = bytearray(1)
    raw = bytearray(12)
    one_sensor = bytearray(6)
    bus.readfrom_mem_into(address, 0x22, raw)
    count = errors = 0
    start = ticks_us()
    while count + 1 < CAPACITY:
        now = ticks_diff(ticks_us(), start)
        if now >= WINDOW_US:
            break
        try:
            bus.readfrom_mem_into(address, 0x1e, status)
            ready = status[0] & 3
            if ready:
                observed = ticks_diff(ticks_us(), start)
                if ready == 3:
                    bus.readfrom_mem_into(address, 0x22, raw)
                    sensors = (0, 1)
                else:
                    sensor = 0 if ready == 2 else 1
                    bus.readfrom_mem_into(address, 0x22 if sensor == 0 else 0x28, one_sensor)
                    sensors = (sensor,)
                for sensor in sensors:
                    struct.pack_into("<IB", events, count*RECORD_BYTES, observed, sensor)
                    count += 1
        except OSError:
            errors += 1
        sleep_us(150)
    return events, {"rows": count, "i2c_errors": errors, "elapsed_us": now,
                    "buffer_full": count + 1 >= CAPACITY}


def main():
    disable = Pin(DIS_GPIO, Pin.OUT, value=1)
    bus = I2C(0, sda=Pin(11), scl=Pin(12), freq=400_000)
    for address in bus.scan():
        if address in (0x6a, 0x6b) and bus.readfrom_mem(address, 0x0f, 1) == b"\x6c":
            break
    else:
        raise RuntimeError("LSM6DSO not found. No STEP trains were sent.")

    original = [(reg, bus.readfrom_mem(address, reg, 1)[0]) for reg, _ in IMU_CONFIG]
    transmitters = []
    windows = []
    try:
        for reg, value in IMU_CONFIG:
            bus.writeto_mem(address, reg, bytes([value]))
        actual = [(reg, bus.readfrom_mem(address, reg, 1)[0]) for reg, _ in IMU_CONFIG]
        if tuple(actual) != IMU_CONFIG:
            raise RuntimeError("IMU configuration did not match readback")
        for number in STEP_PINS:
            transmitters.append(RMT(pin=Pin(number), resolution_hz=1_000_000, idle_level=False))
        train = (HIGH_US, 1_000_000 // STEP_HZ - HIGH_US) * PULSES_PER_SIDE
        sleep_ms(200)
        gc.collect()
        windows.append(capture_timing(bus, address))
        for tx in transmitters:
            tx.write_pulses(train, True)
        pulse_active_before_window = [tx.active() for tx in transmitters]
        windows.append(capture_timing(bus, address))
        pulse_active_after_window = [tx.active() for tx in transmitters]
        completed = [tx.wait_done(timeout=2000) for tx in transmitters]
        if not all(completed):
            raise RuntimeError("STEP generators did not finish")
        windows.append(capture_timing(bus, address))
    finally:
        disable.value(1)
        for tx in transmitters:
            tx.deinit()
        for number in STEP_PINS:
            Pin(number, Pin.IN, Pin.PULL_DOWN)
        for reg, value in reversed(original):
            bus.writeto_mem(address, reg, bytes([value]))
        restored = all(bus.readfrom_mem(address, reg, 1)[0] == value for reg, value in original)

    print("META", json.dumps({
        "address": address, "who_am_i": 0x6c, "configured_registers": actual,
        "original_registers_restored": restored, "step_gpios": STEP_PINS, "dis_high": disable.value()==1,
        "nominal_step_rate_hz_per_channel": STEP_HZ, "commanded_step_pulses_per_channel": PULSES_PER_SIDE,
        "pulse_active_before_window": pulse_active_before_window,
        "pulse_active_after_window": pulse_active_after_window, "pulse_trains_completed": completed,
        "windows": {label: element[1] for label,element in zip(MODES,windows)},
    }))
    print("condition,sensor,time_us")
    for name, (records, meta) in zip(MODES, windows):
        for index in range(meta["rows"]):
            elapsed, sensor = struct.unpack_from("<IB", records, index*RECORD_BYTES)
            print("%s,%s,%d" % (name, "accel" if sensor else "gyro", elapsed))


main()
