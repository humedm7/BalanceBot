"""Check both STEP lines, both DIR lines and shared DIS through USB bench jumpers."""
from machine import Counter, Pin
from esp32 import RMT
from time import sleep_ms, ticks_diff, ticks_us
import json

# Left STEP D2 -> D7, right STEP D4 -> D11.
STEP_PINS = ((5, 10), (7, 38))
SIDES = ("left", "right")
# Left DIR D3 -> D8, right DIR D5 -> D9, shared DIS D6 -> D10.
LEVEL_PINS = ((6, 17), (8, 18), (9, 21))
PULSES = 1600
RATE_HZ = 800
HIGH_US = 4
IDLE_MS = 250


def check_levels(outputs, inputs, expected, label):
    for pin, value in zip(outputs, expected):
        pin.value(value)
    sleep_ms(10)
    observed = [pin.value() for pin in inputs]
    return {"check": label, "expected": list(expected), "observed": observed,
            "passed": observed == list(expected)}


def check_step_paths():
    for output, _ in STEP_PINS:
        Pin(output, Pin.IN, Pin.PULL_DOWN)
    senses = [Pin(number, Pin.IN, Pin.PULL_DOWN) for _, number in STEP_PINS]
    checks = []
    for side, (output, _) in enumerate(STEP_PINS):
        pin = Pin(output, Pin.OUT, value=0)
        try:
            sleep_ms(5)
            low = [sense.value() for sense in senses]
            pin.value(1)
            sleep_ms(5)
            high = [sense.value() for sense in senses]
        finally:
            pin.init(Pin.IN, Pin.PULL_DOWN)
        expected = [1 if channel == side else 0 for channel in range(len(senses))]
        checks.append({"side": SIDES[side], "low_left_right": low, "high_left_right": high,
                       "passed": low == [0, 0] and high == expected})
    return checks


def check_train(transmitter, side, direction, train):
    measurements = []
    # Measure one input at a time. Repeating the same train also checks the
    # inactive input without requiring two Counter units to agree.
    for channel, (_, sense) in enumerate(STEP_PINS):
        counter = Counter(0, Pin(sense, Pin.IN, Pin.PULL_DOWN), edge=Counter.RISING)
        try:
            counter.value(0)
            started = ticks_us()
            transmitter.write_pulses(train, True)
            complete = transmitter.wait_done(timeout=3000)
            elapsed = ticks_diff(ticks_us(), started)
            received = counter.value()
            sleep_ms(IDLE_MS)
            extra = counter.value() - received
            expected = PULSES if channel == side else 0
            measurements.append({"sense": SIDES[channel], "expected_rising_edges": expected,
                                 "observed_rising_edges": received, "transmit_elapsed_us": elapsed,
                                 "completed": complete, "idle_edges": extra,
                                 "passed": complete and received == expected and extra == 0})
            if not complete:
                break
        finally:
            counter.deinit()
    return {"side": SIDES[side], "dir_level": direction, "measurements": measurements,
            "passed": len(measurements) == 2 and all(m["passed"] for m in measurements)}


def main():
    disable = Pin(LEVEL_PINS[2][0], Pin.OUT, value=1)
    outputs = [Pin(number, Pin.OUT, value=0) for number, _ in LEVEL_PINS[:2]]
    outputs.append(disable)
    inputs = [Pin(number, Pin.IN, Pin.PULL_DOWN) for _, number in LEVEL_PINS]
    transmitter = None
    try:
        levels = [
            check_levels(outputs, inputs, (0, 0, 1), "initial_disabled"),
            check_levels(outputs, inputs, (1, 0, 1), "left_dir_high"),
            check_levels(outputs, inputs, (0, 1, 1), "right_dir_high"),
            check_levels(outputs, inputs, (0, 1, 0), "dis_low"),
            check_levels(outputs, inputs, (0, 0, 1), "dis_high"),
        ]
        step_paths = check_step_paths() if all(check["passed"] for check in levels) else []
        trains = []
        idle_disabled_edges = []
        if len(step_paths) == 2 and all(check["passed"] for check in step_paths):
            # STEP is a push-pull output in use. Hold the inactive channel
            # low while measuring instead of leaving its jumper high impedance.
            for output, _ in STEP_PINS:
                Pin(output, Pin.OUT, value=0)
            train = (HIGH_US, 1_000_000 // RATE_HZ - HIGH_US) * PULSES
            for side, (output, _) in enumerate(STEP_PINS):
                transmitter = RMT(pin=Pin(output), resolution_hz=1_000_000, idle_level=False)
                sleep_ms(50)
                side_passed = True
                for direction in (0, 1):
                    expected = (direction, 0, 0) if side == 0 else (0, direction, 0)
                    level = check_levels(outputs, inputs, expected, SIDES[side] + "_dir_before_train")
                    levels.append(level)
                    if not level["passed"]:
                        side_passed = False
                        break
                    result = check_train(transmitter, side, direction, train)
                    trains.append(result)
                    if not result["passed"]:
                        side_passed = False
                        break
                disable.value(1)
                transmitter.deinit()
                transmitter = None
                Pin(output, Pin.OUT, value=0)
                if not side_passed:
                    break

            levels.append(check_levels(outputs, inputs, (0, 0, 1), "final_disabled"))
            for _, sense in STEP_PINS:
                counter = Counter(0, Pin(sense, Pin.IN, Pin.PULL_DOWN), edge=Counter.RISING)
                try:
                    counter.value(0)
                    sleep_ms(IDLE_MS)
                    idle_disabled_edges.append(counter.value())
                finally:
                    counter.deinit()

        print(json.dumps({
            "test": "rev_c_step_dir_dis_usb_loopback",
            "step_jumpers_gpio_left_right": STEP_PINS,
            "level_order": ["left_dir", "right_dir", "dis"],
            "level_jumpers_gpio": LEVEL_PINS,
            "level_checks": levels,
            "step_path_checks": step_paths,
            "pulses_per_train": PULSES,
            "nominal_rate_hz": RATE_HZ,
            "programmed_high_us": HIGH_US,
            "idle_window_ms": IDLE_MS,
            "step_trains": trains,
            "idle_disabled_edges_left_right": idle_disabled_edges,
            "passed": (all(c["passed"] for c in levels) and len(trains) == 4
                       and all(r["passed"] for r in trains) and idle_disabled_edges == [0, 0]),
        }))
    finally:
        disable.value(1)
        if transmitter is not None:
            transmitter.deinit()
        for output, _ in STEP_PINS:
            Pin(output, Pin.IN, Pin.PULL_DOWN)


main()
