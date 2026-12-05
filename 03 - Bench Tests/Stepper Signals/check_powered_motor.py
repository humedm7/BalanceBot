"""Send bounded Rev C motor commands for a supervised, unloaded bench test."""
from esp32 import RMT
from machine import Pin
from time import sleep_ms, ticks_diff, ticks_ms, ticks_us
import json
import os

AXIS_PINS = {"left": (5, 6), "right": (7, 8)}
DIS_GPIO = 9
HIGH_US = 4
PULSES_PER_TURN = 1600


def log(event, **values):
    values["event"] = event
    print(json.dumps(values))


def pulse_train(pulses, rate):
    return (HIGH_US, 1_000_000 // rate - HIGH_US) * pulses


def move(tx, step_direction, disable, label, level, train, expected_ms,
         pulses, rate, disable_after_ms=None):
    disable.value(1)
    step_direction.value(level)
    sleep_ms(50)
    log("command", label=label, dir_level=level, pulses=pulses,
        rate_hz=rate, nominal_ms=expected_ms, disable_after_ms=disable_after_ms)
    try:
        disable.value(0)
        sleep_ms(100)
        started = ticks_ms()
        tx.write_pulses(train, True)
        dis_ms = None
        if disable_after_ms is not None:
            sleep_ms(disable_after_ms)
            disable.value(1)
            dis_ms = ticks_diff(ticks_ms(), started)
        done = tx.wait_done(timeout=expected_ms + 1000)
        elapsed = ticks_diff(ticks_ms(), started)
        if not done:
            raise RuntimeError("STEP train did not finish in time")
        log("completed", label=label, elapsed_ms=elapsed, dis_ms=dis_ms)
    finally:
        disable.value(1)
    sleep_ms(1300)


def sweep_train(rate, pulses=2 * PULSES_PER_TURN):
    # Use 100 microsteps at each lower rate to enter and leave the plateau.
    ramp = [speed for speed in (200, 400, 800, 1600) if speed < rate]
    train = ()
    elapsed_ms = 0
    for speed in ramp:
        train += pulse_train(100, speed)
        elapsed_ms += 100_000 // speed
    plateau = pulses - 200 * len(ramp)
    train += pulse_train(plateau, rate)
    elapsed_ms += plateau * (1_000_000 // rate) // 1000
    for speed in reversed(ramp):
        train += pulse_train(100, speed)
        elapsed_ms += 100_000 // speed
    return train, elapsed_ms, plateau


def move_pair(transmitters, directions, disable, levels, train, rate, plateau):
    duration_us = sum(train)
    for pin, level in zip(directions, levels):
        pin.value(level)
    log("pair_command", dir_levels=levels, peak_rate_hz=rate, plateau_pulses=plateau,
        pulses_per_wheel=len(train) // 2, nominal_us=duration_us)
    try:
        disable.value(0)
        sleep_ms(80)
        start = ticks_us()
        transmitters[0].write_pulses(train, True)
        right_start = ticks_us()
        transmitters[1].write_pulses(train, True)
        timeout_ms = (duration_us + 999) // 1000 + 500
        for transmitter in transmitters:
            if not transmitter.wait_done(timeout=timeout_ms):
                raise RuntimeError("A two-wheel STEP train timed out")
        elapsed = ticks_diff(ticks_us(), start)
    finally:
        disable.value(1)
    log("pair_complete", dir_levels=levels, peak_rate_hz=rate, elapsed_us=elapsed,
        queue_start_gap_us=ticks_diff(right_start, start), dis=disable.value())
    sleep_ms(700)


def check_pair(disable, phase):
    transmitters = []
    directions = []
    try:
        for step, direction in AXIS_PINS.values():
            directions.append(Pin(direction, Pin.OUT, value=0))
            transmitters.append(RMT(pin=Pin(step), resolution_hz=1_000_000, idle_level=False))
        log("pair_start", phase=phase, dis=disable.value())
        sleep_ms(1000)
        if phase == "quarter_turn":
            rate = 200
            for levels in ((0, 1), (1, 0)):
                move_pair(transmitters, directions, disable, levels, pulse_train(400, rate), rate, 400)
        else:
            for rate in (800, 1600, 3200):
                train, _, plateau = sweep_train(rate, PULSES_PER_TURN)
                for levels in ((0, 1), (1, 0)):
                    move_pair(transmitters, directions, disable, levels, train, rate, plateau)
    finally:
        disable.value(1)
        for transmitter in transmitters:
            transmitter.deinit()
        steps = [Pin(step, Pin.OUT, value=0).value() for step, _ in AXIS_PINS.values()]
        log("pair_finish", dis=disable.value(), step_gpio_levels=steps)


def main():
    # mpremote resume keeps globals across runs. A motion selection is single-use.
    side = globals().pop("BENCH_SIDE", "left")
    phase = globals().pop("BENCH_PHASE", "prepare")
    disable = Pin(DIS_GPIO, Pin.OUT, value=1)
    for step, direction in AXIS_PINS.values():
        Pin(step, Pin.OUT, value=0)
        Pin(direction, Pin.OUT, value=0)
    if os.listdir("/"):
        raise RuntimeError("Clean the Nano filesystem before starting this test")
    if side == "both":
        if phase not in ("quarter_turn", "speed_sweep"):
            raise ValueError("Two-wheel phase must be quarter_turn or speed_sweep")
        check_pair(disable, phase)
        return
    step, direction = AXIS_PINS[side]
    if phase == "prepare":
        log("prepared", side=side, motor_disabled=True, filesystem_empty=True)
        return
    if phase not in ("quarter_turn", "disable", "speed_sweep"):
        raise ValueError("Unknown powered test phase")

    step_direction = Pin(direction, Pin.OUT, value=0)
    tx = RMT(pin=Pin(step), resolution_hz=1_000_000, idle_level=False)
    try:
        log("start", side=side, phase=phase, microsteps_per_turn=PULSES_PER_TURN,
            pulse_high_us=HIGH_US)
        sleep_ms(2500)
        if phase == "quarter_turn":
            train = pulse_train(400, 200)
            for level in (0, 1):
                move(tx, step_direction, disable, "quarter_dir_" + str(level),
                     level, train, 2000, 400, 200)
        elif phase == "disable":
            move(tx, step_direction, disable, "disable_during_step", 0,
                 pulse_train(600, 200), 3000, 600, 200, disable_after_ms=1000)
        else:
            for rate in (400, 800, 1600, 3200):
                train, elapsed, plateau = sweep_train(rate)
                log("speed_plateau", rate_hz=rate, plateau_pulses=plateau)
                move(tx, step_direction, disable, "sweep_" + str(rate), 0,
                     train, elapsed, 2 * PULSES_PER_TURN, rate)
    finally:
        disable.value(1)
        tx.deinit()
        Pin(step, Pin.OUT, value=0)
        log("finish", side=side, phase=phase, dis_gpio_level=disable.value(),
            filesystem_empty=not os.listdir("/"))


main()
