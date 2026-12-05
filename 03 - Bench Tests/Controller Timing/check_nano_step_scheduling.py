"""Measure synthetic 5 ms STEP frames and an interrupted train on the USB Nano."""
from esp32 import RMT
from machine import Counter, Pin
from time import sleep_ms, sleep_us, ticks_add, ticks_diff, ticks_us
import gc
import json
import struct

SIDES = ("left", "right")
STEP_PINS = ((5, 10), (7, 38))  # D2 -> D7, D4 -> D11
DIS_GPIO = 9
DIS_SENSE_GPIO = 21
FRAME_US = 5000
FRAME_COUNT = 1000
HIGH_US = 4
PERIOD_US = 1250
FRAME_PULSES = 4
COLLECT_EVERY = 100
FAULT_TRAIN_PULSES = 1600
FAULT_DELAYS_MS = (125, 126, 137)
FRAME_ROW_BYTES = 17


def make_rmt(pin):
    return RMT(pin=Pin(pin), resolution_hz=1_000_000, idle_level=False)


def wait_for_release(target):
    left = ticks_diff(target, ticks_us())
    while left > 0:
        if left > 80:
            sleep_us(left - 50)
        left = ticks_diff(target, ticks_us())


def frame_bench(transmitters, sense_pin, name, scheduled_gc):
    # Idle is low after the last pulse. End each finite train early so it
    # can finish before the next frame's release time.
    train = (HIGH_US, PERIOD_US - HIGH_US) * (FRAME_PULSES - 1) + (HIGH_US, 1)
    rows = bytearray(FRAME_COUNT * FRAME_ROW_BYTES)
    counter = Counter(0, Pin(sense_pin, Pin.IN, Pin.PULL_DOWN), edge=Counter.RISING)
    try:
        counter.value(0)
        gc.collect()
        if scheduled_gc:
            gc.disable()
        release = ticks_add(ticks_us(), 20_000)
        submitted = skipped = deadlines = 0
        for index in range(FRAME_COUNT):
            wait_for_release(release)
            awake = ticks_us()
            busy = any(tx.active() for tx in transmitters)
            if busy:
                skipped += 1
            else:
                for tx in transmitters:
                    tx.write_pulses(train, True)
                submitted += 1
            ready = ticks_us()
            collect_us = 0
            if scheduled_gc and (index + 1) % COLLECT_EVERY == 0:
                gc.collect()
                collect_us = ticks_diff(ticks_us(), ready)
            ready_us = ticks_diff(ready, release)
            late = ready_us + collect_us >= FRAME_US
            deadlines += int(late)
            struct.pack_into("<IIIIB", rows, index * FRAME_ROW_BYTES,
                             ticks_diff(awake, release), ticks_diff(ready, awake), ready_us, collect_us,
                             int(busy) | (int(late) << 1))
            release = ticks_add(release, FRAME_US)
        done = [tx.wait_done(timeout=1000) for tx in transmitters]
        edges = counter.value()
        return rows, {"sense": name, "gc": "scheduled" if scheduled_gc else "automatic",
                      "frames": FRAME_COUNT, "submitted": submitted,
                      "expected_edges_for_submitted_frames": submitted * FRAME_PULSES,
                      "expected_edges_without_skips": FRAME_COUNT * FRAME_PULSES,
                      "observed_edges": edges, "skipped_busy_frames": skipped,
                      "late_frames": deadlines, "trains_completed": done}
    finally:
        gc.enable()
        counter.deinit()


def print_frames(rows, result):
    for index in range(FRAME_COUNT):
        lateness, work, ready, collect, flags = struct.unpack_from(
            "<IIIIB", rows, index * FRAME_ROW_BYTES)
        print("%s,%s,%d,%d,%d,%d,%d,%d,%d" %
              (result["gc"], result["sense"], index, lateness, work, ready,
               collect, flags & 1, flags >> 1))


def abort_trial(tx, counter, disable, disable_sense, side, wait_ms, train):
    counter.value(0)
    disable.value(0)
    sleep_ms(5)
    if disable_sense.value() != 0:
        raise RuntimeError("DIS low did not reach the sense pin")
    try:
        tx.write_pulses(train, True)
        sleep_ms(wait_ms)
        active_on_fault = tx.active()
        started = ticks_us()
        before = counter.value()
        disable.value(1)
        disabled_high = disable_sense.value() == 1
        dis_check_us = ticks_diff(ticks_us(), started)
        tx.active(False)
        abort_return_us = ticks_diff(ticks_us(), started)
        stopped = tx.wait_done(timeout=2300)
        idle_seen_us = ticks_diff(ticks_us(), started)
        after = counter.value()
        sleep_ms(250)
        idle_edges = counter.value() - after
        return {"side": side, "delay_ms": wait_ms, "active_on_fault": active_on_fault,
                "dis_high_observed": disabled_high, "dis_high_check_us": dis_check_us,
                "abort_return_us": abort_return_us, "idle_seen_us": idle_seen_us,
                "edges_at_fault_snapshot": before, "edges_to_idle": after - before,
                "total_edges": after, "post_stop_idle_edges": idle_edges,
                "tx_stopped": stopped}
    finally:
        disable.value(1)


def main():
    disable = Pin(DIS_GPIO, Pin.OUT, value=1)
    disable_sense = Pin(DIS_SENSE_GPIO, Pin.IN, Pin.PULL_DOWN)
    sleep_ms(10)
    if not disable_sense.value():
        raise RuntimeError("D6-to-D10 DIS jumper is missing")
    transmitters = []
    frame_runs = []
    abort_runs = []
    try:
        for output, _ in STEP_PINS:
            transmitters.append(make_rmt(output))
        print("gc,sense,frame,release_lateness_us,submit_work_us,release_to_ready_us,"
              "scheduled_collect_us,skipped_busy,late")
        for scheduled_gc in (False, True):
            for name, (_, sense) in zip(SIDES, STEP_PINS):
                rows, result = frame_bench(transmitters, sense, name, scheduled_gc)
                frame_runs.append(result)
                print_frames(rows, result)
                del rows

        train = (HIGH_US, PERIOD_US - HIGH_US) * FAULT_TRAIN_PULSES
        for side, (_, sense) in enumerate(STEP_PINS):
            counter = Counter(0, Pin(sense, Pin.IN, Pin.PULL_DOWN), edge=Counter.RISING)
            try:
                for delay in FAULT_DELAYS_MS:
                    result = abort_trial(transmitters[side], counter, disable, disable_sense,
                                         SIDES[side], delay, train)
                    abort_runs.append(result)
                    if not result["tx_stopped"]:
                        break
            finally:
                counter.deinit()
    finally:
        disable.value(1)
        for tx in transmitters:
            tx.deinit()
        for output, _ in STEP_PINS:
            Pin(output, Pin.IN, Pin.PULL_DOWN)

    print("META", json.dumps({
        "frame_period_us": FRAME_US, "programmed_pulses_per_frame_per_side": FRAME_PULSES,
        "programmed_step_rate_hz": 1_000_000 // PERIOD_US,
        "scheduled_collection_interval_frames": COLLECT_EVERY,
        "frame_runs": frame_runs,
        "abort_trials": abort_runs, "abort_train_pulses": FAULT_TRAIN_PULSES,
        "final_dis_high_observed": disable_sense.value() == 1,
    }))


main()
