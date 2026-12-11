"""Regression checks for streaming, switching, disturbances and startup."""
import json
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))

from balancebot.live import LiveSession
from balancebot.workbench import simulate


def advance(session, samples):
    return json.loads(session.advance_json(samples))


class LiveTests(unittest.TestCase):
    def test_matches_batch_through_old_endpoint_and_continues(self):
        live = LiveSession({"controller": "LQR", "amount": 2.})
        rows = [live.last] + advance(live, 1300)
        batch = simulate(controller="LQR", amount=2.)
        count = len(batch["trace"]["t"])
        for key in ("t", "x", "pitch", "pitch_est", "voltage", "l_absolute", "r_absolute"):
            np.testing.assert_allclose([r[key] for r in rows[:count]], batch["trace"][key], atol=5e-8)
        self.assertAlmostEqual(rows[-1]["t"], 6.5)
        self.assertFalse(live.finished)

    def test_default_push_recovers_in_both_directions(self):
        for force in (-.8, .8):
            with self.subTest(force=force):
                live = LiveSession({})
                advance(live, 200)
                self.assertTrue(live.push(force))
                tail = advance(live, 900)[-100:]
                self.assertFalse(live.finished)
                for row in tail:
                    self.assertLess(abs(row["x"] - row["x_ref"]), .05)
                    self.assertLess(abs(row["pitch"] - row["pitch_physical_ref"]), 2.)

    def test_push_and_handoff_retain_state(self):
        live = LiveSession({"controller": "LQR", "amount": 2.})
        advance(live, 80)
        self.assertTrue(live.push(2.5))
        pushed = advance(live, 30)
        self.assertEqual(pushed[0]["force_n"], 2.5)
        self.assertEqual(pushed[-1]["force_n"], 0.)
        self.assertTrue(live.push(-2.5))
        self.assertEqual(advance(live, 1)[0]["force_n"], -2.5)
        original = live.last
        live.switch("PD")
        pd = advance(live, 1)[0]
        self.assertAlmostEqual(pd["t"] - original["t"], .005)
        self.assertLess(abs(pd["x"]-original["x"]), .01)
        self.assertEqual(pd["controller"], "PD")
        self.assertIsNone(pd["x_ref"])
        advance(live, 50)
        live.switch("LQR")
        locked = advance(live, 25)
        self.assertEqual(locked[0]["x_ref"], locked[0]["x_est"])
        self.assertNotEqual(locked[0]["x_ref"], 0.)
        self.assertEqual(locked[0]["x_ref"], locked[-1]["x_ref"])
        self.assertEqual(LiveSession({"amount": -3.}).last["t"], 0.)

    def test_supported_release(self):
        live = LiveSession({"scenario": "startup", "amount": -3.})
        self.assertFalse(live.push(2.5))
        live.switch("PD")
        rows = advance(live, 132)
        self.assertEqual(rows[128]["t"], .645)
        self.assertEqual(rows[128]["phase"], "Calibrating")
        self.assertEqual(rows[129]["t"], .65)
        self.assertEqual(rows[129]["phase"], "Balancing")
        self.assertEqual(rows[129]["controller"], "PD")
        self.assertTrue(live.push(2.5))
        self.assertEqual(advance(live, 1)[0]["force_n"], 2.5)

    def test_floor_capture_and_failure(self):
        floor = {"scenario": "floor", "amount": 1, "battery": "low"}
        start = LiveSession({**floor, "floor_grip": 1.15})
        advance(start, 320)
        self.assertEqual(start.last["phase"], "Balancing")
        # Test fall handling with an explicit disturbance after upright capture.
        self.assertTrue(start.push(6.))
        advance(start, 1000)
        self.assertEqual(start.last["failure"], "Fall")
        self.assertTrue(start.finished)
        self.assertEqual(advance(start, 5), [])
        fail = LiveSession({**floor, "floor_grip": .8})
        advance(fail, 1300)
        self.assertEqual(fail.last["failure"], "No upright capture")
        self.assertEqual(advance(fail, 5), [])


if __name__ == "__main__":
    unittest.main()
