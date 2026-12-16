from __future__ import annotations

import math
import unittest

from gc_host.stopping import analyze_stopping


def _row(up: int, state: int, front: int, left: float, right: float,
         reason: int = 0, duty: tuple[int, int] = (0, 0),
         cmd: int = 0, brake: int = 0xFFFFFFFF) -> dict[str, str]:
    return {
        "uptime_ms": str(up), "safety_state": str(state), "safety_reason": str(reason),
        "safety_front_mm": str(front), "safety_nearest_mm": str(front),
        "safety_nearest_angle_cdeg": "0", "safety_last_brake_ms": str(brake),
        "safety_frame_age_ms": "2", "meas_rpm_left": str(left), "meas_rpm_right": str(right),
        "duty_left": str(duty[0]), "duty_right": str(duty[1]),
        "cmd_v_mm_s": str(cmd), "cmd_w_mrad_s": "0",
    }


class StoppingEvidenceTests(unittest.TestCase):
    def setUp(self) -> None:
        self.rows = [
            _row(0, 1, 500, 40.0, 40.0, duty=(150, 150), cmd=100),
            _row(50, 1, 300, 40.5, 40.5, duty=(145, 145), cmd=100),
            _row(100, 2, 180, 34.0, 34.0, reason=1, brake=80),
            _row(150, 2, 170, 6.0, 6.0, reason=1, brake=80),
            _row(200, 2, 160, 0.1, 0.1, reason=1, brake=80, cmd=100),
            _row(250, 2, 160, 0.0, 0.0, reason=1, brake=80, cmd=100),
            _row(300, 2, 160, 0.0, 0.0, reason=1, brake=80, cmd=100),
        ]

    def test_latch_stop_timing_encoder_travel_and_stationary_front_distance(self) -> None:
        result = analyze_stopping(self.rows)
        self.assertEqual(result["trigger_observed_uptime_ms"], 100)
        self.assertEqual(result["trigger_last_brake_ms"], 80)
        self.assertTrue(result["trigger_front_risk"])
        self.assertEqual(result["stopped_sample_uptime_ms"], 200)
        self.assertEqual(result["latched_observation_to_below5_ms"], 100)
        self.assertEqual(result["brake_timestamp_to_below5_ms"], 120)
        self.assertEqual(result["sample_period_hint_ms"], 50)
        # Independent trapezoid over rows 1..4, both wheels identical.
        expected = 0.0
        for a, b in zip(self.rows[1:4], self.rows[2:5]):
            rpm = (float(a["meas_rpm_left"]) + float(b["meas_rpm_left"])) / 2.0
            expected += rpm / 60.0 * math.pi * 0.047 * 0.05 * 1000.0
        self.assertAlmostEqual(result["encoder_displacement_prev_sample_to_stop_mm"], expected, places=3)
        self.assertAlmostEqual(expected, 7.419656, places=5)
        self.assertEqual(result["n10_front_min_seen_from_latch_mm"], 160)
        self.assertEqual(result["n10_front_closing_from_latch_observation_mm"], 20)
        self.assertEqual(result["n10_front_after_stop_span_mm"], 0)
        self.assertTrue(result["n10_clearance_observation_stable_hint"])
        self.assertTrue(result["ground_measurement_ready_hint"])
        self.assertTrue(result["ok_core"])
        self.assertTrue(all(result["checks"].values()))
        self.assertFalse(result["auto_recovered"])
        self.assertTrue(result["stayed_latched_after_trigger"])
        self.assertFalse(result["nonzero_duty_after_trigger_observed"])

    def test_no_latch_is_not_evidence(self) -> None:
        with self.assertRaises(ValueError):
            analyze_stopping(self.rows[:2])

    def test_auto_recovery_or_nonzero_duty_fails_core_checks(self) -> None:
        rows = [dict(r) for r in self.rows]
        rows[6]["safety_state"] = "1"
        rows[6]["safety_reason"] = "0"
        rows[5]["duty_left"] = "50"
        result = analyze_stopping(rows)
        self.assertTrue(result["auto_recovered"])
        self.assertFalse(result["stayed_latched_after_trigger"])
        self.assertTrue(result["nonzero_duty_after_trigger_observed"])
        self.assertFalse(result["ok_core"])

    def test_unstable_front_after_stop_warns_not_reliable_clearance(self) -> None:
        rows = [dict(r) for r in self.rows]
        rows[6]["safety_front_mm"] = "100"
        result = analyze_stopping(rows)
        self.assertTrue(result["ok_core"])
        self.assertEqual(result["n10_front_after_stop_span_mm"], 60)
        self.assertFalse(result["n10_clearance_observation_stable_hint"])
        self.assertFalse(result["ground_measurement_ready_hint"])

    def test_missing_v3_columns_rejected(self) -> None:
        with self.assertRaises(ValueError):
            analyze_stopping([{"uptime_ms": "1"}])


if __name__ == "__main__":
    unittest.main()
