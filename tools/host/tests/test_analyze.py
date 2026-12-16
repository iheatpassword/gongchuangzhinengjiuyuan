from __future__ import annotations

import unittest

from gc_host.analyze import analyze


def make_row(t: float, seq: int, meas: float, duty: int, phase: str = "on") -> dict[str, str]:
    return {
        "host_time_s": str(t), "phase": phase, "command_v_mm_s": "100" if phase == "on" else "0",
        "command_w_mrad_s": "0", "version": "1", "flags": "14", "mode": "0",
        "sequence": str(seq), "uptime_ms": str(int(t * 1000)), "estop_count": "0",
        "ctrl_overruns": "0", "ctrl_max_late_ms": "0", "telemetry_hz": "50",
        "cmd_v_mm_s": "100" if phase == "on" else "0", "cmd_w_mrad_s": "0",
        "meas_v_mm_s": "0", "meas_w_mrad_s": "0",
        "meas_rpm_left": str(meas), "meas_rpm_right": str(meas), "target_rpm_left": "40",
        "target_rpm_right": "40", "duty_left": str(duty), "duty_right": str(duty),
        "yaw_deg": "0", "imu_age_ms": "6", "telemetry_drops": "0",
    }


class AnalyzeTests(unittest.TestCase):
    def test_known_step_metrics_and_gap_detection(self) -> None:
        # 40rpm target: pre 0, rises linearly to 50 (25% overshoot), settles at 40.
        rows = []
        for j in range(5):
            rows.append(make_row(j / 50, j, 0.0, 0, "pre"))
        seq = 4
        for j in range(1, 101):
            t = 0.1 + j / 50
            if j <= 10:
                meas = 5.0 * j
            elif j <= 20:
                meas = 50.0 - (j - 10)
            else:
                meas = 40.0
            seq += 1
            if j == 30:
                seq += 3  # simulate three missing telemetry frames
            rows.append(make_row(t, seq, meas, 160))
        result = analyze(rows, steady_window_s=1.0)
        self.assertEqual(result["integrity"]["sequence_missing"], 3)
        self.assertEqual(len(result["integrity"]["sequence_gaps"]), 1)
        left = result["left"]
        self.assertEqual(left["target_rpm"], 40.0)
        self.assertAlmostEqual(left["peak_abs_rpm"], 50.0, places=4)
        self.assertAlmostEqual(left["overshoot_pct"], 25.0, places=2)
        self.assertAlmostEqual(left["steady_mean_rpm"], 40.0, places=4)
        self.assertAlmostEqual(left["steady_error_rpm"], 0.0, places=4)
        self.assertEqual(left["steady_mean_duty"], 160.0)
        self.assertTrue(left["settled_before_on_end"])

    def test_never_settled_is_reported_not_hidden(self) -> None:
        rows = []
        for j in range(1, 31):
            t = j / 50
            rows.append(make_row(t, j, 30.0, 100, "on"))
            rows[-1]["target_rpm_left"] = rows[-1]["target_rpm_right"] = "40"
            rows[-1]["command_v_mm_s"] = "100"
            rows[-1]["cmd_v_mm_s"] = "100"
        result = analyze(rows, steady_window_s=0.2)
        self.assertFalse(result["left"]["settled_before_on_end"])
        self.assertIsNone(result["left"]["settle_ms"])

    def test_bad_csv_raises(self) -> None:
        with self.assertRaises(ValueError):
            analyze([])
        with self.assertRaises(ValueError):
            analyze([{"host_time_s": "0"}])

    def test_heading_summary_when_mode1_present(self) -> None:
        rows = []
        for j in range(60):
            r = make_row(j / 50, j, 40.0, 160, "on")
            r.update({
                "mode": "1",
                "yaw_target_cdeg": "0",
                "yaw_error_cdeg": "-200" if j < 30 else "-100",
                "yaw_cmd_mrad_s": "0" if j < 30 else "-35",
            })
            rows.append(r)
        result = analyze(rows, steady_window_s=0.5)
        heading = result["heading"]
        self.assertEqual(heading["mode_counts"], {"1": 60})
        self.assertEqual(heading["yaw_target_cdeg_seen"], [0])
        self.assertAlmostEqual(heading["error_deg_mean_full"], -1.5, places=4)
        self.assertAlmostEqual(heading["error_deg_std_full"], 0.5, places=4)
        self.assertAlmostEqual(heading["error_deg_max_abs_full"], 2.0, places=4)
        self.assertAlmostEqual(heading["steady_error_deg_mean"], -1.0, places=4)
        self.assertAlmostEqual(heading["steady_error_deg_std"], 0.0, places=4)
        self.assertEqual(heading["yaw_cmd_mrad_s_mean"], -17.5)
        self.assertEqual(heading["yaw_cmd_mrad_s_min"], -35.0)
        self.assertEqual(heading["yaw_cmd_saturated_samples"], 0)
        self.assertNotIn("heading", analyze([
            make_row(j / 50, j, 40.0, 160, "on") for j in range(1, 30)
        ]))

    def test_encoder_motion_summary_uses_trapezoid_and_reports_units(self) -> None:
        rows = [make_row(j / 50, j, 60.0, 120, "on") for j in range(51)]
        for i, r in enumerate(rows):
            r["yaw_deg"] = str(350.0 if i < 25 else 10.0)  # crosses 0/360 boundary
        result = analyze(rows, steady_window_s=0.2)
        k = result["kinematics"]
        self.assertAlmostEqual(k["wheel_diameter_m"], 0.047)
        self.assertAlmostEqual(k["encoder_distance_left_mm"], 147.6549, places=3)
        self.assertAlmostEqual(k["encoder_distance_right_mm"], 147.6549, places=3)
        self.assertAlmostEqual(k["encoder_distance_left_minus_right_mm"], 0.0, places=6)
        # Unwrap 350 -> 10 as +20 degrees, not as -340.
        self.assertAlmostEqual(k["yaw_change_on_deg"], 20.0, places=3)

    def test_wch_delayed_delivery_uses_firmware_cmd_and_uptime_not_host_phase(self) -> None:
        # Simulate telemetry delivered in a burst after the host already moved its
        # local phase label to "post": firmware cmd/uptime must still define on.
        rows = []
        for j in range(1, 41):
            r = make_row(j / 50, j, 40.0, 160, "post")
            r["command_v_mm_s"] = "0"  # host says no command now
            if 10 <= j <= 35:
                r["cmd_v_mm_s"] = "100"  # firmware actually applied it here
            r["host_time_s"] = "4.2"  # all arrived late in one burst
            rows.append(r)
        result = analyze(rows, steady_window_s=0.2)
        self.assertEqual(result["active_samples"], 26)
        self.assertEqual(result["active_duration_ms"], 500)
        self.assertEqual(result["command_start_uptime_ms"], 200)
        self.assertAlmostEqual(result["left"]["steady_mean_rpm"], 40.0, places=4)
        self.assertEqual(result["left"]["steady_error_rpm"], 0.0)


if __name__ == "__main__":
    unittest.main()
