from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path
import unittest
import uuid

from gc_host.autotune import (
    FieldConfig,
    SaveResult,
    SegmentMetrics,
    SimRobot,
    TunableParams,
    Tuner,
    adjust_param,
    check_forward_budget,
    params_in_tune_box,
    params_valid,
    score_segment,
    stop_envelope_mm,
)

BASELINE = TunableParams(3.5, 18.0, 0.0, 2.8, 30.0)
_ROOT = Path(__file__).resolve().parents[3]


def _outdir() -> str:
    base = _ROOT / "reports" / "hosttests"
    d = base / ("t_" + uuid.uuid4().hex[:10])
    d.mkdir(parents=True)
    return str(d)


class AutotuneUnitTests(unittest.TestCase):
    def test_bounds_and_param_adjust(self) -> None:
        self.assertTrue(params_valid(BASELINE))
        self.assertTrue(params_in_tune_box(BASELINE))
        self.assertTrue(params_in_tune_box(adjust_param(BASELINE, "kp", 100.0)))
        self.assertEqual(adjust_param(BASELINE, "kp", 100.0).kp, 6.0)
        self.assertEqual(adjust_param(BASELINE, "deadband", -100.0).deadband, 10.0)
        self.assertFalse(params_in_tune_box(replace(BASELINE, kp=7.0)))
        self.assertFalse(params_valid(replace(BASELINE, ki=-1.0)))

    def test_stop_envelope_matches_firmware_formula(self) -> None:
        f = FieldConfig()
        self.assertAlmostEqual(stop_envelope_mm(100.0, f), 145.0, places=6)
        self.assertAlmostEqual(stop_envelope_mm(200.0, f), 190.0, places=6)
        self.assertAlmostEqual(stop_envelope_mm(300.0, f), 255.0, places=6)
        self.assertEqual(stop_envelope_mm(0.0, f), 0.0)

    def test_forward_budget_inside_1_5_by_2_5_field(self) -> None:
        f = FieldConfig()
        ok = check_forward_budget(0.0, 150, 1.0, f)
        self.assertTrue(ok.ok)
        self.assertLess(ok.required_front_mm, 700.0)
        # 300 mm/s for 3.5 s does not fit in the 2.5 m long field from centre.
        bad = check_forward_budget(0.0, 300, 3.5, f)
        self.assertFalse(bad.ok)
        self.assertIn("front budget", bad.reason)
        # Starting more than max_residual away from centre is refused.
        off = check_forward_budget(300.0, 100, 1.0, f)
        self.assertFalse(off.ok)
        self.assertIn("start offset", off.reason)

    def test_score_segment_metrics_and_invalid_cases(self) -> None:
        sim = SimRobot(BASELINE)
        sim.connect()
        res = sim.run_step(100, 1.0)
        self.assertTrue(res.ok)
        m = score_segment(res.rows, 100, steady_window_s=0.4)
        self.assertTrue(m.valid, m.error)
        target = 100.0 * 60.0 / (3.141592653589793 * 47.0)
        self.assertAlmostEqual(m.target_rpm, target, places=2)
        self.assertLess(m.max_abs_error_pct, 12.0)
        self.assertGreater(m.steady_samples, 3)
        self.assertGreater(m.samples, 10)

        # Skip the acceleration transient: after warmup the calibrated step should
        # pass the +-10% gate at baseline in the simulator.
        self.assertLessEqual(m.max_abs_error_pct, 10.0)

        # All steady rpm pushed 11% low is detected and rejected by the gate.
        bad_rows = []
        for t in res.rows:
            if t.cmd_v_mm_s == 100:
                bad_rows.append(replace(t, meas_rpm_left=36.0, meas_rpm_right=36.0))
            else:
                bad_rows.append(t)
        mb = score_segment(bad_rows, 100, steady_window_s=0.4)
        self.assertTrue(mb.valid)
        self.assertAlmostEqual(mb.steady_error_pct_left, (36.0 - target) / target * 100.0, places=2)
        self.assertGreater(mb.max_abs_error_pct, 10.0)

        # No active frames -> invalid.
        self.assertFalse(score_segment(res.rows, -100, 0.4).valid)
        # Any latched/estop frame invalidates the trial.
        latched = list(res.rows)
        latched[10] = replace(latched[10], safety_state=2, safety_reason=1)
        self.assertFalse(score_segment(latched, 100, 0.4).valid)
        est = list(res.rows)
        est[10] = replace(est[10], flags=int(est[10].flags) | 1)
        self.assertFalse(score_segment(est, 100, 0.4).valid)

    def test_simulated_autotune_end_to_end(self) -> None:
        td = _outdir()
        field = FieldConfig()
        robot = SimRobot(BASELINE, field)
        tuner = Tuner(robot, field, nominal_speed_mm_s=150, hold_s=1.0,
                      baseline_trials=2, search_rounds=12, validation_trials=2,
                      outdir=td, log=lambda *a: None)
        report = tuner.run()
        self.assertIsNone(report["error"])
        self.assertTrue(report["accepted"], report)
        self.assertFalse(report["rolled_back"])
        self.assertEqual(len(report["trials"]), 2 + 12 + 2)
        self.assertNotEqual(report["params_final"], report["params_baseline"])
        self.assertLess(report["validation_score"], report["baseline_score"])
        self.assertLessEqual(report["validation_max_abs_error_pct"], 10.0)
        self.assertTrue(report["save"]["ok"])
        self.assertEqual(robot.saved_params, TunableParams(**report["params_final"]))
        self.assertTrue(params_in_tune_box(TunableParams(**report["params_final"])))
        # All trials stayed in the field and had a valid budget.
        self.assertTrue(all(t["budget_ok"] for t in report["trials"]))
        self.assertLessEqual(robot.max_abs_position_mm, field.half_length_mm - field.body_half_length_mm)
        # Some search proposal was accepted as best.
        self.assertTrue(any(t["accepted_as_best"] for t in report["trials"]))
        # Every trial has a raw telemetry CSV and the JSON report was written.
        self.assertTrue((Path(td) / "autotune_report.json").is_file())
        for i in range(len(report["trials"])):
            self.assertTrue((Path(td) / f"trial_{i:02d}.csv").is_file())

    def test_no_search_keeps_and_reverifies_baseline(self) -> None:
        td = _outdir()
        robot = SimRobot(BASELINE)
        tuner = Tuner(robot, nominal_speed_mm_s=100, hold_s=0.8,
                      baseline_trials=1, search_rounds=0, validation_trials=1,
                      outdir=td, log=lambda *a: None)
        report = tuner.run()
        self.assertIsNone(report["error"])
        self.assertFalse(report["accepted"])
        self.assertTrue(report["rolled_back"])
        self.assertEqual(report["params_final"], report["params_baseline"])
        self.assertEqual(robot.saved_params, BASELINE)

    def test_save_failure_rolls_back_to_baseline(self) -> None:
        class SaveFailsForNew(SimRobot):
            def save_and_verify(self, expected: TunableParams) -> SaveResult:
                if expected != BASELINE:
                    return SaveResult(False, "simulated flash save failure")
                return super().save_and_verify(expected)

        td = _outdir()
        robot = SaveFailsForNew(BASELINE)
        tuner = Tuner(robot, nominal_speed_mm_s=150, hold_s=1.0,
                      baseline_trials=1, search_rounds=8, validation_trials=1,
                      outdir=td, log=lambda *a: None)
        report = tuner.run()
        self.assertIsNone(report["error"])
        self.assertFalse(report["accepted"])
        self.assertTrue(report["rolled_back"])
        self.assertEqual(report["params_final"], report["params_baseline"])
        self.assertEqual(robot.saved_params, BASELINE)
        self.assertIn("rolled_back_reason", report)

    def test_latched_during_step_is_invalid_and_reported(self) -> None:
        class LatchOnFirstStep(SimRobot):
            def run_step(self, v_signed_mm_s: int, hold_s: float):
                res = super().run_step(v_signed_mm_s, hold_s)
                res.latched = True
                res.ok = False
                res.error = "simulated safety latch"
                return res

        robot = LatchOnFirstStep(BASELINE)
        tuner = Tuner(robot, baseline_trials=1, search_rounds=0, validation_trials=1,
                      log=lambda *a: None)
        report = tuner.run()
        # No valid baseline -> tuner fails safely, restores baseline RAM, saves nothing new.
        self.assertIsNotNone(report["error"])
        self.assertFalse(report["accepted"])
        self.assertTrue(report["rolled_back"])
        self.assertEqual(report["params_final"], report["params_baseline"])
        self.assertIsNone(robot.saved_params)


if __name__ == "__main__":
    unittest.main()
