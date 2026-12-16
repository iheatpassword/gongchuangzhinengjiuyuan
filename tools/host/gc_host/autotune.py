"""Bounded in-field automatic tuning for the tracked chassis (host orchestrator).

Safety model
------------
* Firmware owns collision protection: every velocity frame must pass the N10
  safety state machine (READY only) or it is ignored; a RISK/FAULT latch stops
  the tracks in hardware regardless of this host tool.
* This orchestrator only ever commands straight forward/reverse pulses with
  w=0 inside a virtual rectangle (default 1.5 m x 2.5 m, start at centre).
  Before every trial it checks that planned travel + firmware stop envelope +
  body half-length + reserve fits inside the field.  If the odometry estimate
  is too close to a boundary it refuses to move (no boundary crossing).
* Parameter search only changes kp/ki/ff/deadband (both wheels together)
  inside narrow, hard-coded bounds.  It cannot change E-stop, max speed,
  watchdog, N10 margins, timeouts or any safety threshold.
* Each trial: zero lead-in -> forward step at nominal speed -> zero -> settle ->
  return to origin using encoder odometry -> settle.  Raw telemetry for every
  trial is written to CSV; the JSON report records every candidate, metric,
  rejection/acceptance and the final save/reload verification.
* At the end the best candidate is re-tested on independent validation trials
  and compared with the baseline.  Only a validation improvement within the
  ±10% steady-state error gate is saved; otherwise the baseline is restored
  and re-verified from Flash.
* After save the orchestrator does `store:1` -> `store:0` (reload from Flash)
  -> `dump` and checks the values; a true power cycle is still required for
  final acceptance evidence.

Use with hardware only after the user has confirmed the floor rectangle is
clear, the robot is centred and physically guarded; run with --confirm-field-clear.
Use `--simulate` to exercise the orchestration and search offline (SimRobot).
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass, fields, replace
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Any, Iterable, Protocol

from .protocol import (
    CMD_TELEMETRY,
    MAX_V_MRAD_S,
    MAX_V_MM_S,
    SAFETY_STATE_READY,
    TELEMETRY_HZ_DEFAULT,
    FrameParser,
    Telemetry,
    clear_estop_frame,
    estop_frame,
    set_telemetry_hz_frame,
    velocity_frame,
)

WHEEL_D_MM = 47.0  # same nominal effective diameter as firmware (0.047 m)
PI = math.pi
RPM_SLEW = 1500.0  # firmware target slew, rpm/s
# Linear speed slew equivalent for the target ramp: rpm/s * pi*D/60 -> mm/s^2.
LINEAR_SLEW_MM_S2 = RPM_SLEW * PI * WHEEL_D_MM / 60.0  # ~3691 mm/s^2


# ---------------------------------------------------------------------------
# Tunable parameters and bounds (must stay inside firmware limits)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class TunableParams:
    kp: float
    ki: float
    kd: float
    ff: float
    deadband: float

    def as_console(self) -> dict[str, str]:
        return {
            "kp": f"{self.kp:.3f}", "ki": f"{self.ki:.3f}", "kd": f"{self.kd:.3f}",
            "ff": f"{self.ff:.3f}", "deadband": f"{self.deadband:.3f}",
        }


FIRMWARE_BOUNDS = {"kp": (0.0, 20.0), "ki": (0.0, 200.0), "kd": (0.0, 1.0),
                   "ff": (0.0, 10.0), "deadband": (0.0, 300.0)}
# Narrow optimizer bounds: deliberately far from firmware extremes.
TUNE_BOUNDS = {"kp": (1.5, 6.0), "ki": (6.0, 30.0), "ff": (2.0, 4.0), "deadband": (10.0, 60.0)}
TUNE_STEPS = {"kp": 0.25, "ki": 2.0, "ff": 0.15, "deadband": 8.0}
TUNE_ORDER = ("kp", "ff", "deadband", "ki")
TUNE_PREFERRED_SIGN = {"kp": +1, "ki": +1, "ff": +1, "deadband": -1}


def params_valid(p: TunableParams) -> bool:
    for name, (lo, hi) in FIRMWARE_BOUNDS.items():
        v = getattr(p, name)
        if not math.isfinite(v) or v < lo or v > hi:
            return False
    return True


def params_in_tune_box(p: TunableParams) -> bool:
    for name, (lo, hi) in TUNE_BOUNDS.items():
        v = getattr(p, name)
        if not (lo - 1e-6 <= v <= hi + 1e-6):
            return False
    return True


def adjust_param(p: TunableParams, name: str, delta: float) -> TunableParams:
    lo, hi = TUNE_BOUNDS[name]
    cur = getattr(p, name)
    new = min(hi, max(lo, round(cur + delta, 4)))
    return replace(p, **{name: new})


# ---------------------------------------------------------------------------
# Field geometry / trajectory budget
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class FieldConfig:
    half_length_mm: float = 1250.0   # 2.5 m long (travel axis)
    half_width_mm: float = 750.0     # 1.5 m wide
    body_half_length_mm: float = 105.0
    body_half_width_mm: float = 115.0
    boundary_reserve_mm: float = 150.0
    # Mirrors firmware safety defaults (must not be looser than firmware):
    reaction_ms: float = 150.0
    decel_mm_s2: float = 500.0
    stop_margin_mm: float = 120.0
    max_residual_mm: float = 250.0   # max tolerated |odometry| offset from centre
    max_cumulative_yaw_deg: float = 30.0


def stop_envelope_mm(v_mm_s: float, field: FieldConfig) -> float:
    v = abs(v_mm_s)
    if v <= 0.0:
        return 0.0
    return (v * field.reaction_ms / 1000.0 + v * v / (2.0 * field.decel_mm_s2)
            + field.stop_margin_mm)


def commanded_travel_mm(v_mm_s: float, hold_s: float) -> float:
    """Conservative distance the target profile commands from step start to
    zero target (accel ramp + hold + decel ramp; decel ramp included)."""
    v = abs(v_mm_s)
    ramp = v * v / LINEAR_SLEW_MM_S2  # accel + decel ramp distance (v^2/(2a) each)
    return ramp + v * hold_s


@dataclass(frozen=True)
class BudgetCheck:
    ok: bool
    required_front_mm: float   # max front-edge excursion from centre
    available_front_mm: float
    reason: str = ""


def check_forward_budget(pos_mm: float, v_mm_s: float, hold_s: float,
                         field: FieldConfig) -> BudgetCheck:
    """Worst-case front-edge + reserve must stay inside half_length from centre."""
    peak = pos_mm + commanded_travel_mm(v_mm_s, hold_s) + stop_envelope_mm(v_mm_s, field)
    required = peak + field.body_half_length_mm + field.boundary_reserve_mm
    available = field.half_length_mm
    if abs(pos_mm) > field.max_residual_mm:
        return BudgetCheck(False, required, available, f"start offset {pos_mm:.0f} mm beyond {field.max_residual_mm:.0f} mm")
    if required > available:
        return BudgetCheck(False, required, available,
                           f"front budget exceeded: need {required:.0f} mm > {available:.0f} mm")
    # Rear boundary for the return leg: assume worst reverse overshoot up to max_residual.
    rear_need = field.body_half_length_mm + field.boundary_reserve_mm + stop_envelope_mm(v_mm_s, field) + field.max_residual_mm
    if rear_need > available:
        return BudgetCheck(False, required, available,
                           f"rear return budget exceeded: {rear_need:.0f} mm > {available:.0f} mm")
    return BudgetCheck(True, required, available)


# ---------------------------------------------------------------------------
# Metrics from firmware-stamped telemetry
# ---------------------------------------------------------------------------
def _wrap_deg(delta: float) -> float:
    return (delta + 180.0) % 360.0 - 180.0


@dataclass
class SegmentMetrics:
    valid: bool
    error: str = ""
    v_mm_s: int = 0
    target_rpm: float = 0.0
    samples: int = 0
    steady_samples: int = 0
    mean_rpm_left: float = 0.0
    mean_rpm_right: float = 0.0
    steady_error_pct_left: float = 0.0
    steady_error_pct_right: float = 0.0
    max_abs_error_pct: float = 0.0
    ripple_pct: float = 0.0
    overshoot_pct: float = 0.0
    yaw_change_deg: float = 0.0
    score: float = 1.0e9

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def score_segment(rows: list[Telemetry], v_signed_mm_s: int,
                  steady_window_s: float = 0.4,
                  acceptance_error_pct: float = 10.0) -> SegmentMetrics:
    """Score one constant-command forward step using firmware timestamps.

    Command freshness/timeout and WCH batching are judged only from the
    firmware `cmd_v_mm_s`/`uptime_ms` fields, never from host arrival time.
    """
    if not rows:
        return SegmentMetrics(False, "no telemetry")
    latched = [r for r in rows if r.safety_latched or r.estop_latched or
               getattr(r, "version", 0) < 3 or r.safety_state != SAFETY_STATE_READY]
    if latched:
        return SegmentMetrics(False, f"safety/estop not READY (last state {rows[-1].safety_state}, reason 0x{rows[-1].safety_reason:04X})")
    active = [r for r in rows if r.cmd_v_mm_s == v_signed_mm_s]
    if len(active) < 4:
        return SegmentMetrics(False, f"only {len(active)} telemetry frames with cmd_v={v_signed_mm_s}")
    t_end = active[-1].uptime_ms
    t_start = active[0].uptime_ms
    if t_start > t_end or (t_end - t_start) < int(steady_window_s * 1000.0):
        return SegmentMetrics(False, "command active window too short")
    target_abs = abs(v_signed_mm_s) * 60.0 / (PI * WHEEL_D_MM)
    target_signed = target_abs if v_signed_mm_s > 0 else -target_abs
    steady_rows = [r for r in active if r.uptime_ms >= t_end - int(steady_window_s * 1000.0)]
    if len(steady_rows) < 2:
        return SegmentMetrics(False, "not enough steady-state samples")

    def stats(side: str) -> tuple[float, float, float, float]:
        vals = [getattr(r, "meas_rpm_" + side) for r in steady_rows]
        mean = sum(vals) / len(vals)
        var = sum((x - mean) ** 2 for x in vals) / len(vals)
        std = math.sqrt(var)
        all_vals = [getattr(r, "meas_rpm_" + side) for r in active]
        if target_signed > 0:
            over = max(0.0, (max(all_vals) - target_abs) / target_abs * 100.0)
        else:
            over = max(0.0, (target_signed - min(all_vals)) / target_abs * 100.0)
        err_pct = (mean - target_signed) / target_abs * 100.0
        return mean, std, err_pct, over

    mean_l, std_l, err_l, over_l = stats("left")
    mean_r, std_r, err_r, over_r = stats("right")
    max_abs_err = max(abs(err_l), abs(err_r))
    ripple_pct = max(std_l, std_r) / target_abs * 100.0
    overshoot_pct = max(over_l, over_r)
    # Yaw change from firmware yaw; unwrap between consecutive active frames.
    yaw_change = 0.0
    for a, b in zip(active, active[1:]):
        yaw_change += _wrap_deg(b.yaw_deg - a.yaw_deg)
    score = max_abs_err + 0.5 * ripple_pct + 0.2 * overshoot_pct + 0.1 * abs(yaw_change)
    return SegmentMetrics(
        True, "", v_signed_mm_s, round(target_abs, 3), len(active), len(steady_rows),
        round(mean_l, 4), round(mean_r, 4), round(err_l, 3), round(err_r, 3),
        round(max_abs_err, 3), round(ripple_pct, 3), round(overshoot_pct, 3),
        round(yaw_change, 3), round(score, 4),
    )


# ---------------------------------------------------------------------------
# Robot interface + result records
# ---------------------------------------------------------------------------
@dataclass
class StepResult:
    rows: list[Any]
    ok: bool
    error: str = ""
    latched: bool = False


@dataclass
class ReturnResult:
    ok: bool
    position_mm: float
    error: str = ""
    rows: list[Any] = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        if self.rows is None:
            self.rows = []


@dataclass
class SaveResult:
    ok: bool
    message: str = ""
    reload_verified: bool = False


class Robot(Protocol):
    position_mm: float

    def connect(self) -> None: ...
    def close(self) -> None: ...
    def get_params(self) -> TunableParams: ...
    def set_params(self, params: TunableParams) -> None: ...
    def is_ready(self) -> bool: ...
    def run_step(self, v_signed_mm_s: int, hold_s: float) -> StepResult: ...
    def return_to_origin(self, speed_mm_s: int, tolerance_mm: float = 25.0) -> ReturnResult: ...
    def save_and_verify(self, expected: TunableParams) -> SaveResult: ...
    def recover_from_latch(self) -> bool: ...
    def emergency_stop(self) -> None: ...
    def stop_motion(self) -> None: ...


# ---------------------------------------------------------------------------
# Tuner
# ---------------------------------------------------------------------------
@dataclass
class TrialRecord:
    index: int
    label: str
    params: TunableParams
    v_mm_s: int
    hold_s: float
    metrics: SegmentMetrics
    position_before_mm: float
    position_after_return_mm: float
    return_ok: bool
    return_error: str
    budget_ok: bool
    budget_reason: str
    accepted_as_best: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "index": self.index, "label": self.label, "params": asdict(self.params),
            "v_mm_s": self.v_mm_s, "hold_s": self.hold_s,
            "metrics": self.metrics.to_dict(),
            "position_before_mm": round(self.position_before_mm, 2),
            "position_after_return_mm": round(self.position_after_return_mm, 2),
            "return_ok": self.return_ok, "return_error": self.return_error,
            "budget_ok": self.budget_ok, "budget_reason": self.budget_reason,
            "accepted_as_best": self.accepted_as_best,
        }


class TuningError(RuntimeError):
    pass


class Tuner:
    def __init__(self, robot: Robot, field: FieldConfig | None = None, *,
                 nominal_speed_mm_s: int = 150, hold_s: float = 1.0,
                 baseline_trials: int = 2, search_rounds: int = 12,
                 validation_trials: int = 2, steady_window_s: float = 0.4,
                 acceptance_error_pct: float = 10.0, min_improvement: float = 0.1,
                 outdir: str | Path | None = None, log=print) -> None:
        self.robot = robot
        self.field = field or FieldConfig()
        self.v = abs(int(nominal_speed_mm_s))
        self.hold_s = float(hold_s)
        self.baseline_trials = max(1, baseline_trials)
        self.search_rounds = max(0, search_rounds)
        self.validation_trials = max(1, validation_trials)
        self.steady_window_s = steady_window_s
        self.acceptance_error_pct = acceptance_error_pct
        self.min_improvement = min_improvement
        self.outdir = Path(outdir) if outdir else None
        if self.outdir:
            self.outdir.mkdir(parents=True, exist_ok=True)
        self.log = log
        if not (0 < self.v <= MAX_V_MM_S):
            raise ValueError("nominal speed out of range")
        if self.hold_s <= 0:
            raise ValueError("hold_s must be positive")
        self.trials: list[TrialRecord] = []
        self._trial_rows: list[list[Any]] = []

    # -------- per-trial measurement -------------------------------------
    def _write_trial_csv(self, index: int, rows: list[Any]) -> None:
        if not self.outdir or not rows:
            return
        path = self.outdir / f"trial_{index:02d}.csv"
        names = [f.name for f in fields(Telemetry)]
        with path.open("w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=names)
            w.writeheader()
            for t in rows:
                if hasattr(t, "as_dict"):
                    w.writerow(t.as_dict())
                else:
                    w.writerow(asdict(t))

    def _trial(self, index: int, label: str, params: TunableParams,
               accepted_flag_holder: list[bool] | None = None) -> TrialRecord:
        robot = self.robot
        pos_before = robot.position_mm
        budget = check_forward_budget(pos_before, self.v, self.hold_s, self.field)
        if not budget.ok:
            metrics = SegmentMetrics(False, budget.reason)
            rec = TrialRecord(index, label, params, self.v, self.hold_s, metrics,
                              pos_before, pos_before, False, "budget refused",
                              False, budget.reason)
            self.trials.append(rec)
            self.log(f"[{index:02d}] {label}: REFUSED {budget.reason}")
            return rec
        robot.set_params(params)
        step = robot.run_step(self.v, self.hold_s)
        self._write_trial_csv(index, step.rows)
        if step.latched:
            metrics = SegmentMetrics(False, step.error or "safety latched during step")
        else:
            metrics = score_segment(step.rows, self.v, self.steady_window_s,
                                    self.acceptance_error_pct)
            if not step.ok and metrics.valid:
                metrics = replace(metrics, valid=False, error=step.error or "step aborted")
        ret = robot.return_to_origin(self.v)
        rec = TrialRecord(index, label, params, self.v, self.hold_s, metrics,
                          pos_before, robot.position_mm, ret.ok, ret.error,
                          True, "", bool(accepted_flag_holder and accepted_flag_holder[0]))
        self.trials.append(rec)
        ms = metrics
        if metrics.valid:
            self.log(f"[{index:02d}] {label} kp={params.kp:.2f} ki={params.ki:.1f} "
                     f"ff={params.ff:.2f} db={params.deadband:.1f}: score={ms.score:.3f} "
                     f"err=({ms.steady_error_pct_left:+.2f}%,{ms.steady_error_pct_right:+.2f}%) "
                     f"ripple={ms.ripple_pct:.2f}% over={ms.overshoot_pct:.2f}% "
                     f"pos {pos_before:.0f}->{robot.position_mm:.0f}mm")
        else:
            self.log(f"[{index:02d}] {label}: INVALID {metrics.error}")
        return rec

    def _ensure_centered(self) -> None:
        if abs(self.robot.position_mm) > self.field.max_residual_mm:
            ret = self.robot.return_to_origin(self.v)
            if not ret.ok or abs(self.robot.position_mm) > self.field.max_residual_mm:
                raise TuningError(
                    f"cannot return to centre: pos={self.robot.position_mm:.0f}mm err={ret.error}")

    # -------- main flow --------------------------------------------------
    def run(self) -> dict[str, Any]:
        robot = self.robot
        report: dict[str, Any] = {
            "schema": 1,
            "field": asdict(self.field),
            "nominal_speed_mm_s": self.v,
            "hold_s": self.hold_s,
            "started_host": time.strftime("%Y-%m-%d %H:%M:%S"),
            "trials": [],
        }
        baseline: TunableParams | None = None
        final_params: TunableParams | None = None
        accepted = False
        rolled_back = False
        error: str | None = None
        try:
            robot.connect()
            if not robot.is_ready():
                raise TuningError("safety state is not READY (clear latch / wait for N10 coverage)")
            baseline = robot.get_params()
            if not params_valid(baseline):
                raise TuningError(f"baseline parameters invalid: {baseline}")
            if not params_in_tune_box(baseline):
                raise TuningError(f"baseline outside tuning box, refusing to tune: {baseline}")
            report["params_baseline"] = asdict(baseline)
            self.log(f"baseline params: {baseline}")
            idx = 0
            # ---- baseline reference trials
            base_recs = []
            for k in range(self.baseline_trials):
                base_recs.append(self._trial(idx, f"baseline-{k + 1}", baseline))
                idx += 1
            valid_base = [r.metrics for r in base_recs if r.metrics.valid and r.return_ok]
            if not valid_base:
                raise TuningError("baseline trials invalid; cannot tune")
            base_score = sum(m.score for m in valid_base) / len(valid_base)
            base_max_err = max(m.max_abs_error_pct for m in valid_base)
            report["baseline_score"] = round(base_score, 4)
            report["baseline_max_abs_error_pct"] = round(base_max_err, 3)
            best = baseline
            best_score = base_score
            best_rec = base_recs[0]
            # ---- coordinate search
            for r in range(self.search_rounds):
                dim = TUNE_ORDER[r % len(TUNE_ORDER)]
                cycle = r // len(TUNE_ORDER)
                sign = TUNE_PREFERRED_SIGN[dim] if cycle % 2 == 0 else -TUNE_PREFERRED_SIGN[dim]
                proposal = adjust_param(best, dim, sign * TUNE_STEPS[dim])
                if abs(getattr(proposal, dim) - getattr(best, dim)) < 1e-9:
                    self.log(f"[{idx:02d}] skip {dim} (at bound)")
                    idx += 1
                    continue
                # optional yaw drift guard
                cum_yaw = sum(abs(t.metrics.yaw_change_deg) for t in self.trials if t.metrics.valid)
                if cum_yaw > self.field.max_cumulative_yaw_deg:
                    raise TuningError(f"cumulative yaw change {cum_yaw:.2f} deg exceeds guard; stopping tuning")
                self._ensure_centered()
                flag = [False]
                rec = self._trial(idx, f"search-{dim}{'+' if sign > 0 else '-'}", proposal, flag)
                idx += 1
                if rec.metrics.valid and rec.return_ok and rec.metrics.score < best_score - self.min_improvement:
                    best = proposal
                    best_score = rec.metrics.score
                    best_rec = rec
                    flag[0] = True
                    rec.accepted_as_best = True
                    self.log(f"    ACCEPT {dim}{'+' if sign > 0 else '-'} new best score={best_score:.3f}")
                else:
                    # report already wrote accepted flag false; revert RAM params for safety
                    robot.set_params(best)
            # ---- independent validation of best candidate
            robot.set_params(best)
            val_recs = []
            for k in range(self.validation_trials):
                self._ensure_centered()
                val_recs.append(self._trial(idx, f"validate-best-{k + 1}", best))
                idx += 1
            valid_val = [r.metrics for r in val_recs if r.metrics.valid and r.return_ok]
            val_ok = len(valid_val) == len(val_recs) and len(valid_val) > 0
            val_score = (sum(m.score for m in valid_val) / len(valid_val)) if valid_val else 1.0e9
            val_max_err = max((m.max_abs_error_pct for m in valid_val), default=999.0)
            report["best_candidate_params"] = asdict(best)
            report["best_candidate_score"] = round(best_score, 4)
            report["validation_score"] = round(val_score, 4)
            report["validation_max_abs_error_pct"] = round(val_max_err, 3)
            improved = best != baseline and val_ok and val_score < base_score - self.min_improvement
            within_gate = val_ok and val_max_err <= self.acceptance_error_pct
            report["improved"] = bool(improved)
            report["validation_within_error_gate"] = bool(within_gate)
            if improved and within_gate:
                final_params = best
                accepted = True
                robot.set_params(final_params)
                saved = robot.save_and_verify(final_params)
                report["save"] = asdict(saved)
                if not saved.ok:
                    self.log(f"save/verify failed: {saved.message}; rolling back")
                    final_params = baseline
                    accepted = False
                    rolled_back = True
                    report["rolled_back_reason"] = "save/verify failed; rolled back to baseline"
                    robot.set_params(baseline)
                    rb = robot.save_and_verify(baseline)
                    report["rollback_save"] = asdict(rb)
            else:
                self.log("validation did not improve within gate; restoring baseline")
                final_params = baseline
                rolled_back = True
                robot.set_params(baseline)
                saved = robot.save_and_verify(baseline)
                report["save_baseline"] = asdict(saved)
                report["rolled_back_reason"] = (
                    "no improvement" if not improved else "validation error exceeded gate")
        except Exception as exc:  # keep report + safe state on any failure
            error = f"{type(exc).__name__}: {exc}"
            self.log(f"ERROR: {error}")
            try:
                robot.emergency_stop()
            except Exception:
                pass
            if baseline is not None:
                try:
                    robot.set_params(baseline)
                    report["params_restored_ram_after_error"] = asdict(baseline)
                except Exception:
                    pass
            final_params = baseline
            rolled_back = True
        finally:
            report["trials"] = [t.to_dict() for t in self.trials]
            report["error"] = error
            report["accepted"] = bool(accepted)
            report["rolled_back"] = bool(rolled_back)
            report["params_final"] = asdict(final_params) if final_params is not None else None
            report["finished_host"] = time.strftime("%Y-%m-%d %H:%M:%S")
            try:
                robot.stop_motion()
            except Exception:
                pass
            try:
                robot.close()
            except Exception:
                pass
            if self.outdir:
                rp = self.outdir / "autotune_report.json"
                rp.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
                self.log(f"report -> {rp}")
        return report


# ---------------------------------------------------------------------------
# Serial robot (real hardware)
# ---------------------------------------------------------------------------
class SerialRobot:
    def __init__(self, binary_port: str, console_port: str, *,
                 hz: int = TELEMETRY_HZ_DEFAULT, rate: float = 20.0,
                 field: FieldConfig | None = None, settle_s: float = 1.0,
                 reboot_cmd: str | None = None) -> None:
        self.binary_port = binary_port
        self.console_port = console_port
        self.hz = hz
        self.rate = rate
        self.field = field or FieldConfig()
        self.settle_s = settle_s
        self.reboot_cmd = reboot_cmd
        self.port = None
        self.console = None
        self.parser = FrameParser()
        self.latest: Telemetry | None = None
        self.rows: list[Telemetry] = []
        self.console_lines: list[str] = []
        self._cbuf = bytearray()
        self._pos_mm = 0.0
        self._last_tel: Telemetry | None = None

    # Robot protocol properties
    @property
    def position_mm(self) -> float:
        return self._pos_mm

    def _open_ports(self) -> None:
        import serial  # type: ignore[import-not-found]
        self.port = serial.Serial(self.binary_port, 115200, timeout=0, write_timeout=1,
                                  xonxoff=False, rtscts=False, dsrdtr=False)
        self.console = serial.Serial(self.console_port, 115200, timeout=0, write_timeout=1,
                                     xonxoff=False, rtscts=False, dsrdtr=False)
        self.port.reset_input_buffer()
        self.console.reset_input_buffer()
        self.parser = FrameParser()
        self._cbuf = bytearray()
        self._last_tel = None
        self.latest = None
        self.port.write(set_telemetry_hz_frame(self.hz))

    def connect(self) -> None:
        self._open_ports()
        if not self._wait_live(3.0):
            raise TuningError("no live telemetry v3 after opening binary port")

    def _close_ports(self) -> None:
        for p in (self.port, self.console):
            try:
                if p is not None:
                    p.close()
            except Exception:
                pass
        self.port = None
        self.console = None

    def close(self) -> None:
        self._close_ports()

    def _pump(self) -> None:
        # binary telemetry
        if self.port is not None:
            waiting = getattr(self.port, "in_waiting", 0)
            data = self.port.read(waiting or 256)
            if data:
                for frame in self.parser.feed(data):
                    if frame.cmd != CMD_TELEMETRY:
                        continue
                    try:
                        from .protocol import decode_telemetry
                        t = decode_telemetry(bytes(frame.payload))
                    except Exception:
                        continue
                    self._on_tel(t)
        # console lines
        if self.console is not None:
            data = self.console.read(4096)
            if data:
                self._cbuf.extend(data)
                while b"\n" in self._cbuf:
                    line, _, rest = self._cbuf.partition(b"\n")
                    self._cbuf = bytearray(rest)
                    self.console_lines.append(line.decode("ascii", "replace").rstrip("\r"))

    def _on_tel(self, t: Telemetry) -> None:
        self.latest = t
        self.rows.append(t)
        if self._last_tel is not None:
            dt_ms = (t.uptime_ms - self._last_tel.uptime_ms) & 0xFFFFFFFF
            if 0 < dt_ms <= 1000:
                v_avg = (t.meas_v_mm_s + self._last_tel.meas_v_mm_s) / 2.0
                self._pos_mm += v_avg * dt_ms / 1000.0
        self._last_tel = t

    def _wait_live(self, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        keys: list[tuple[int, int]] = []
        while time.monotonic() < deadline:
            self._pump()
            if self.latest is not None:
                k = (self.latest.uptime_ms, self.latest.sequence)
                if not keys or keys[-1] != k:
                    keys.append(k)
                if len(keys) >= 2 and keys[-1][0] > keys[-2][0]:
                    return True
            time.sleep(0.002)
        return self.latest is not None

    def _write_all_zeros(self, seconds: float) -> None:
        """Stream zero velocity commands at the control rate for `seconds`."""
        end = time.monotonic() + seconds
        period = 1.0 / self.rate
        next_send = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_send:
                self.port.write(velocity_frame(0, 0))
                next_send += period
                if next_send < now:
                    next_send = now + period
            self._pump()
            time.sleep(0.002)

    def _wait_uptime_cover(self, extra_ms: int = 300, timeout: float = 2.5) -> None:
        if self.latest is None:
            return
        target = self.latest.uptime_ms + extra_ms
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._pump()
            if self.latest is not None and ((self.latest.uptime_ms - target) & 0xFFFFFFFF) < 0x80000000:
                return
            time.sleep(0.002)

    # ---- console --------------------------------------------------------
    def _send_console(self, cmd: str) -> None:
        self.console.write((cmd + "\n").encode("ascii"))

    def _wait_line(self, needle: str, timeout: float, start_index: int) -> str | None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._pump()
            for i in range(start_index, len(self.console_lines)):
                if needle in self.console_lines[i]:
                    return self.console_lines[i]
            time.sleep(0.002)
        return None

    def get_params(self) -> TunableParams:
        self._pump()
        start = len(self.console_lines)
        self._send_console("dump")
        deadline = time.monotonic() + 2.0
        left = right = None
        while time.monotonic() < deadline and (left is None or right is None):
            self._pump()
            for line in self.console_lines[start:]:
                if line.startswith("param_l:"):
                    left = line
                elif line.startswith("param_r:"):
                    right = line
            time.sleep(0.002)
        if left is None or right is None:
            raise TuningError("dump did not return param_l/param_r")
        lv = [float(x) for x in left.split(":", 1)[1].split(",")]
        rv = [float(x) for x in right.split(":", 1)[1].split(",")]
        if any(abs(a - b) > 1e-3 for a, b in zip(lv, rv)):
            raise TuningError(f"left/right params differ: {lv} vs {rv}")
        kp, ki, kd, ff, deadband = lv
        return TunableParams(kp, ki, kd, ff, deadband)

    def set_params(self, params: TunableParams) -> None:
        if not params_in_tune_box(params):
            raise TuningError(f"refusing to write params outside tuning box: {params}")
        c = params.as_console()
        for side in (0, 1):
            start = len(self.console_lines)
            self._send_console(f"pid:{side},{c['kp']},{c['ki']},{c['kd']}")
            if self._wait_line("param:PID_OK", 1.0, start) is None:
                raise TuningError(f"pid:{side} not acknowledged")
            start = len(self.console_lines)
            self._send_console(f"ff:{side},{c['ff']},{c['deadband']}")
            if self._wait_line("param:FF_OK", 1.0, start) is None:
                raise TuningError(f"ff:{side} not acknowledged")

    def is_ready(self) -> bool:
        self._pump()
        t = self.latest
        return (t is not None and getattr(t, "version", 0) >= 3 and
                t.safety_state == SAFETY_STATE_READY and not t.estop_latched)

    # ---- motion ---------------------------------------------------------
    def run_step(self, v_signed_mm_s: int, hold_s: float) -> StepResult:
        if not self.is_ready():
            return StepResult([], False, "safety not READY before step")
        start_idx = len(self.rows)
        period = 1.0 / self.rate
        latched = False
        t_start = time.monotonic()
        next_send = t_start
        try:
            while True:
                now = time.monotonic()
                if now - t_start >= hold_s:
                    break
                if now >= next_send:
                    self.port.write(velocity_frame(int(v_signed_mm_s), 0))
                    next_send += period
                    if next_send < now:
                        next_send = now + period
                self._pump()
                if self.latest is not None and self.latest.safety_latched:
                    latched = True
                    break
                time.sleep(0.002)
        finally:
            zero_at = time.monotonic()
            next_send = zero_at
            while time.monotonic() - zero_at < self.settle_s:
                now = time.monotonic()
                if now >= next_send:
                    self.port.write(velocity_frame(0, 0))
                    next_send += period
                    if next_send < now:
                        next_send = now + period
                self._pump()
                time.sleep(0.002)
        self._wait_uptime_cover(400, 2.5)
        rows = self.rows[start_idx:]
        if latched or any(t.safety_latched for t in rows):
            return StepResult(rows, False, "safety latched during step", latched=True)
        if not any(t.cmd_v_mm_s == v_signed_mm_s for t in rows):
            return StepResult(rows, False, "firmware never accepted the command")
        return StepResult(rows, True)

    def return_to_origin(self, speed_mm_s: int, tolerance_mm: float = 25.0) -> ReturnResult:
        start_idx = len(self.rows)
        speed = abs(int(speed_mm_s))
        period = 1.0 / self.rate
        attempt = 0
        error = ""
        while abs(self._pos_mm) > tolerance_mm and attempt < 3:
            direction = -1 if self._pos_mm > 0 else 1
            cmd = direction * speed
            t0 = time.monotonic()
            next_send = t0
            deadline = t0 + 8.0
            try:
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if now >= next_send:
                        self.port.write(velocity_frame(cmd, 0))
                        next_send += period
                        if next_send < now:
                            next_send = now + period
                    self._pump()
                    if self.latest is not None and self.latest.safety_latched:
                        error = "safety latched during return"
                        break
                    if direction < 0 and self._pos_mm <= tolerance_mm:
                        break
                    if direction > 0 and self._pos_mm >= -tolerance_mm:
                        break
                    time.sleep(0.002)
                else:
                    error = "return timeout"
            finally:
                self._write_all_zeros(self.settle_s)
            self._wait_uptime_cover(350, 2.5)
            if error:
                break
            attempt += 1
        rows = self.rows[start_idx:]
        if error:
            return ReturnResult(False, self._pos_mm, error, rows)
        ok = abs(self._pos_mm) <= self.field.max_residual_mm
        return ReturnResult(ok, self._pos_mm, "" if ok else "residual offset too large", rows)

    def recover_from_latch(self) -> bool:
        self._pump()
        if self.latest is None:
            return False
        if not self.latest.safety_latched and not self.latest.estop_latched:
            return True
        for _ in range(2):
            self.port.write(clear_estop_frame())
            time.sleep(0.05)
            self._pump()
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                self._pump()
                if self.latest is not None and self.latest.safety_state == SAFETY_STATE_READY and not self.latest.estop_latched:
                    return True
                time.sleep(0.002)
        return False

    def save_and_verify(self, expected: TunableParams) -> SaveResult:
        # 1) save to Flash
        self._pump()
        start = len(self.console_lines)
        self._send_console("store:1")
        if self._wait_line("param:SAVED", 4.0, start) is None:
            return SaveResult(False, "store:1 did not confirm SAVED")
        # 2) reload from Flash into RAM, prove the record round-trip
        self._pump()
        start = len(self.console_lines)
        self._send_console("store:0")
        if self._wait_line("param:LOADED", 4.0, start) is None:
            return SaveResult(False, "store:0 reload did not confirm LOADED")
        reloaded = self.get_params()
        if reloaded != expected:
            return SaveResult(False, f"reload mismatch: got {reloaded}, expected {expected}", False)
        msg = "store:1 SAVED -> store:0 LOADED -> dump matches"
        rebooted = False
        if self.reboot_cmd:
            self._close_ports()
            try:
                proc = subprocess.run(self.reboot_cmd, shell=True, timeout=30,
                                      capture_output=True, text=True)
                if proc.returncode != 0:
                    return SaveResult(False, f"reboot command failed rc={proc.returncode}: {proc.stderr[-200:]}", True)
            except Exception as exc:
                return SaveResult(False, f"reboot command error: {exc}", True)
            time.sleep(1.0)
            self.rows = []
            self.console_lines = []
            self._pos_mm = 0.0
            self._open_ports()
            if not self._wait_live(5.0):
                return SaveResult(False, "no telemetry after reboot", True)
            after = self.get_params()
            if after != expected:
                return SaveResult(False, f"after reboot params differ: got {after}", True)
            rebooted = True
            msg += "; reboot -> dump matches"
        return SaveResult(True, msg, True, ) if not rebooted else SaveResult(True, msg, True)

    def stop_motion(self) -> None:
        try:
            if self.port is not None:
                for _ in range(3):
                    self.port.write(velocity_frame(0, 0))
        except Exception:
            pass

    def emergency_stop(self) -> None:
        try:
            if self.port is not None:
                for _ in range(3):
                    self.port.write(estop_frame())
                    time.sleep(0.01)
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Deterministic simulated robot (offline orchestration tests / --simulate)
# ---------------------------------------------------------------------------
class SimRobot:
    """Small deterministic plant used only for offline testing of Tuner.

    Steady gain, time constant and ripple depend on the tunable parameters so
    coordinate search can show measurable improvement. Safety stays READY.
    """

    def __init__(self, params: TunableParams | None = None,
                 field: FieldConfig | None = None) -> None:
        self.field = field or FieldConfig()
        self.params = params or TunableParams(3.5, 18.0, 0.0, 2.8, 30.0)
        self.saved_params: TunableParams | None = None
        self._pos_mm = 0.0
        self.uptime_ms = 0
        self.sequence = 0
        self._rpm = 0.0
        self._target_ramp = 0.0
        self._yaw = 0.0
        self._v_cmd = 0
        self._connected = False
        self.saved_events: list[str] = []
        self.max_abs_position_mm = 0.0
        self.latched = False
        self._step_energy: dict[str, float] = {}
        self.rows: list[Telemetry] = []

    @property
    def position_mm(self) -> float:
        return self._pos_mm

    def connect(self) -> None:
        self._connected = True

    def close(self) -> None:
        self._connected = False

    def get_params(self) -> TunableParams:
        return self.params

    def set_params(self, params: TunableParams) -> None:
        if not params_in_tune_box(params):
            raise TuningError(f"sim refuses params outside box: {params}")
        self.params = params

    def is_ready(self) -> bool:
        return not self.latched

    def _gain(self) -> float:
        p = self.params
        return 0.82 + 0.02 * p.kp + 0.003 * p.ki + 0.015 * p.ff - 0.0008 * p.deadband

    def _tau_s(self) -> float:
        p = self.params
        return 0.35 / (1.0 + 0.08 * p.kp + 0.02 * p.ki)

    def _ripple_rpm(self) -> float:
        p = self.params
        return 0.10 + 0.006 * p.deadband

    def _tick(self, dt_ms: int = 50) -> Telemetry:
        dt = dt_ms / 1000.0
        target_cmd = self._v_cmd * 60.0 / (PI * WHEEL_D_MM)
        slew = RPM_SLEW * dt
        if self._target_ramp < target_cmd:
            self._target_ramp = min(target_cmd, self._target_ramp + slew)
        else:
            self._target_ramp = max(target_cmd, self._target_ramp - slew)
        gain = self._gain()
        tau = self._tau_s()
        steady = self._target_ramp * gain
        self._rpm += (steady - self._rpm) * min(1.0, dt / tau)
        t_s = self.uptime_ms / 1000.0
        # deterministic ripple + slight left/right difference
        ripple = self._ripple_rpm() * math.sin(2.0 * PI * 0.8 * t_s + 0.3)
        rpm_l = self._rpm + ripple
        rpm_r = self._rpm - ripple * 0.8 + 0.02 * self._rpm
        # yaw drift proportional to travel direction/asymmetry (small, deg/s)
        v_avg = (rpm_l + rpm_r) * 0.5 * PI * WHEEL_D_MM / 60.0
        self._yaw += v_avg * dt * 0.003
        self.uptime_ms += dt_ms
        self.sequence += 1
        self._pos_mm += v_avg * dt
        self.max_abs_position_mm = max(self.max_abs_position_mm, abs(self._pos_mm))
        meas_v = int(round((rpm_l * PI * WHEEL_D_MM / 60.0 + rpm_r * PI * WHEEL_D_MM / 60.0) * 0.5))
        t = Telemetry(
            version=3, flags=4, mode=0, sequence=self.sequence, uptime_ms=self.uptime_ms,
            estop_count=0, ctrl_overruns=0, ctrl_max_late_ms=1, telemetry_hz=20,
            cmd_v_mm_s=self._v_cmd, cmd_w_mrad_s=0,
            meas_v_mm_s=meas_v, meas_w_mrad_s=0,
            meas_rpm_left=rpm_l, meas_rpm_right=rpm_r,
            target_rpm_left=int(round(self._target_ramp)), target_rpm_right=int(round(self._target_ramp)),
            duty_left=int(round(rpm_l * self.params.ff)), duty_right=int(round(rpm_r * self.params.ff)),
            yaw_deg=self._yaw % 360.0, imu_age_ms=5, telemetry_drops=0,
            safety_state=1, safety_coverage_pct=100, safety_fresh_sectors=72,
            safety_flags=0, safety_reason=0, safety_nearest_mm=1500,
            safety_nearest_angle_cdeg=0, safety_front_mm=1100,
            safety_frame_age_ms=2, safety_latch_count=0, safety_max_latency_ms=3,
            safety_last_brake_ms=0xFFFFFFFF, safety_last_brake_age_ms=65535,
        )
        self.rows.append(t)
        if len(self.rows) > 4000:
            self.rows = self.rows[-2000:]
        return t

    def run_step(self, v_signed_mm_s: int, hold_s: float) -> StepResult:
        if not self.is_ready():
            return StepResult([], False, "sim latched", True)
        start_len = len(self.rows)
        self.rows = []
        self._v_cmd = int(v_signed_mm_s)
        n_hold = max(1, int(round(hold_s / 0.05)))
        out: list[Telemetry] = []
        for _ in range(n_hold):
            out.append(self._tick())
        self._v_cmd = 0
        for _ in range(int(round(max(1.0, self.settle_s if hasattr(self, "settle_s") else 1.0) / 0.05))):
            out.append(self._tick())
        # budget sanity for safety: never exceed virtual field
        if abs(self._pos_mm) > self.field.half_length_mm - self.field.body_half_length_mm:
            raise TuningError("SimRobot left virtual field (budget bug)")
        self._win_rows = out
        return StepResult(out, True)

    def return_to_origin(self, speed_mm_s: int, tolerance_mm: float = 25.0) -> ReturnResult:
        out: list[Telemetry] = []
        attempts = 0
        while abs(self._pos_mm) > tolerance_mm and attempts < 3:
            direction = -1 if self._pos_mm > 0 else 1
            self._v_cmd = direction * abs(int(speed_mm_s))
            steps = 0
            while abs(self._pos_mm) > tolerance_mm and steps < 200:
                out.append(self._tick())
                steps += 1
            self._v_cmd = 0
            for _ in range(int(round(1.0 / 0.05))):
                out.append(self._tick())
            attempts += 1
        ok = abs(self._pos_mm) <= self.field.max_residual_mm
        return ReturnResult(ok, self._pos_mm, "" if ok else "sim residual", out)

    def recover_from_latch(self) -> bool:
        self.latched = False
        return True

    def save_and_verify(self, expected: TunableParams) -> SaveResult:
        if self.params != expected:
            return SaveResult(False, "sim save expected != current")
        self.saved_params = expected
        self.saved_events.append(f"saved {expected}")
        return SaveResult(True, "sim saved+reloaded", True)

    def stop_motion(self) -> None:
        self._v_cmd = 0

    def emergency_stop(self) -> None:
        self._v_cmd = 0
        self.latched = True


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="gc-autotune", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--simulate", action="store_true", help="use deterministic SimRobot (offline)")
    p.add_argument("--binary-port", default="COM18")
    p.add_argument("--console-port", default="COM30")
    p.add_argument("--outdir", default="reports/autotune_run")
    p.add_argument("--nominal-speed", type=int, default=150, help="mm/s nominal tuning speed")
    p.add_argument("--hold", type=float, default=1.0, help="seconds at nominal speed per trial")
    p.add_argument("--baseline-trials", type=int, default=2)
    p.add_argument("--search-rounds", type=int, default=12)
    p.add_argument("--validation-trials", type=int, default=2)
    p.add_argument("--steady-window", type=float, default=0.4)
    p.add_argument("--acceptance-error-pct", type=float, default=10.0)
    p.add_argument("--min-improvement", type=float, default=0.1)
    p.add_argument("--field-half-length", type=float, default=1250.0)
    p.add_argument("--field-half-width", type=float, default=750.0)
    p.add_argument("--confirm-field-clear", action="store_true",
                   help="REQUIRED for hardware: operator confirms 1.5x2.5m field clear, robot at centre, physical guard ready")
    p.add_argument("--reboot-cmd", default=None,
                   help="optional shell command that power-cycles/resets firmware before dump verification")
    return p


def main(argv: Iterable[str] | None = None) -> int:
    args = build_parser().parse_args(list(argv) if argv is not None else None)
    field = FieldConfig(half_length_mm=args.field_half_length, half_width_mm=args.field_half_width)
    if not args.simulate and not args.confirm_field_clear:
        print("refusing hardware autotune: pass --confirm-field-clear only after the 1.5x2.5 m "
              "field is clear, the robot is centred and a physical guard/kill switch is ready.",
              file=sys.stderr)
        return 2
    if args.simulate:
        robot: Robot = SimRobot(field=field)
    else:
        robot = SerialRobot(args.binary_port, args.console_port, field=field,
                            reboot_cmd=args.reboot_cmd)
    tuner = Tuner(robot, field, nominal_speed_mm_s=args.nominal_speed, hold_s=args.hold,
                  baseline_trials=args.baseline_trials, search_rounds=args.search_rounds,
                  validation_trials=args.validation_trials, steady_window_s=args.steady_window,
                  acceptance_error_pct=args.acceptance_error_pct,
                  min_improvement=args.min_improvement, outdir=args.outdir)
    report = tuner.run()
    print(json.dumps({k: report.get(k) for k in (
        "accepted", "rolled_back", "error", "params_baseline", "best_candidate_params",
        "params_final", "baseline_score", "best_candidate_score", "validation_score",
        "validation_max_abs_error_pct", "save", "rolled_back_reason")}, ensure_ascii=False, indent=2))
    if report.get("error") or not report.get("accepted"):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
