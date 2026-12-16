"""Measure what a recorded N10 RISK_LATCHED event did to the vehicle.

This is an OFFLINE evidence checker for CSV files written by
``gc_host.safety_bench wait-risk`` (v3 telemetry).  It does not command motion
or decide that a physical test is safe.

The firmware timestamps (uptime_ms / safety_last_brake_ms) are authoritative;
host_time_s is only for the report and can be delayed by WCH USB buffering.
Encoder-integrated travel is an estimate from the telemetry's low-pass rpm, not
an external ground-truth position.  N10 front distance is also an estimate with
sensor noise; the obstacle should stay stationary after the latch for it to be
a meaningful clearance observation.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from typing import Any

from .analyze import WHEEL_D_M
from .protocol import (
    SAFETY_REASON_RISK_FRONT,
    SAFETY_STATE_FAULT_LATCHED,
    SAFETY_STATE_READY,
    SAFETY_STATE_RISK_LATCHED,
)

NO_BRAKE_MS = 0xFFFFFFFF
NO_FRONT_MM = 0xFFFF
RPM_STOP_THRESHOLD = 5.0


def analyze_stopping(rows: list[dict[str, str]]) -> dict[str, Any]:
    """Return timing, encoder travel and N10 clearance around the first latch."""
    required = {
        "uptime_ms", "safety_state", "safety_reason", "safety_front_mm",
        "safety_nearest_mm", "safety_nearest_angle_cdeg", "safety_last_brake_ms",
        "meas_rpm_left", "meas_rpm_right", "duty_left", "duty_right",
        "cmd_v_mm_s", "cmd_w_mrad_s", "safety_frame_age_ms",
    }
    if not rows:
        raise ValueError("empty CSV")
    missing = required.difference(rows[0])
    if missing:
        raise ValueError(f"not a v3 safety CSV; missing columns: {sorted(missing)}")
    ordered = sorted(rows, key=lambda r: int(r["uptime_ms"]))
    if len({int(r["uptime_ms"]) for r in ordered}) != len(ordered):
        raise ValueError("duplicate uptime_ms samples")
    states = [int(float(r["safety_state"])) for r in ordered]
    try:
        latch_idx = states.index(SAFETY_STATE_RISK_LATCHED)
    except ValueError as exc:
        raise ValueError("no RISK_LATCHED sample in CSV") from exc
    trigger = ordered[latch_idx]
    trigger_ms = int(trigger["uptime_ms"])
    brake_ms = int(float(trigger["safety_last_brake_ms"]))
    if brake_ms == NO_BRAKE_MS or brake_ms > trigger_ms:
        brake_ms = None

    def rpm(r: dict[str, str]) -> tuple[float, float]:
        return float(r["meas_rpm_left"]), float(r["meas_rpm_right"])

    def below_stop_threshold(r: dict[str, str]) -> bool:
        left, right = rpm(r)
        return abs(left) < RPM_STOP_THRESHOLD and abs(right) < RPM_STOP_THRESHOLD

    stop_idx: int | None = None
    for i in range(latch_idx + 1, len(ordered)):
        if below_stop_threshold(ordered[i]):
            stop_idx = i
            break
    after = ordered[latch_idx + 1:]
    auto_recovered = any(int(float(r["safety_state"])) == SAFETY_STATE_READY for r in after)
    stayed_latched = bool(after) and all(int(float(r["safety_state"])) in (
        SAFETY_STATE_RISK_LATCHED, SAFETY_STATE_FAULT_LATCHED,
    ) for r in after)
    nonzero_duty_after = any(
        int(float(r["duty_left"])) != 0 or int(float(r["duty_right"])) != 0
        for r in ordered[latch_idx:]
    )
    nonzero_cmd_after_samples = sum(
        1 for r in after if int(float(r["cmd_v_mm_s"])) != 0 or int(float(r["cmd_w_mrad_s"])) != 0
    )

    # Trapezoid integration of measured wheel velocity from the sample before
    # the first latched observation through the first sample below 5 rpm.
    # This conservative window includes up to one telemetry period before the
    # observed latch; it uses low-pass telemetry and is not a ruler measurement.
    window_start = max(0, latch_idx - 1)
    window_end = stop_idx if stop_idx is not None else len(ordered) - 1
    travel_left = travel_right = 0.0
    for a, b in zip(ordered[window_start:window_end], ordered[window_start + 1:window_end + 1]):
        dt_s = (int(b["uptime_ms"]) - int(a["uptime_ms"])) / 1000.0
        if dt_s <= 0:
            continue
        la, ra = rpm(a)
        lb, rb = rpm(b)
        travel_left += (la + lb) / 2.0 / 60.0 * math.pi * WHEEL_D_M * dt_s * 1000.0
        travel_right += (ra + rb) / 2.0 / 60.0 * math.pi * WHEEL_D_M * dt_s * 1000.0

    front_values = [int(float(r["safety_front_mm"])) for r in ordered[latch_idx:]
                    if int(float(r["safety_front_mm"])) not in (0, NO_FRONT_MM)]
    front_at = int(float(trigger["safety_front_mm"]))
    front_min = min(front_values) if front_values else None
    # After the first below-5rpm sample, variation indicates sensor noise or a
    # moved obstacle rather than vehicle travel. It is reported as a warning.
    after_stop_front = [
        int(float(r["safety_front_mm"])) for r in ordered[stop_idx:]
        if int(float(r["safety_front_mm"])) not in (0, NO_FRONT_MM)
    ] if stop_idx is not None else []
    rpm_after_stop = [
        max(abs(v) for v in rpm(r)) for r in ordered[stop_idx + 1:]
    ] if stop_idx is not None else []
    stop = ordered[stop_idx] if stop_idx is not None else None
    positive_dts = [
        int(b["uptime_ms"]) - int(a["uptime_ms"])
        for a, b in zip(ordered, ordered[1:])
        if int(b["uptime_ms"]) > int(a["uptime_ms"])
    ]
    after_stop_front_span = (
        max(after_stop_front) - min(after_stop_front) if after_stop_front else None
    )
    result: dict[str, Any] = {
        "rows": len(ordered),
        "firmware_uptime_span_ms": int(ordered[-1]["uptime_ms"]) - int(ordered[0]["uptime_ms"]),
        "trigger_observed_uptime_ms": trigger_ms,
        "trigger_last_brake_ms": brake_ms,
        "trigger_state": int(float(trigger["safety_state"])),
        "trigger_reason": int(float(trigger["safety_reason"])),
        "trigger_front_risk": bool(int(float(trigger["safety_reason"])) & SAFETY_REASON_RISK_FRONT),
        "trigger_front_mm": front_at,
        "trigger_nearest_mm": int(float(trigger["safety_nearest_mm"])),
        "trigger_nearest_angle_cdeg": int(float(trigger["safety_nearest_angle_cdeg"])),
        "trigger_frame_age_ms": int(float(trigger["safety_frame_age_ms"])),
        "trigger_meas_rpm_left": rpm(trigger)[0],
        "trigger_meas_rpm_right": rpm(trigger)[1],
        "stopped_sample_uptime_ms": int(stop["uptime_ms"]) if stop is not None else None,
        "latched_observation_to_below5_ms": (
            int(stop["uptime_ms"]) - trigger_ms if stop is not None else None
        ),
        "brake_timestamp_to_below5_ms": (
            int(stop["uptime_ms"]) - brake_ms if stop is not None and brake_ms is not None else None
        ),
        "stop_threshold_rpm": RPM_STOP_THRESHOLD,
        "sample_period_hint_ms": statistics.median(positive_dts) if positive_dts else None,
        "encoder_displacement_prev_sample_to_stop_mm": round((travel_left + travel_right) / 2.0, 3),
        "encoder_displacement_left_mm": round(travel_left, 3),
        "encoder_displacement_right_mm": round(travel_right, 3),
        "encoder_window_start_ms": int(ordered[window_start]["uptime_ms"]),
        "encoder_window_end_ms": int(ordered[window_end]["uptime_ms"]),
        "n10_front_min_seen_from_latch_mm": front_min,
        "n10_front_closing_from_latch_observation_mm": (
            front_at - front_min if front_min is not None else None
        ),
        "n10_front_after_stop_min_mm": min(after_stop_front) if after_stop_front else None,
        "n10_front_after_stop_max_mm": max(after_stop_front) if after_stop_front else None,
        "n10_front_after_stop_span_mm": after_stop_front_span,
        "auto_recovered": auto_recovered,
        "stayed_latched_after_trigger": stayed_latched,
        "nonzero_duty_after_trigger_observed": nonzero_duty_after,
        "effective_nonzero_cmd_after_trigger_samples": nonzero_cmd_after_samples,
        "max_abs_rpm_after_below5_sample": max(rpm_after_stop) if rpm_after_stop else None,
        "final_state": states[-1],
        "final_reason": int(float(ordered[-1]["safety_reason"])),
        "notes": [
            "encoder distance uses low-pass telemetry and includes up to one sample before the latch observation",
            "N10 front distance is a noisy sensor estimate, not a ruler; keep obstacle stationary after latch",
            "sample period quantizes stop timing; this checker makes no physical-safety certification",
        ],
    }
    result["n10_clearance_observation_stable_hint"] = (
        after_stop_front_span is not None and after_stop_front_span <= 10
    )
    result["ground_measurement_ready_hint"] = bool(
        result["stayed_latched_after_trigger"]
        and result["n10_clearance_observation_stable_hint"]
        and front_min is not None and front_min > 0
    )
    result["checks"] = {
        "front_risk_reason": result["trigger_front_risk"],
        "stopped_below_5rpm": stop is not None,
        "stayed_latched_monotonic": stayed_latched,
        "never_auto_recovered": not auto_recovered,
        "no_nonzero_duty_after_trigger": not nonzero_duty_after,
        "quiet_after_stop": bool(rpm_after_stop) and max(rpm_after_stop) < RPM_STOP_THRESHOLD,
        "n10_front_stays_positive": front_min is not None and front_min > 0,
    }
    result["ok_core"] = all(result["checks"].values())
    return result


def load_csv(path: str | Path) -> list[dict[str, str]]:
    with Path(path).open("r", encoding="utf-8-sig", newline="") as fh:
        return list(csv.DictReader(fh))


def _fmt(result: dict[str, Any]) -> str:
    def show(v: Any) -> str:
        return "n/a" if v is None else str(v)

    return "\n".join([
        f"rows={result['rows']} uptime_span={result['firmware_uptime_span_ms']}ms "
        f"trigger_reason=0x{result['trigger_reason']:04X} front_risk={result['trigger_front_risk']}",
        f"trigger: uptime={result['trigger_observed_uptime_ms']}ms last_brake={show(result['trigger_last_brake_ms'])}ms "
        f"rpm=({result['trigger_meas_rpm_left']:.2f},{result['trigger_meas_rpm_right']:.2f}) "
        f"front={result['trigger_front_mm']}mm nearest={result['trigger_nearest_mm']}mm"
        f"@{result['trigger_nearest_angle_cdeg']}cdeg frame_age={result['trigger_frame_age_ms']}ms",
        f"stop: first both|rpm|<{result['stop_threshold_rpm']} at {show(result['stopped_sample_uptime_ms'])}ms; "
        f"latched_observation_to_stop={show(result['latched_observation_to_below5_ms'])}ms "
        f"brake_timestamp_to_stop={show(result['brake_timestamp_to_below5_ms'])}ms "
        f"(sample period hint {show(result['sample_period_hint_ms'])}ms)",
        f"encoder travel: mean={result['encoder_displacement_prev_sample_to_stop_mm']}mm "
        f"L/R={result['encoder_displacement_left_mm']}/{result['encoder_displacement_right_mm']}mm "
        f"window={result['encoder_window_start_ms']}..{result['encoder_window_end_ms']}ms",
        f"N10 front: at_latch={result['trigger_front_mm']}mm min_seen={show(result['n10_front_min_seen_from_latch_mm'])}mm "
        f"closing={show(result['n10_front_closing_from_latch_observation_mm'])}mm "
        f"after_stop_min/max/span={show(result['n10_front_after_stop_min_mm'])}/"
        f"{show(result['n10_front_after_stop_max_mm'])}/{show(result['n10_front_after_stop_span_mm'])}mm",
        f"auto_recovered={result['auto_recovered']} stayed_latched={result['stayed_latched_after_trigger']} "
        f"nonzero_duty_after={result['nonzero_duty_after_trigger_observed']} "
        f"effective_nonzero_cmd_after_samples={result['effective_nonzero_cmd_after_trigger_samples']} "
        f"max|rpm|_after_stop={show(result['max_abs_rpm_after_below5_sample'])}",
        f"checks={result['checks']} ok_core={result['ok_core']}",
        f"n10_clearance_observation_stable_hint={result['n10_clearance_observation_stable_hint']} "
        f"ground_measurement_ready_hint={result['ground_measurement_ready_hint']} "
        "(stationary obstacle needed for clearance; not a ruler measurement)",
    ])


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="offline N10 latch/brake evidence summary (v3 CSV)")
    p.add_argument("csv")
    p.add_argument("--json", action="store_true", help="print machine-readable JSON")
    args = p.parse_args(argv)
    try:
        result = analyze_stopping(load_csv(args.csv))
    except (ValueError, KeyError, OSError) as exc:
        print(f"error: {exc}")
        return 2
    print(json.dumps(result, ensure_ascii=False, indent=2) if args.json else _fmt(result))
    return 0 if result["ok_core"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
