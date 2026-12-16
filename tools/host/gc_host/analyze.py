"""Offline metrics for `gc-host step` telemetry CSV files.

Usage:
    python -m gc_host.analyze reports/step.csv [--json]

The tool never opens a serial port. It checks data integrity and reports
overshoot, rise, steady-state error and settling time for the `on` phase.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
from typing import Any, Iterable


def _num(row: dict[str, str], key: str) -> float:
    return float(row[key])


def _integrity(rows: list[dict[str, str]]) -> dict[str, Any]:
    seqs = [int(r["sequence"]) for r in rows]
    gaps = []
    for i in range(1, len(seqs)):
        delta = seqs[i] - seqs[i - 1]
        if delta != 1:
            gaps.append({"row": i, "previous": seqs[i - 1], "next": seqs[i], "delta": delta})
    uptime = [int(r["uptime_ms"]) for r in rows]
    host = [_num(r, "host_time_s") for r in rows]
    return {
        "rows": len(rows),
        "sequence_first": seqs[0],
        "sequence_last": seqs[-1],
        "sequence_gaps": gaps,
        "sequence_missing": sum(max(0, g["delta"] - 1) for g in gaps),
        "uptime_ms_span": uptime[-1] - uptime[0],
        "host_s_span": round(host[-1] - host[0], 4),
        "max_ctrl_overruns": max(int(r["ctrl_overruns"]) for r in rows),
        "max_ctrl_late_ms": max(int(r["ctrl_max_late_ms"]) for r in rows),
        "max_telemetry_drops": max(int(r["telemetry_drops"]) for r in rows),
        "telemetry_hz_seen": sorted({int(r["telemetry_hz"]) for r in rows}),
        "flags_seen": sorted({int(r["flags"]) for r in rows}),
        "any_estop": any(int(r["flags"]) & 1 for r in rows),
    }


def _wheel_metrics(
    rows: list[dict[str, str]],
    wheel: str,
    t0: float,
    steady_window_s: float,
    band_fraction: float,
    band_floor_rpm: float,
) -> dict[str, Any]:
    key = "meas_rpm_" + wheel
    duty_key = "duty_" + wheel
    on = [r for r in rows if r.get("phase") == "on"]
    target_signed = _num(on[-1], "target_rpm_" + wheel)
    if target_signed == 0:
        raise ValueError(f"on phase has zero target for {wheel}")
    sign = 1.0 if target_signed > 0 else -1.0
    target = abs(target_signed)
    vals = [(r, _num(r, key)) for r in on]
    peak = max(sign * v for _, v in vals)
    overshoot = max(0.0, peak - target)

    def first_reach(frac: float) -> float | None:
        for r, v in vals:
            if sign * v >= frac * target:
                return _num(r, "host_time_s") - t0
        return None

    t10 = first_reach(0.1)
    t90 = first_reach(0.9)
    end_t = _num(on[-1], "host_time_s")
    steady = [v for r, v in vals if _num(r, "host_time_s") >= end_t - steady_window_s]
    duties = [int(float(r[duty_key])) for r in on if _num(r, "host_time_s") >= end_t - steady_window_s]
    tolerance = max(target * band_fraction, band_floor_rpm)
    outside = [(r, v) for r, v in vals if abs(abs(v) - target) > tolerance]
    settling_ms: float | None = None
    if not outside:
        settling_ms = 0.0
    elif _num(outside[-1][0], "host_time_s") < end_t:
        settling_ms = (_num(outside[-1][0], "host_time_s") - t0) * 1000.0
    return {
        "target_rpm": target_signed,
        "peak_abs_rpm": round(peak, 4),
        "overshoot_rpm": round(overshoot, 4),
        "overshoot_pct": round(overshoot / target * 100.0, 3),
        "rise_10_90_ms": round((t90 - t10) * 1000.0, 2) if t10 is not None and t90 is not None else None,
        "steady_mean_rpm": round(statistics.mean(steady), 4),
        "steady_std_rpm": round(statistics.pstdev(steady), 4),
        "steady_error_rpm": round(statistics.mean(steady) - target_signed, 4),
        "steady_mean_duty": round(statistics.mean(duties), 2),
        "settle_band_pct": round(tolerance / target * 100.0, 2),
        "settle_ms": None if settling_ms is None else round(settling_ms, 2),
        "settled_before_on_end": settling_ms is not None,
    }


def _heading_metrics(rows: list[dict[str, str]], t0: float, steady_window_s: float) -> dict[str, Any] | None:
    keys = {"mode", "yaw_target_cdeg", "yaw_error_cdeg", "yaw_cmd_mrad_s"}
    if not keys.issubset(rows[0].keys()):
        return None
    on = [r for r in rows if r.get("phase") == "on"]
    modes = [int(float(r["mode"])) for r in on]
    if 1 not in modes:
        return None
    errors_deg = [float(r["yaw_error_cdeg"]) / 100.0 for r in on]
    cmd_mrad = [float(r["yaw_cmd_mrad_s"]) for r in on]
    end_t = _num(on[-1], "host_time_s")
    steady = [
        e for r, e in zip(on, errors_deg)
        if _num(r, "host_time_s") >= end_t - steady_window_s
    ]
    return {
        "on_samples": len(on),
        "mode_counts": {str(m): modes.count(m) for m in sorted(set(modes))},
        "yaw_target_cdeg_seen": sorted({int(float(r["yaw_target_cdeg"])) for r in on}),
        "error_deg_mean_full": round(statistics.mean(errors_deg), 4),
        "error_deg_std_full": round(statistics.pstdev(errors_deg), 4),
        "error_deg_max_abs_full": round(max(abs(e) for e in errors_deg), 4),
        "steady_error_deg_mean": round(statistics.mean(steady), 4),
        "steady_error_deg_std": round(statistics.pstdev(steady), 4),
        "yaw_cmd_mrad_s_mean": round(statistics.mean(cmd_mrad), 2),
        "yaw_cmd_mrad_s_std": round(statistics.pstdev(cmd_mrad), 2),
        "yaw_cmd_mrad_s_min": round(min(cmd_mrad), 2),
        "yaw_cmd_mrad_s_max": round(max(cmd_mrad), 2),
        "yaw_cmd_saturated_samples": sum(1 for c in cmd_mrad if abs(c) >= 799),
    }


def analyze(rows: list[dict[str, str]], steady_window_s: float = 1.0,
            band_pct: float = 5.0, band_floor_rpm: float = 0.5) -> dict[str, Any]:
    if not rows:
        raise ValueError("empty CSV")
    required = {
        "host_time_s", "phase", "sequence", "uptime_ms", "flags",
        "telemetry_hz", "ctrl_overruns", "ctrl_max_late_ms", "telemetry_drops",
        "meas_rpm_left", "meas_rpm_right", "target_rpm_left", "target_rpm_right",
        "duty_left", "duty_right", "command_v_mm_s", "command_w_mrad_s",
    }
    missing = required.difference(rows[0].keys())
    if missing:
        raise ValueError(f"CSV missing columns: {sorted(missing)}")
    on = [r for r in rows if r.get("phase") == "on"]
    if not on:
        raise ValueError("CSV has no 'on' phase rows")
    active = [
        r for r in on
        if int(float(r["command_v_mm_s"])) != 0 or int(float(r["command_w_mrad_s"])) != 0
    ]
    if not active:
        raise ValueError("no nonzero command in on phase")
    t0 = _num(active[0], "host_time_s")
    result = {
        "integrity": _integrity(rows),
        "command_start_host_s": t0,
        "command_v_mm_s": int(float(active[-1]["command_v_mm_s"])),
        "command_w_mrad_s": int(float(active[-1]["command_w_mrad_s"])),
        "left": _wheel_metrics(rows, "left", t0, steady_window_s, band_pct / 100.0, band_floor_rpm),
        "right": _wheel_metrics(rows, "right", t0, steady_window_s, band_pct / 100.0, band_floor_rpm),
    }
    heading = _heading_metrics(rows, t0, steady_window_s)
    if heading is not None:
        result["heading"] = heading
    return result


def _print_human(result: dict[str, Any]) -> None:
    integ = result["integrity"]
    print(
        f"rows={integ['rows']} host_span={integ['host_s_span']}s "
        f"uptime_span={integ['uptime_ms_span']}ms seq={integ['sequence_first']}..{integ['sequence_last']} "
        f"gaps={len(integ['sequence_gaps'])} missing={integ['sequence_missing']} "
        f"overruns={integ['max_ctrl_overruns']} max_late={integ['max_ctrl_late_ms']}ms "
        f"telemetry_drops={integ['max_telemetry_drops']}"
    )
    for side in ("left", "right"):
        m = result[side]
        print(
            f"{side}: target={m['target_rpm']}rpm peak={m['peak_abs_rpm']} "
            f"overshoot={m['overshoot_pct']}% rise10-90={m['rise_10_90_ms']}ms "
            f"steady={m['steady_mean_rpm']}±{m['steady_std_rpm']}rpm "
            f"error={m['steady_error_rpm']}rpm duty={m['steady_mean_duty']} "
            f"settle({m['settle_band_pct']}%)={m['settle_ms']}ms"
        )
    heading = result.get("heading")
    if heading:
        print(
            f"heading: modes={heading['mode_counts']} target_cdeg={heading['yaw_target_cdeg_seen']} "
            f"err(full)={heading['error_deg_mean_full']}±{heading['error_deg_std_full']}° "
            f"max|err|={heading['error_deg_max_abs_full']}° "
            f"steady_err={heading['steady_error_deg_mean']}±{heading['steady_error_deg_std']}° "
            f"yaw_cmd={heading['yaw_cmd_mrad_s_mean']}±{heading['yaw_cmd_mrad_s_std']}mrad/s "
            f"range=[{heading['yaw_cmd_mrad_s_min']},{heading['yaw_cmd_mrad_s_max']}] "
            f"sat_samples={heading['yaw_cmd_saturated_samples']}"
        )


def main(argv: Iterable[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--steady-window", type=float, default=1.0, help="seconds before on-phase end")
    parser.add_argument("--band-pct", type=float, default=5.0, help="settling band percent of target")
    parser.add_argument("--band-floor", type=float, default=0.5, help="minimum settling band in rpm")
    parser.add_argument("--json", action="store_true", help="print machine-readable JSON")
    args = parser.parse_args(list(argv) if argv is not None else None)
    with args.csv.open(newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    try:
        result = analyze(rows, args.steady_window, args.band_pct, args.band_floor)
    except (ValueError, KeyError, ZeroDivisionError) as exc:
        print(f"error: {exc}")
        return 2
    if args.json:
        print(json.dumps(result, indent=2, ensure_ascii=False))
    else:
        _print_human(result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
