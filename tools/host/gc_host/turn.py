"""Binary 0x08 firmware-local in-place turn with automatic DONE/FAILED result.

Example:
    python -m gc_host.turn --port COM19 --ccw-cdeg 9000 \
        --csv reports/turn_left90.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import time
from dataclasses import fields

from .cli import _fmt_telemetry, _open_serial, _read_available, _telemetry_from_frame, _wait_live_telemetry
from .protocol import (
    FrameParser,
    Telemetry,
    estop_frame,
    set_telemetry_hz_frame,
    turn_frame,
    yaw_release_frame,
)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="COM19")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--ccw-cdeg", type=int, required=True, help="relative CCW angle, 0.01 deg; +left, -right")
    ap.add_argument("--hz", type=int, default=50, choices=range(1, 51))
    ap.add_argument("--timeout", type=float, default=15.0, help="host-side limit; firmware itself times out at 12 s")
    ap.add_argument("--csv")
    args = ap.parse_args()
    if not -18000 <= args.ccw_cdeg <= 18000:
        ap.error("--ccw-cdeg must be in -18000..18000")

    port = _open_serial(args.port, args.baud)
    parser = FrameParser()
    writer = None
    fh = None
    t0 = time.monotonic()
    latest: Telemetry | None = None
    try:
        latest = _wait_live_telemetry(port, parser, args.timeout, args.hz)
        if latest is None:
            print("refusing turn: no live telemetry", flush=True)
            return 2
        if latest.estop_latched or latest.safety_latched:
            print("refusing turn: stop/safety latch active", flush=True)
            return 3
        if latest.mode != 0:
            print(f"refusing turn: mode={latest.mode}, expected direct/idle", flush=True)
            return 3
        if args.csv:
            fh = open(args.csv, "w", newline="", encoding="utf-8")
            writer = csv.DictWriter(fh, fieldnames=["host_time_s", "phase"] + [f.name for f in fields(Telemetry)])
            writer.writeheader()

        def record(t: Telemetry, phase: str) -> None:
            if writer is not None:
                row = {"host_time_s": f"{time.monotonic() - t0:.4f}", "phase": phase}
                row.update(t.as_dict())
                writer.writerow(row)

        record(latest, "pre")
        baseline = latest
        port.write(turn_frame(args.ccw_cdeg))
        sent_at = time.monotonic()
        seen = False
        first_active_uptime: int | None = None
        in_band_since_uptime: int | None = None
        first_band_ms: int | None = None
        errors: list[float] = []
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            for frame in _read_available(port, parser):
                t = _telemetry_from_frame(frame)
                if t is None:
                    continue
                if t.uptime_ms < baseline.uptime_ms or t.sequence < baseline.sequence:
                    continue  # replayed pre-command sample
                latest = t
                record(t, "turn")
                if t.mode == 3:
                    if not seen:
                        first_active_uptime = t.uptime_ms
                    seen = True
                    e = t.yaw_error_cdeg / 100.0
                    errors.append(e)
                    if abs(e) <= 0.5:
                        if in_band_since_uptime is None:
                            in_band_since_uptime = t.uptime_ms
                        if first_band_ms is None:
                            first_band_ms = t.uptime_ms - (first_active_uptime or t.uptime_ms)
                    else:
                        in_band_since_uptime = None
                elif seen or t.turn_done or t.turn_failed:
                    break
            else:
                time.sleep(0.002)
                continue
            break

        terminal = latest
        done = terminal is not None and terminal.turn_done and not terminal.turn_failed and terminal.mode == 0
        failed = terminal is not None and (terminal.turn_failed or (seen and terminal.mode == 0 and not done))
        if not done and not failed:
            # No terminal state observed: revoke motion and latch E-stop for a human to clear.
            try:
                port.write(estop_frame())
                port.write(estop_frame())
                port.write(estop_frame())
            except Exception:
                pass
            print("turn terminal state not observed; E-stop sent", flush=True)
            return 4

        # Capture a short settled tail without ever sending another motion command.
        tail_until = time.monotonic() + 0.25
        while time.monotonic() < tail_until:
            for frame in _read_available(port, parser):
                t = _telemetry_from_frame(frame)
                if t is not None and latest is not None and t.uptime_ms >= latest.uptime_ms:
                    latest = t
                    record(t, "post")
            time.sleep(0.002)

        target = args.ccw_cdeg / 100.0
        overshoot = 0.0
        if errors:
            overshoot = max(0.0, -min(errors)) if target > 0 else (max(0.0, max(errors)) if target < 0 else 0.0)
        summary = {
            "ok": done,
            "failed": bool(failed),
            "ccw_cdeg": args.ccw_cdeg,
            "base_yaw_deg": round(float(baseline.yaw_deg), 3),
            "final_yaw_deg": round(float(latest.yaw_deg), 3) if latest else None,
            # The DONE telemetry has already reset heading state/mode0, so its
            # yaw_error_cdeg is 0 by construction. Report the last mode3 error.
            "final_error_cdeg": int(round(errors[-1] * 100.0)) if errors else None,
            "final_residual_deg": round((float(latest.yaw_deg) - float(baseline.yaw_deg) + 180.0) % 360.0 - 180.0 + target, 3) if latest else None,
            "first_mode3_uptime_ms": first_active_uptime,
            "terminal_uptime_ms": terminal.uptime_ms if terminal else None,
            "active_ms": (terminal.uptime_ms - first_active_uptime) if terminal and first_active_uptime is not None else None,
            "from_baseline_ms": (terminal.uptime_ms - baseline.uptime_ms) if terminal else None,
            "first_band_ms": first_band_ms,
            "overshoot_deg": round(overshoot, 3),
            "error_min_deg": round(min(errors), 3) if errors else None,
            "error_max_deg": round(max(errors), 3) if errors else None,
            "safety_state": terminal.safety_state if terminal else None,
            "latches": terminal.safety_latch_count if terminal else None,
            "overruns": terminal.ctrl_overruns if terminal else None,
            "mode": terminal.mode if terminal else None,
            "flags": int(terminal.flags) if terminal else None,
            "host_elapsed_s": round(time.monotonic() - sent_at, 3),
        }
        print(json.dumps(summary, ensure_ascii=False))
        if latest is not None:
            print(_fmt_telemetry(latest))
        return 0 if done else 5
    except KeyboardInterrupt:
        try:
            port.write(estop_frame())
            print("ESTOP sent after interrupted turn", flush=True)
        except Exception:
            pass
        return 130
    finally:
        try:
            port.close()
        except Exception:
            pass
        if fh is not None:
            fh.close()


if __name__ == "__main__":
    raise SystemExit(main())
