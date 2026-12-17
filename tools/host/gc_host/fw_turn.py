"""Send the firmware-local in-place turn command (USART1 text 'turn:<cdeg>').

Records COM18 telemetry (v4) to CSV, waits for the closed-loop turn to enter
and stay inside a settling band, then releases mode 3 with 0x07.
Run: python -m gc_host.fw_turn --ccw-cdeg 3000 --csv reports/x.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import time
from dataclasses import fields

from .cli import (_open_serial, _read_available, _telemetry_from_frame)
from .protocol import FrameParser, Telemetry, set_telemetry_hz_frame, yaw_release_frame


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="COM18")
    ap.add_argument("--console-port", default="COM30")
    ap.add_argument("--ccw-cdeg", type=int, required=True,
                    help="target relative CCW angle in 0.01 deg (positive=left/CCW)")
    ap.add_argument("--csv", required=True)
    ap.add_argument("--timeout", type=float, default=12.0)
    ap.add_argument("--band-deg", type=float, default=1.0)
    ap.add_argument("--dwell-s", type=float, default=1.0)
    ap.add_argument("--hz", type=int, default=20)
    args = ap.parse_args()

    p18 = _open_serial(args.port, 115200)
    p30 = _open_serial(args.console_port, 115200)
    parser = FrameParser()
    t0 = time.monotonic()
    f = open(args.csv, "w", newline="", encoding="utf-8")
    w = csv.DictWriter(f, fieldnames=["host_time_s", "phase"] + [x.name for x in fields(Telemetry)])
    w.writeheader()
    latest: Telemetry | None = None

    def pump(phase: str, dur: float) -> None:
        nonlocal latest
        end = time.monotonic() + dur
        while time.monotonic() < end:
            for fr in _read_available(p18, parser):
                t = _telemetry_from_frame(fr)
                if t is not None:
                    latest = t
                    d = {"host_time_s": f"{time.monotonic() - t0:.3f}", "phase": phase}
                    d.update(t.as_dict())
                    w.writerow(d)
            time.sleep(0.002)

    p18.write(set_telemetry_hz_frame(args.hz))
    pump("pre", 0.4)
    deadline = time.monotonic() + 3.0
    while latest is None and time.monotonic() < deadline:
        pump("pre", 0.05)
    if latest is None:
        p18.close(); p30.close(); f.close()
        raise SystemExit("no telemetry")
    base = latest.yaw_deg
    pre = latest
    assert p30 is not None
    p30.write(f"turn:{args.ccw_cdeg}\n".encode("ascii"))
    p30.flush()
    t1 = time.monotonic()
    seen = False
    in_band_since: float | None = None
    t_first_band: float | None = None
    t_settle: float | None = None
    min_e = 0.0
    max_e = -0.0
    first_sample = True
    while time.monotonic() - t1 < args.timeout:
        pump("turn", 0.02)
        if latest is None:
            continue
        if latest.mode == 3:
            seen = True
        elif seen:
            break
        if seen:
            e = latest.yaw_error_cdeg / 100.0
            if first_sample:
                # after mode 3 is seen, error may briefly be 0 in the transition frame
                first_sample = False
            min_e = min(min_e, e)
            max_e = max(max_e, e)
            inb = abs(e) <= args.band_deg
            now = time.monotonic()
            if inb:
                if in_band_since is None:
                    in_band_since = now
                if t_first_band is None:
                    t_first_band = now - t1
                if now - in_band_since >= args.dwell_s:
                    t_settle = now - t1
                    break
            else:
                in_band_since = None
    p18.write(yaw_release_frame())
    pump("post", 0.6)
    f.close(); p18.close(); p30.close()

    summary = {
        "ccw_cdeg": args.ccw_cdeg,
        "base_yaw_deg": round(base, 3),
        "final_yaw_deg": round(latest.yaw_deg, 3) if latest else None,
        "last_mode": latest.mode if latest else None,
        "last_error_cdeg": latest.yaw_error_cdeg if latest else None,
        "seen_mode3": seen,
        "t_first_band_s": round(t_first_band, 3) if t_first_band is not None else None,
        "t_settle_dwell_s": round(t_settle, 3) if t_settle is not None else None,
        "timeout": t_settle is None,
        "min_error_deg": min_e,
        "max_error_deg": max_e,
        "safety_last": latest.safety_state if latest else None,
        "latches": latest.safety_latch_count if latest else None,
        "overruns": latest.ctrl_overruns if latest else None,
    }
    print(json.dumps(summary, ensure_ascii=False))
    return 0 if (t_settle is not None and latest is not None and latest.mode == 0) else 1


if __name__ == "__main__":
    raise SystemExit(main())
