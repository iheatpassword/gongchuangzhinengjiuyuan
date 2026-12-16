"""Host-closed-loop in-place turn using direct-mode 0x01 (v=0, w) and IMU yaw.

This does NOT add a firmware pivot mode.  It streams v=0,w at 20 Hz, reads the
firmware yaw from the 20 Hz telemetry, runs a coarse approach at the maximum
angular command (|w|=3000 mrad/s) and finishes with small proportional pulses.
It records every decoded telemetry frame to CSV and aborts to a latched E-stop
on safety latch / lost telemetry / timeout.
"""
from __future__ import annotations

import argparse
import csv
import math
import time
from dataclasses import fields

from .cli import (_open_serial, _read_available, _telemetry_from_frame,
                  _wait_live_telemetry)
from .protocol import (FrameParser, Telemetry, estop_frame, velocity_frame,
                       yaw_release_frame)


def wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class Pivot:
    def __init__(self, port: str, csv_path: str | None, hz: int = 20):
        self.hz = hz
        self.port = _open_serial(port, 115200)
        self.parser = FrameParser()
        self.rows: list[Telemetry] = []
        self.csv_file = None
        self.writer = None
        if csv_path:
            self.csv_file = open(csv_path, "w", newline="", encoding="utf-8")
            self.writer = csv.DictWriter(
                self.csv_file, fieldnames=["host_time_s", "phase"] + [f.name for f in fields(Telemetry)])
            self.writer.writeheader()
        self.latest: Telemetry | None = None
        self.t0 = time.monotonic()
        self.latest = _wait_live_telemetry(self.port, self.parser, 3.0, hz)
        if self.latest is None:
            raise SystemExit("pivot: no live telemetry")
        self.port.write(yaw_release_frame())
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            self.pump("release")
            if self.latest is not None and self.latest.mode == 0:
                break
            time.sleep(0.002)
        if self.latest is None or self.latest.mode != 0:
            raise SystemExit("pivot: firmware did not enter DIRECT mode")

    def pump(self, phase: str) -> None:
        for frame in _read_available(self.port, self.parser):
            t = _telemetry_from_frame(frame)
            if t is not None:
                self.latest = t
                self.rows.append(t)
                if self.writer is not None:
                    row = {"host_time_s": f"{time.monotonic() - self.t0:.3f}", "phase": phase}
                    row.update(t.as_dict())
                    self.writer.writerow(row)
        if self.latest is not None:
            if self.latest.estop_latched or self.latest.safety_state != 1:
                raise SystemExit(
                    f"pivot: safety abort estop={int(self.latest.estop_latched)} "
                    f"safety={self.latest.safety_state} reason=0x{self.latest.safety_reason:04X}")

    def send(self, w_mrad: int, phase: str) -> None:
        self.port.write(velocity_frame(0, w_mrad))
        self.pump(phase)

    def zeros_for(self, seconds: float, phase: str) -> None:
        end = time.monotonic() + seconds
        next_send = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_send:
                self.port.write(velocity_frame(0, 0))
                next_send = now + 0.05
            self.pump(phase)
            time.sleep(0.002)

    def close(self, estop: bool = False) -> None:
        try:
            if estop:
                for _ in range(3):
                    self.port.write(estop_frame())
                    time.sleep(0.01)
            else:
                for _ in range(3):
                    self.port.write(velocity_frame(0, 0))
                    time.sleep(0.01)
        finally:
            self.port.close()
            if self.csv_file is not None:
                self.csv_file.close()

    def turn(self, delta_right_deg: float, tol_deg: float = 0.8,
             coarse_margin_deg: float = 14.0, timeout_s: float = 25.0,
             fine_min_mrad: float = 150.0) -> float:
        """Turn in place; positive = right/clockwise. Returns measured delta."""
        if self.latest is None:
            raise SystemExit("pivot: no telemetry")
        start_yaw = self.latest.yaw_deg
        t_start = time.monotonic()

        def delta() -> float:
            assert self.latest is not None
            return wrap180(self.latest.yaw_deg - start_yaw)

        # Coarse approach at the maximum angular command; stop early enough
        # to leave room for the coast after w->0.  For small corrections skip
        # the coarse phase entirely (a single 3000-mrad command is too big).
        if abs(delta_right_deg) > coarse_margin_deg:
            next_send = time.monotonic()
            while time.monotonic() - t_start < timeout_s:
                now = time.monotonic()
                if now >= next_send:
                    self.send(-3000 if delta_right_deg > 0 else 3000, "coarse")
                    next_send = now + 0.05
                self.pump("coarse")
                d = delta()
                if delta_right_deg > 0 and d >= delta_right_deg - coarse_margin_deg:
                    break
                if delta_right_deg < 0 and d <= delta_right_deg + coarse_margin_deg:
                    break
                time.sleep(0.002)
            else:
                raise SystemExit("pivot: coarse timeout")
            self.zeros_for(1.2, "settle1")
            print(f"pivot coarse: delta={delta():+.2f} deg after settle", flush=True)

        # Fine closed-loop proportional pulses (one outer iteration per settle).
        for cycle in range(8):
            err = delta_right_deg - delta()
            if abs(err) <= tol_deg:
                break
            t_end = time.monotonic() + 2.5
            next_send = time.monotonic()
            phase = f"fine{cycle}"
            while time.monotonic() < t_end:
                now = time.monotonic()
                err = delta_right_deg - delta()
                if abs(err) <= tol_deg * 0.6:
                    break
                mag = max(fine_min_mrad, min(600.0, 35.0 * abs(err)))
                if now >= next_send:
                    self.send(-int(round(mag)) if err > 0 else int(round(mag)), phase)
                    next_send = now + 0.05
                self.pump(phase)
                time.sleep(0.002)
            self.zeros_for(0.9, f"settle{cycle + 2}")
            print(f"pivot fine cycle {cycle}: delta={delta():+.2f} deg err={delta_right_deg - delta():+.2f}",
                  flush=True)

        self.zeros_for(0.5, "hold")
        final = delta()
        print(f"pivot done: requested {delta_right_deg:+.1f} deg, measured {final:+.2f} deg, "
              f"frames={len(self.rows)}", flush=True)
        return final


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default="COM18")
    p.add_argument("--delta-right-deg", type=float, required=True,
                   help="positive=right/clockwise, negative=left/counter-clockwise")
    p.add_argument("--csv")
    p.add_argument("--tol", type=float, default=0.8)
    p.add_argument("--fine-min-w", type=float, default=150.0)
    args = p.parse_args()
    pv = Pivot(args.port, args.csv)
    estop = True
    try:
        pv.turn(args.delta_right_deg, tol_deg=args.tol, fine_min_mrad=args.fine_min_w)
        estop = False
        return 0
    finally:
        pv.close(estop=estop)


if __name__ == "__main__":
    raise SystemExit(main())
