"""Bench evidence scripts for the N10 collision-safety layer (USART3 + USART1).

These tools are for RAISED-WHEEL bench validation or for controlled ground tests.
Firmware enforces the safety layer; this host tool only streams commands and
records every v3 telemetry frame to CSV.

Subcommands
  drive      stream v for a fixed time, then zero; expects safety stays READY
  wait-risk  stream v until safety latches RISK; stays in latched phase and
             verifies the latch is not auto-cleared (obstacle is inserted by hand)
  recover    send 0x04 clear, verify READY with NO automatic resume; optional
             new velocity pulse to prove a fresh command is required and works
  nodata     stream v, stop the N10 scanner via USART1 `n10:stop`, verify FAULT
             latch (NO_DATA), restart scanner, verify data returns but latch
             stays, then clear and verify no auto-resume.

All commands require telemetry v3 firmware and refuse to drive unless safety
state is READY and E-stop is clear.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import fields
import sys
import time
from pathlib import Path

from .cli import _fmt_telemetry, _open_serial, _read_available, _telemetry_from_frame
from .protocol import (
    SAFETY_REASON_COVERAGE,
    SAFETY_REASON_NO_DATA,
    SAFETY_STATE_FAULT_LATCHED,
    SAFETY_STATE_READY,
    SAFETY_STATE_RISK_LATCHED,
    TELEMETRY_HZ_DEFAULT,
    FrameParser,
    Telemetry,
    clear_estop_frame,
    set_telemetry_hz_frame,
    velocity_frame,
)


class Bench:
    def __init__(self, port_name: str, out_path: str, hz: int = TELEMETRY_HZ_DEFAULT):
        self.port = _open_serial(port_name, 115200)
        self.parser = FrameParser()
        self.hz = hz
        self.port.write(set_telemetry_hz_frame(hz))
        self.t0 = time.monotonic()
        self.phase = "init"
        self.latest: Telemetry | None = None
        self.rows: list[tuple[float, str, Telemetry]] = []
        self.out_path = Path(out_path)
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self.csv_file = self.out_path.open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(
            self.csv_file, fieldnames=["host_time_s", "phase"] + [f.name for f in fields(Telemetry)]
        )
        self.writer.writeheader()

    def now(self) -> float:
        return time.monotonic() - self.t0

    def pump(self) -> None:
        for frame in _read_available(self.port, self.parser):
            status = _telemetry_from_frame(frame)
            if status is None:
                continue
            self.latest = status
            self.rows.append((self.now(), self.phase, status))
            row = {"host_time_s": f"{self.now():.6f}", "phase": self.phase}
            row.update(status.as_dict())
            self.writer.writerow(row)
        self.csv_file.flush()

    def close(self) -> None:
        try:
            self.port.close()
        finally:
            self.csv_file.close()


def _live_latest(bench: Bench, timeout: float = 2.0) -> Telemetry | None:
    """Wait for a current telemetry frame (WCH batch backlog is drained first)."""
    deadline = time.monotonic() + timeout
    # The port may still deliver a few queued frames from before open; use the
    # firmware uptime: require two frames with increasing uptime while pumping.
    seen: list[tuple[int, int]] = []  # (uptime_ms, sequence)
    while time.monotonic() < deadline:
        bench.pump()
        if bench.latest is not None:
            key = (bench.latest.uptime_ms, bench.latest.sequence)
            if not seen or seen[-1] != key:
                seen.append(key)
            if len(seen) >= 2 and seen[-1][0] > seen[-2][0]:
                return bench.latest
        time.sleep(0.002)
    return bench.latest


def _require_ready(latest: Telemetry | None) -> bool:
    if latest is None:
        print("ERROR: no telemetry", file=sys.stderr)
        return False
    if getattr(latest, "version", 0) < 3:
        print(f"ERROR: telemetry v{latest.version} has no N10 safety layer", file=sys.stderr)
        return False
    if latest.estop_latched:
        print("ERROR: E-stop is latched; clear it before this test", file=sys.stderr)
        return False
    if latest.safety_state != SAFETY_STATE_READY:
        print(f"ERROR: safety not READY: {_fmt_telemetry(latest)}", file=sys.stderr)
        return False
    return True


def _send_zeros(bench: Bench, seconds: float, rate: float = 20.0, phase: str = "zero") -> None:
    bench.phase = phase
    end = time.monotonic() + seconds
    period = 1.0 / rate
    next_send = time.monotonic()
    while time.monotonic() < end:
        now = time.monotonic()
        if now >= next_send:
            bench.port.write(velocity_frame(0, 0))
            next_send += period
            if next_send < now:
                next_send = now + period
        bench.pump()
        time.sleep(0.002)


def _stream_velocity(bench: Bench, v: int, seconds: float, rate: float = 20.0) -> None:
    """Stream v at `rate` Hz while recording. Interrupted only by caller's loop."""
    end = time.monotonic() + seconds
    period = 1.0 / rate
    next_send = time.monotonic()
    while time.monotonic() < end:
        now = time.monotonic()
        if now >= next_send:
            bench.port.write(velocity_frame(v, 0))
            next_send += period
            if next_send < now:
                next_send = now + period
        bench.pump()
        time.sleep(0.002)


def _summary(bench: Bench) -> None:
    rows = bench.rows
    if not rows:
        print("summary: no telemetry rows recorded", file=sys.stderr)
        return
    states: dict[int, int] = {}
    max_rpm = 0.0
    max_duty = 0
    max_lat = 0
    overruns = 0
    for _, _, t in rows:
        states[t.safety_state] = states.get(t.safety_state, 0) + 1
        max_rpm = max(max_rpm, abs(t.meas_rpm_left), abs(t.meas_rpm_right))
        max_duty = max(max_duty, abs(t.duty_left), abs(t.duty_right))
        max_lat = max(max_lat, t.safety_max_latency_ms)
        overruns = max(overruns, t.ctrl_overruns)
    last = rows[-1][2]
    print(
        f"summary: frames={len(rows)} states={states} max|rpm|={max_rpm:.1f} "
        f"max|duty|={max_duty} latch_count={last.safety_latch_count} "
        f"max_latency_ms={max_lat} ctrl_overruns={overruns} "
        f"final: safety={last.safety_state} reason=0x{last.safety_reason:04X} "
        f"estop={int(last.estop_latched)} cov={last.safety_coverage_pct}% "
        f"front={last.safety_front_mm} age={last.safety_frame_age_ms}"
    )
    print(f"telemetry parser: ok={bench.parser.frames_ok} crc_errors={bench.parser.crc_errors} "
          f"length_errors={bench.parser.length_errors} -> {bench.out_path}")


def cmd_drive(args) -> int:
    bench = Bench(args.port, args.out, args.hz)
    ok = False
    try:
        latest = _live_latest(bench)
        if not _require_ready(latest) or latest is None:
            return 3
        print("START: safety READY; streaming forward velocity", flush=True)
        bench.phase = "drive"
        _stream_velocity(bench, args.v, args.seconds, args.rate)
        _send_zeros(bench, args.settle, args.rate, "zero")
        latched = any(t.safety_latched for _, _, t in bench.rows)
        moved = any(
            max(abs(t.meas_rpm_left), abs(t.meas_rpm_right)) > 5.0
            for _, phase, t in bench.rows if phase == "drive"
        )
        final = bench.latest
        ok = (not latched and final is not None and final.safety_state == SAFETY_STATE_READY
              and not final.estop_latched and moved)
        print(f"drive check: moved={moved} latched={latched} ok={ok}")
        if final is not None:
            print(_fmt_telemetry(final))
        return 0 if ok else 4
    finally:
        _summary(bench)
        bench.close()


def cmd_wait_risk(args) -> int:
    bench = Bench(args.port, args.out, args.hz)
    latched_at_host: float | None = None
    latched_t: Telemetry | None = None
    try:
        latest = _live_latest(bench)
        if not _require_ready(latest) or latest is None:
            return 3
        print("READY: streaming velocity; insert an obstacle in front now", flush=True)
        bench.phase = "drive"
        start = time.monotonic()
        deadline = start + args.timeout
        period = 1.0 / args.rate
        next_send = start
        hold_until: float | None = None
        while time.monotonic() < deadline:
            now = time.monotonic()
            if hold_until is not None and now >= hold_until:
                break
            if now >= next_send:
                # Keep streaming the non-zero target even after latch: it must be ignored.
                bench.port.write(velocity_frame(args.v, 0))
                next_send += period
                if next_send < now:
                    next_send = now + period
            bench.pump()
            t = bench.latest
            if hold_until is None and t is not None and t.safety_latched:
                latched_at_host = now
                latched_t = t
                bench.phase = "latched"
                hold_until = now + args.hold_after
                print(
                    f"LATCHED host_t={bench.now():.3f}s fw_uptime={t.uptime_ms}ms "
                    f"state={t.safety_state} reason=0x{t.safety_reason:04X} "
                    f"nearest={t.safety_nearest_mm}mm@{t.safety_nearest_angle_cdeg} "
                    f"front={t.safety_front_mm}mm age={t.safety_frame_age_ms}ms "
                    f"rpm=({t.meas_rpm_left:.1f},{t.meas_rpm_right:.1f})",
                    flush=True,
                )
            time.sleep(0.002)

        _send_zeros(bench, 0.3, args.rate, "zero-after-latch")
        _send_zeros(bench, 0.25, args.rate, "zero-after-latch")

        if latched_t is None:
            print("FAIL: safety did not latch within timeout", flush=True)
            return 5
        fw = latched_t.uptime_ms
        # Samples strictly after the latch frame's firmware time.
        after = [(host, ph, t) for host, ph, t in bench.rows if t.uptime_ms > fw]
        auto_recovered = any(t.safety_state == SAFETY_STATE_READY for _, _, t in after)
        nonzero_duty_after = any(
            (t.duty_left != 0 or t.duty_right != 0) for _, _, t in after if t.uptime_ms > fw + 50
        )
        stop_delay = None
        for host, ph, t in after:
            if abs(t.meas_rpm_left) < 5.0 and abs(t.meas_rpm_right) < 5.0:
                stop_delay = t.uptime_ms - fw
                break
        max_rpm_after_hold = max(
            (max(abs(t.meas_rpm_left), abs(t.meas_rpm_right)) for _, _, t in after
             if stop_delay is not None and t.uptime_ms > fw + stop_delay + 50), default=0.0
        )
        last = bench.latest
        ok = (
            not auto_recovered
            and not nonzero_duty_after
            and last is not None
            and last.safety_latched
            and not last.estop_latched
            and stop_delay is not None
            and max_rpm_after_hold < 5.0
        )
        print(
            f"risk check: auto_recovered={auto_recovered} nonzero_duty_after={nonzero_duty_after} "
            f"meas<5rpm after {stop_delay} ms (fw time); max|rpm| held afterwards={max_rpm_after_hold:.2f} ok={ok}"
        )
        if last is not None:
            print(_fmt_telemetry(last))
        return 0 if ok else 6
    finally:
        try:
            bench.port.write(velocity_frame(0, 0))
            bench.port.write(velocity_frame(0, 0))
        except Exception:
            pass
        _summary(bench)
        bench.close()


def cmd_recover(args) -> int:
    bench = Bench(args.port, args.out, args.hz)
    try:
        latest = _live_latest(bench)
        if latest is None or getattr(latest, "version", 0) < 3:
            print("ERROR: no v3 telemetry", file=sys.stderr)
            return 3
        if latest.estop_latched:
            print("ERROR: E-stop is also latched; this script only clears safety latch", file=sys.stderr)
            return 3
        print(f"BEFORE clear: safety={latest.safety_state} reason=0x{latest.safety_reason:04X} "
              f"latch_count={latest.safety_latch_count} cov={latest.safety_coverage_pct}% "
              f"age={latest.safety_frame_age_ms} front={latest.safety_front_mm}")
        if args.expect_latched and not latest.safety_latched:
            print("ERROR: expected a latched safety state before clear", file=sys.stderr)
            return 3
        bench.phase = "before-clear"
        time.sleep(max(0.0, args.prewait))
        bench.pump()
        bench.phase = "clear"
        bench.port.write(clear_estop_frame())
        deadline = time.monotonic() + args.timeout
        cleared = False
        while time.monotonic() < deadline:
            bench.pump()
            t = bench.latest
            if t is not None and t.safety_state == SAFETY_STATE_READY and not t.estop_latched:
                cleared = True
                break
            time.sleep(0.002)
        print(f"clear accepted={cleared}")
        if not cleared:
            return 4
        # NO velocity commands are sent here: state must stay READY, cmd_fresh=0,
        # and the wheels must stay at zero.
        bench.phase = "after-clear-no-command"
        resume_watch = time.monotonic() + args.settle
        while time.monotonic() < resume_watch:
            bench.pump()
            time.sleep(0.002)
        auto_resumed = any(t.cmd_fresh for _, ph, t in bench.rows if ph == "after-clear-no-command")
        residual_motion = any(
            (abs(t.meas_rpm_left) > 3.0 or abs(t.meas_rpm_right) > 3.0)
            for _, ph, t in bench.rows if ph == "after-clear-no-command"
        )
        stayed_ready = all(t.safety_state == SAFETY_STATE_READY for _, ph, t in bench.rows if ph == "after-clear-no-command")
        print(f"after-clear no-command: auto_resumed={auto_resumed} residual_motion={residual_motion} stayed_ready={stayed_ready}")
        pulse_ok = True
        if args.pulse_v is not None:
            bench.phase = "pulse"
            _stream_velocity(bench, args.pulse_v, args.pulse_seconds, args.rate)
            _send_zeros(bench, args.post, args.rate, "pulse-zero")
            pulse_max = max(
                (max(abs(t.meas_rpm_left), abs(t.meas_rpm_right)) for _, ph, t in bench.rows if ph == "pulse"),
                default=0.0,
            )
            pulse_latched = any(t.safety_latched for _, ph, t in bench.rows if ph == "pulse")
            pulse_ok = pulse_max > 5.0 and not pulse_latched
            print(f"new-command pulse v={args.pulse_v}: max|rpm|={pulse_max:.1f} latched={pulse_latched} ok={pulse_ok}")
        last = bench.latest
        ok = cleared and not auto_resumed and not residual_motion and stayed_ready and pulse_ok
        if last is not None:
            print(_fmt_telemetry(last))
        return 0 if ok else 5
    finally:
        try:
            bench.port.write(velocity_frame(0, 0))
        except Exception:
            pass
        _summary(bench)
        bench.close()


class ConsolePort:
    """Minimal USART1 text console reader for fault injection (`n10:stop/start`)."""

    def __init__(self, port_name: str | None, log_path: str | None):
        self.ser = None
        self.buf = bytearray()
        self.text: list[str] = []
        self.log_path = Path(log_path) if log_path else None
        if port_name:
            import serial  # type: ignore[import-not-found]
            self.ser = serial.Serial(port_name, 115200, timeout=0, write_timeout=1)
            self.ser.reset_input_buffer()

    def send(self, cmd: str) -> None:
        if self.ser is None:
            raise SystemExit("--console port is required for this subcommand")
        self.ser.write((cmd + "\n").encode("ascii"))

    def pump(self) -> None:
        if self.ser is None:
            return
        data = self.ser.read(4096)
        if data:
            self.buf.extend(data)
            while b"\n" in self.buf:
                line, _, rest = self.buf.partition(b"\n")
                self.buf = bytearray(rest)
                self.text.append(line.decode("ascii", "replace").rstrip("\r"))

    def close(self) -> None:
        if self.log_path is not None:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            self.log_path.write_text("\n".join(self.text) + "\n", encoding="utf-8")
        if self.ser is not None:
            self.ser.close()


def cmd_nodata(args) -> int:
    bench = Bench(args.port, args.out, args.hz)
    console = ConsolePort(args.console, args.console_log)
    scanner_stopped = False
    try:
        latest = _live_latest(bench)
        if not _require_ready(latest) or latest is None:
            return 3
        print("READY: streaming velocity; will send n10:stop at t=%.2fs" % args.run_before, flush=True)
        bench.phase = "drive-before-stop"
        start = time.monotonic()
        period = 1.0 / args.rate
        next_send = start
        stop_time = start + args.run_before
        latched_t: Telemetry | None = None
        latched_host: float | None = None
        hold_until: float | None = None
        deadline = start + args.timeout
        while time.monotonic() < deadline:
            now = time.monotonic()
            if hold_until is not None and now >= hold_until:
                break
            if now >= next_send:
                bench.port.write(velocity_frame(args.v, 0))
                next_send += period
                if next_send < now:
                    next_send = now + period
            if not scanner_stopped and now >= stop_time:
                console.send("n10:stop")
                scanner_stopped = True
                bench.phase = "after-n10-stop"
                stop_host = bench.now()
                print(f"sent n10:stop at host_t={stop_host:.3f}s", flush=True)
            console.pump()
            bench.pump()
            t = bench.latest
            if hold_until is None and t is not None and t.safety_latched:
                latched_t = t
                latched_host = now
                hold_until = now + args.hold_after
                bench.phase = "latched-fault"
                print(
                    f"LATCHED host_t={bench.now():.3f}s fw_uptime={t.uptime_ms}ms "
                    f"state={t.safety_state} reason=0x{t.safety_reason:04X} "
                    f"frame_age={t.safety_frame_age_ms}ms cov={t.safety_coverage_pct}% "
                    f"rpm=({t.meas_rpm_left:.1f},{t.meas_rpm_right:.1f})",
                    flush=True,
                )
            time.sleep(0.002)

        if latched_t is None:
            print("FAIL: no safety latch after n10:stop", flush=True)
            return 5
        # Stopping the scanner makes it slow down; the first safety symptom is
        # a sector-coverage gap (COVERAGE), and only after the last frames age
        # out does NO_DATA appear. Both are valid sensor-fault latch reasons.
        fault_ok = (latched_t.safety_state == SAFETY_STATE_FAULT_LATCHED and
                    (latched_t.safety_reason &
                     (SAFETY_REASON_NO_DATA | SAFETY_REASON_COVERAGE)) != 0)
        fw = latched_t.uptime_ms
        after = [(host, ph, t) for host, ph, t in bench.rows if t.uptime_ms > fw]
        auto_recovered = any(t.safety_state == SAFETY_STATE_READY for _, _, t in after)
        stop_delay = None
        for host, ph, t in after:
            if abs(t.meas_rpm_left) < 5.0 and abs(t.meas_rpm_right) < 5.0:
                stop_delay = t.uptime_ms - fw
                break
        print(f"fault check: fault_ok={fault_ok} reason=0x{latched_t.safety_reason:04X} "
              f"stop_delay_after_latch={stop_delay}ms auto_recovered={auto_recovered}")

        # Restart scanner and wait until data is healthy again, while still latched.
        _send_zeros(bench, 0.2, args.rate, "latched-fault")
        bench.phase = "restarting-scanner"
        console.send("n10:start")
        restart_deadline = time.monotonic() + args.restart_timeout
        healthy_again = False
        while time.monotonic() < restart_deadline:
            console.pump()
            bench.pump()
            t = bench.latest
            if (t is not None and t.safety_state == SAFETY_STATE_FAULT_LATCHED
                    and t.safety_frame_age_ms <= 50 and t.safety_coverage_pct == 100):
                healthy_again = True
                break
            time.sleep(0.002)
        print(f"after n10:start: data healthy={healthy_again} state={bench.latest.safety_state if bench.latest else None} "
              f"age={bench.latest.safety_frame_age_ms if bench.latest else None} "
              f"cov={bench.latest.safety_coverage_pct if bench.latest else None}%")
        stayed_latched_after_restart = healthy_again and bench.latest is not None and bench.latest.safety_latched
        if healthy_again:
            bench.phase = "data-restored-still-latched"
            _send_zeros(bench, args.post_restart_wait, args.rate, "data-restored-still-latched")
            still_latched = all(t.safety_latched for _, ph, t in bench.rows if ph == "data-restored-still-latched")
        else:
            still_latched = False
        # Clear only after data health restored.
        cleared = False
        auto_resumed = False
        if healthy_again:
            bench.phase = "clear"
            bench.port.write(clear_estop_frame())
            clear_deadline = time.monotonic() + args.clear_timeout
            while time.monotonic() < clear_deadline:
                console.pump()
                bench.pump()
                t = bench.latest
                if t is not None and t.safety_state == SAFETY_STATE_READY and not t.estop_latched:
                    cleared = True
                    break
                time.sleep(0.002)
            if cleared:
                bench.phase = "after-clear-no-command"
                watch = time.monotonic() + args.settle
                while time.monotonic() < watch:
                    console.pump()
                    bench.pump()
                    time.sleep(0.002)
                auto_resumed = any(t.cmd_fresh for _, ph, t in bench.rows if ph == "after-clear-no-command")
                print(f"clear accepted=True; auto_resumed_after_clear={auto_resumed}")
        last = bench.latest
        ok = (fault_ok and stop_delay is not None and not auto_recovered and stop_delay >= 0
              and healthy_again and stayed_latched_after_restart and still_latched
              and cleared and not auto_resumed)
        print(f"nodata check: ok={ok}")
        if last is not None:
            print(_fmt_telemetry(last))
        return 0 if ok else 6
    finally:
        # Always try to leave the scanner running and the velocity zeroed.
        try:
            console.send("n10:start")
        except Exception:
            pass
        try:
            bench.port.write(velocity_frame(0, 0))
        except Exception:
            pass
        time.sleep(0.1)
        console.pump()
        console.close()
        _summary(bench)
        bench.close()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="gc-safety-bench", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="command", required=True)

    def add_common(sp: argparse.ArgumentParser) -> None:
        sp.add_argument("--port", default="COM18", help="USART3 binary telemetry/command port")
        sp.add_argument("--out", required=True, help="CSV output path")
        sp.add_argument("--hz", type=int, default=TELEMETRY_HZ_DEFAULT)
        sp.add_argument("--rate", type=float, default=20.0, help="velocity frames per second")

    sp = sub.add_parser("drive", help="stream v for a fixed time and expect safety READY throughout")
    add_common(sp)
    sp.add_argument("--v", type=int, default=100)
    sp.add_argument("--seconds", type=float, default=1.0)
    sp.add_argument("--settle", type=float, default=0.8)
    sp.set_defaults(func=cmd_drive)

    sp = sub.add_parser("wait-risk", help="stream v until safety latches; obstacle inserted by hand")
    add_common(sp)
    sp.add_argument("--v", type=int, default=100)
    sp.add_argument("--timeout", type=float, default=25.0)
    sp.add_argument("--hold-after", type=float, default=4.0)
    sp.set_defaults(func=cmd_wait_risk)

    sp = sub.add_parser("recover", help="clear latched safety, verify no auto-resume, optional new pulse")
    add_common(sp)
    sp.add_argument("--expect-latched", action="store_true")
    sp.add_argument("--prewait", type=float, default=0.2)
    sp.add_argument("--timeout", type=float, default=2.0)
    sp.add_argument("--settle", type=float, default=0.8)
    sp.add_argument("--pulse-v", type=int, default=None)
    sp.add_argument("--pulse-seconds", type=float, default=0.4)
    sp.add_argument("--post", type=float, default=0.6)
    sp.set_defaults(func=cmd_recover)

    sp = sub.add_parser("nodata", help="stop N10 scanner via USART1 console and verify FAULT latch")
    add_common(sp)
    sp.add_argument("--console", default="COM30")
    sp.add_argument("--console-log", default=None)
    sp.add_argument("--v", type=int, default=100)
    sp.add_argument("--run-before", type=float, default=0.8)
    sp.add_argument("--timeout", type=float, default=12.0)
    sp.add_argument("--hold-after", type=float, default=1.0)
    sp.add_argument("--restart-timeout", type=float, default=5.0)
    sp.add_argument("--post-restart-wait", type=float, default=0.6)
    sp.add_argument("--clear-timeout", type=float, default=2.0)
    sp.add_argument("--settle", type=float, default=0.6)
    sp.set_defaults(func=cmd_nodata)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
