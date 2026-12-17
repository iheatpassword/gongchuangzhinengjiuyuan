"""Small serial CLI for bench work. Requires pyserial only when a port is used."""

from __future__ import annotations

import argparse
import csv
from dataclasses import fields
import sys
import time
from pathlib import Path
from typing import Iterable

from .protocol import (
    CMD_ERROR,
    CMD_TELEMETRY,
    MAX_V_MRAD_S,
    MAX_V_MM_S,
    SAFETY_STATE_READY,
    TELEMETRY_HZ_DEFAULT,
    Frame,
    FrameParser,
    ProtocolError,
    Telemetry,
    clear_estop_frame,
    decode_telemetry,
    estop_frame,
    set_telemetry_hz_frame,
    velocity_frame,
    yaw_hold_frame,
    yaw_release_frame,
)


def _open_serial(port: str, baud: int):
    try:
        import serial  # type: ignore[import-not-found]
    except ModuleNotFoundError as exc:
        raise SystemExit(
            "pyserial is required for serial commands: "
            "python -m pip install -r tools/host/requirements.txt"
        ) from exc
    try:
        device = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0,
            write_timeout=1,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
        # HORCO/Windows may still have telemetry queued from an earlier
        # session. Never judge latch state or timing from stale bytes.
        reset_in = getattr(device, "reset_input_buffer", None)
        if callable(reset_in):
            reset_in()
        reset_out = getattr(device, "reset_output_buffer", None)
        if callable(reset_out):
            reset_out()
        return device
    except Exception as exc:  # serial.SerialException and OS errors
        raise SystemExit(f"cannot open {port}: {exc}") from exc


def _telemetry_from_frame(frame: Frame) -> Telemetry | None:
    if frame.cmd != CMD_TELEMETRY:
        return None
    try:
        return decode_telemetry(frame.payload)
    except ProtocolError as exc:
        print(f"warning: bad telemetry ignored: {exc}", file=sys.stderr)
        return None


def _handle_other(frame: Frame) -> None:
    if frame.cmd == CMD_ERROR:
        code = frame.payload[0] if frame.payload else -1
        print(f"NACK cmd=0x{code:02X} (firmware rejected frame)", file=sys.stderr)


def _read_available(port, parser: FrameParser) -> list[Frame]:
    waiting = getattr(port, "in_waiting", 0)
    data = port.read(waiting or 256)
    if not data:
        return []
    frames = parser.feed(data)
    for frame in frames:
        _handle_other(frame)
    return frames


def _fmt_telemetry(t: Telemetry) -> str:
    return (
        f"seq={t.sequence} t={t.uptime_ms / 1000.0:.3f}s "
        f"flags=0x{int(t.flags):04X} mode={t.mode} estop={int(t.estop_latched)} "
        f"fresh={int(t.cmd_fresh)} imu={int(t.imu_valid)} "
        f"cmd=({t.cmd_v_mm_s},{t.cmd_w_mrad_s}) "
        f"meas_vw=({t.meas_v_mm_s},{t.meas_w_mrad_s}) "
        f"rpm=({t.meas_rpm_left:.1f},{t.meas_rpm_right:.1f}) "
        f"duty=({t.duty_left},{t.duty_right}) yaw={t.yaw_deg:.2f} "
        f"imu_age={t.imu_age_ms} yaw_target={t.yaw_target_cdeg} "
        f"yaw_err={t.yaw_error_cdeg} yaw_w={t.yaw_cmd_mrad_s} "
        f"yaw_i={t.heading_i_mrad_s} yaw_wlim={t.heading_w_limit_mrad_s} overruns={t.ctrl_overruns} "
        f"max_late={t.ctrl_max_late_ms}ms drops={t.telemetry_drops} "
        f"safety={t.safety_state} reason=0x{t.safety_reason:04X} "
        f"cov={t.safety_coverage_pct}%({t.safety_fresh_sectors}) "
        f"near={t.safety_nearest_mm}@{t.safety_nearest_angle_cdeg} "
        f"front={t.safety_front_mm} age={t.safety_frame_age_ms} "
        f"latches={t.safety_latch_count} maxlat={t.safety_max_latency_ms} "
        f"brake_age={t.safety_last_brake_age_ms}"
    )


def _safety_refusal(t: Telemetry) -> str | None:
    """Return a refusal reason when the v3 safety layer is not READY."""
    if getattr(t, "version", 0) < 3:
        return "firmware telemetry has no v3 N10 safety status"
    if t.safety_state != SAFETY_STATE_READY:
        return (
            f"N10 safety state={t.safety_state} reason=0x{t.safety_reason:04X} "
            f"coverage={t.safety_coverage_pct}% frame_age={t.safety_frame_age_ms}ms"
        )
    return None


def _cmd_monitor(args) -> int:
    port = _open_serial(args.port, args.baud)
    parser = FrameParser()
    csv_file = None
    writer = None
    if args.csv:
        csv_path = Path(args.csv)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        csv_file = csv_path.open("w", newline="", encoding="utf-8")
        writer = csv.DictWriter(csv_file, fieldnames=[f.name for f in fields(Telemetry)])
        writer.writeheader()

    try:
        if args.hz is not None:
            port.write(set_telemetry_hz_frame(args.hz))
        start = last_rx = time.monotonic()
        count = 0
        while True:
            now = time.monotonic()
            if args.duration and now - start >= args.duration:
                break
            if args.timeout_ms and now - max(last_rx, start) >= args.timeout_ms / 1000.0:
                print("timeout: no valid telemetry frame", file=sys.stderr)
                return 2
            frames = _read_available(port, parser)
            now = time.monotonic()
            for frame in frames:
                status = _telemetry_from_frame(frame)
                if status is None:
                    continue
                last_rx = now
                count += 1
                if count == 1 or count % args.every == 0:
                    print(_fmt_telemetry(status), flush=True)
                if writer is not None:
                    writer.writerow(status.as_dict())
            time.sleep(0.002)
        if count == 0:
            print("no telemetry received", file=sys.stderr)
            return 2
        print(
            f"received {count} telemetry frames; parser crc_errors={parser.crc_errors} "
            f"length_errors={parser.length_errors} frames_ok={parser.frames_ok}",
            file=sys.stderr,
        )
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        port.close()
        if csv_file is not None:
            csv_file.close()


def _write_all(port, frames: Iterable[bytes]) -> None:
    for frame in frames:
        port.write(frame)


def _drain(port, parser: FrameParser, latest: Telemetry | None) -> Telemetry | None:
    for frame in _read_available(port, parser):
        status = _telemetry_from_frame(frame)
        if status is not None:
            latest = status
    return latest


def _wait_live_telemetry(port, parser: FrameParser, timeout: float, expected_hz: int) -> Telemetry | None:
    """Return a current telemetry frame, never a stale USB-driver backlog.

    WCH/HORCO/Windows may deliver hundreds of ms of queued frames in one burst
    when the port opens or the rate changes, so host-arrival spacing is not a
    reliable freshness clock. Instead use the firmware's telemetry-rate setting
    as a handshake: request a distinct marker rate, wait until a frame actually
    carries that marker (proving the new command executed), drop leftover
    marker frames, then request expected_hz and accept its first frames.
    """
    if expected_hz <= 0:
        return None
    # 37 Hz is outside the normal operating rates (20/50) and was not used by
    # older scripts' 5/10-Hz marker, so a HORCO/WCH driver replay cannot
    # synthesize it from a previous handshake. Never reuse the target rate.
    marker_hz = 37 if expected_hz != 37 else 23

    # Phase 1: confirm the firmware executed a marker rate different from the
    # rate we are about to trust. Old pre-marker frames cannot carry marker_hz
    # unless the previous session happened to leave that same rate configured;
    # callers/CLI normally use 20/50 and leave 5/10 as unusual markers.
    port.write(set_telemetry_hz_frame(marker_hz))
    deadline = time.monotonic() + timeout
    marker: Telemetry | None = None
    while time.monotonic() < deadline:
        for frame in _read_available(port, parser):
            status = _telemetry_from_frame(frame)
            if status is not None and status.telemetry_hz == marker_hz:
                marker = status
        if marker is not None:
            break
        time.sleep(0.002)
    if marker is None:
        return None

    # Phase 2: drop any residual marker burst then request the rate we use.
    reset_in = getattr(port, "reset_input_buffer", None)
    if callable(reset_in):
        reset_in()
    port.write(set_telemetry_hz_frame(expected_hz))
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        latest: Telemetry | None = None
        for frame in _read_available(port, parser):
            status = _telemetry_from_frame(frame)
            # A USB driver may still replay frames captured before the marker
            # (same boot: lower sequence; earlier boot: much larger uptime).
            # Only frames following the freshly observed marker are live.
            if (status is not None and status.telemetry_hz == expected_hz and
                    status.uptime_ms >= marker.uptime_ms and
                    status.uptime_ms - marker.uptime_ms <= 30_000 and
                    status.sequence >= marker.sequence):
                latest = status
        if latest is not None:
            return latest
        time.sleep(0.002)
    return None


def _cmd_drive(args) -> int:
    """Stream a velocity at a fixed rate. On Ctrl-C or write fault, send ESTOP."""
    if not -MAX_V_MM_S <= args.v <= MAX_V_MM_S:
        raise SystemExit(f"--v must be in -{MAX_V_MM_S}..{MAX_V_MM_S}")
    if not -MAX_V_MRAD_S <= args.w <= MAX_V_MRAD_S:
        raise SystemExit(f"--w must be in -{MAX_V_MRAD_S}..{MAX_V_MRAD_S}")
    if args.seconds <= 0 or args.rate <= 0:
        raise SystemExit("--seconds and --rate must be positive")

    port = _open_serial(args.port, args.baud)
    parser = FrameParser()
    latest: Telemetry | None = None
    interrupted = False
    drive_started = False
    frames_sent = 0
    try:
        port.write(set_telemetry_hz_frame(args.hz))
        # Give the firmware one heartbeat to publish the current latch state.
        until = time.monotonic() + 0.06
        while time.monotonic() < until:
            latest = _drain(port, parser, latest)
            time.sleep(0.003)
        if latest is not None and latest.estop_latched and not args.allow_latched:
            print("refusing to drive: firmware E-stop is latched; send `clear` first", file=sys.stderr)
            return 3
        if latest is not None:
            refusal = _safety_refusal(latest)
            if refusal is not None:
                print(f"refusing to drive: {refusal}", file=sys.stderr)
                return 5

        frame = velocity_frame(args.v, args.w)
        period = 1.0 / args.rate
        start = time.monotonic()
        end = start + args.seconds
        next_send = start
        drive_started = True
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_send:
                port.write(frame)
                frames_sent += 1
                next_send += period
                if next_send < now:  # do not burst to catch up after a stall
                    next_send = now + period
            latest = _drain(port, parser, latest)
            remaining = next_send - time.monotonic()
            if remaining > 0:
                time.sleep(min(remaining, 0.005))
    except KeyboardInterrupt:
        interrupted = True
    except Exception:
        interrupted = True
        raise
    finally:
        try:
            if interrupted and drive_started:
                _write_all(port, [estop_frame()] * 3)
                print("ESTOP sent after interrupted drive", file=sys.stderr)
            elif drive_started:
                _write_all(port, [velocity_frame(0, 0)] * 5)
        finally:
            port.close()

    print(f"sent {frames_sent} velocity frames", file=sys.stderr)
    if latest is not None:
        print(_fmt_telemetry(latest))
    else:
        print("warning: no telemetry received; motion state unconfirmed", file=sys.stderr)
    return 130 if interrupted else 0


def _cmd_step(args) -> int:
    """Zero -> target -> zero profile with synchronized telemetry CSV.

    Unlike `drive`, this requires telemetry before allowing motion, and it
    records every decoded telemetry frame with host time and phase label.
    """
    if not -MAX_V_MM_S <= args.v <= MAX_V_MM_S:
        raise SystemExit(f"--v must be in -{MAX_V_MM_S}..{MAX_V_MM_S}")
    if not -MAX_V_MRAD_S <= args.w <= MAX_V_MRAD_S:
        raise SystemExit(f"--w must be in -{MAX_V_MRAD_S}..{MAX_V_MRAD_S}")
    if min(args.pre, args.on, args.post) < 0 or args.on <= 0:
        raise SystemExit("--pre/--post must be non-negative and --on positive")
    if args.rate <= 0:
        raise SystemExit("--rate must be positive")
    if args.yaw_hold_cdeg is not None:
        if not -18000 <= args.yaw_hold_cdeg <= 18000:
            raise SystemExit("--yaw-hold-cdeg must be in -18000..18000")
        if args.w != 0:
            raise SystemExit("--w must be 0 with --yaw-hold-cdeg (firmware ignores w in hold mode)")

    port = _open_serial(args.port, args.baud)
    parser = FrameParser()
    csv_file = None
    writer = None
    latest: Telemetry | None = None
    interrupted = False
    safety_tripped = False
    telemetry_count = 0
    frames_sent = 0
    yaw_requested = args.yaw_hold_cdeg is not None
    yaw_active = False
    try:
        port.write(set_telemetry_hz_frame(args.hz))
        if args.csv:
            csv_path = Path(args.csv)
            csv_path.parent.mkdir(parents=True, exist_ok=True)
            csv_file = csv_path.open("w", newline="", encoding="utf-8")
            writer = csv.DictWriter(
                csv_file,
                fieldnames=["host_time_s", "phase", "command_v_mm_s", "command_w_mrad_s", "yaw_hold_cdeg"]
                + [f.name for f in fields(Telemetry)],
            )
            writer.writeheader()

        # Wait for fresh telemetry before any nonzero command. A stale/latched
        # state read is unsafe; refuse to move if we cannot obtain status.
        latest = _wait_live_telemetry(port, parser, args.startup_timeout, args.hz)
        if latest is None:
            print("refusing to move: no live telemetry before startup timeout", file=sys.stderr)
            return 2
        if latest.estop_latched:
            print("refusing to move: firmware E-stop is latched; send `clear` first", file=sys.stderr)
            return 3
        refusal = _safety_refusal(latest)
        if refusal is not None:
            print(f"refusing to move: {refusal}; wait for full coverage / send `clear`", file=sys.stderr)
            return 5

        if yaw_requested:
            port.write(yaw_hold_frame(args.yaw_hold_cdeg))
            enable_deadline = time.monotonic() + args.startup_timeout
            faulted = False
            while time.monotonic() < enable_deadline and not yaw_active and not faulted:
                for frame in _read_available(port, parser):
                    status = _telemetry_from_frame(frame)
                    if status is None:
                        continue
                    latest = status
                    if status.mode == 1 and status.yaw_target_cdeg == args.yaw_hold_cdeg:
                        yaw_active = True
                    elif status.mode == 2:
                        faulted = True
                time.sleep(0.002)
            if not yaw_active:
                print("refusing to move: firmware did not acknowledge YAW_HOLD", file=sys.stderr)
                return 3

        phases = [
            ("pre", args.pre, 0, 0),
            ("on", args.on, args.v, args.w),
            ("post", args.post, 0, 0),
        ]
        total = args.pre + args.on + args.post
        period = 1.0 / args.rate
        start = time.monotonic()
        next_send = start
        last_loop = start
        phase_index = 0
        phase_end = start + phases[0][1]
        while True:
            now = time.monotonic()
            # If the host itself was descheduled for longer than the firmware
            # link timeout, do not silently resume a ground run on wake-up.
            # Abort and latch E-stop instead; a human must re-arm explicitly.
            if now - last_loop > args.max_loop_gap:
                raise RuntimeError(
                    f"host pause {now - last_loop:.3f}s exceeded --max-loop-gap; aborting for safety"
                )
            last_loop = now
            elapsed = now - start
            if elapsed >= total:
                break
            while phase_index + 1 < len(phases) and now >= phase_end:
                phase_index += 1
                phase_end += phases[phase_index][1]
                next_send = now  # send the new phase's command immediately
            phase, _, v, w = phases[phase_index]
            v_send = v
            v_ramp = getattr(args, "v_ramp", 0.0)
            if phase == "on" and v_ramp > 0:
                t_on = now - (start + phases[0][1])
                frac = min(1.0, max(0.0, t_on / v_ramp))
                v_send = int(round(v * frac))
            if now >= next_send:
                port.write(velocity_frame(v_send, w))
                frames_sent += 1
                next_send += period
                if next_send < now:
                    next_send = now + period
            for frame in _read_available(port, parser):
                status = _telemetry_from_frame(frame)
                if status is None:
                    continue
                latest = status
                telemetry_count += 1
                if writer is not None:
                    row = {
                        "host_time_s": f"{elapsed:.6f}",
                        "phase": phase,
                        "command_v_mm_s": v_send,
                        "command_w_mrad_s": w,
                        "yaw_hold_cdeg": "" if args.yaw_hold_cdeg is None else args.yaw_hold_cdeg,
                    }
                    row.update(status.as_dict())
                    writer.writerow(row)
                if status.safety_latched:
                    safety_tripped = True
                    break
            if safety_tripped:
                break
            pause = min(0.002, max(0.0, next_send - time.monotonic()))
            if pause > 0:
                time.sleep(pause)
    except KeyboardInterrupt:
        interrupted = True
    except Exception:
        interrupted = True
        raise
    finally:
        try:
            if interrupted:
                _write_all(port, [estop_frame()] * 3)
                print("ESTOP sent after interrupted/failed step", file=sys.stderr)
            else:
                _write_all(port, [velocity_frame(0, 0)] * 3)
                if yaw_requested:
                    port.write(yaw_release_frame())
        finally:
            port.close()
            if csv_file is not None:
                csv_file.close()

    if telemetry_count == 0:
        print("no telemetry received during step; motion state unconfirmed", file=sys.stderr)
        return 2
    print(f"step v={args.v} mm/s w={args.w} mrad/s on={args.on}s sent={frames_sent} frames; telemetry={telemetry_count}")
    if latest is not None:
        print(_fmt_telemetry(latest))
    if safety_tripped:
        print("N10 safety layer latched during step; motion was revoked by firmware", file=sys.stderr)
        return 4
    return 130 if interrupted else 0


def _cmd_estop(args) -> int:
    port = _open_serial(args.port, args.baud)
    try:
        for _ in range(3):
            port.write(estop_frame())
            time.sleep(0.01)
    finally:
        port.close()
    print("ESTOP frames sent (latched; use `clear` after the car is stationary)")
    return 0


def _cmd_clear(args) -> int:
    port = _open_serial(args.port, args.baud)
    parser = FrameParser()
    try:
        port.write(set_telemetry_hz_frame(TELEMETRY_HZ_DEFAULT))
        port.write(clear_estop_frame())
        last = _wait_live_telemetry(port, parser, args.timeout, TELEMETRY_HZ_DEFAULT)
        if last is not None and not last.estop_latched and not last.safety_latched:
            print(_fmt_telemetry(last))
            print("E-stop cleared; no velocity has been sent")
            return 0
        print("clear not confirmed (still latched, moving, or no telemetry)", file=sys.stderr)
        if last is not None:
            print(_fmt_telemetry(last), file=sys.stderr)
        return 1
    finally:
        port.close()


def _cmd_console(args) -> int:
    """Send one ASCII line to the USART1 debug console and print its response."""
    if not args.cmd or any(c in args.cmd for c in "\r\n") or len(args.cmd.encode("ascii", "strict")) > 64:
        raise SystemExit("--cmd must be one ASCII line of at most 64 bytes")
    port = _open_serial(args.port, args.baud)
    data = bytearray()
    try:
        port.write((args.cmd + "\n").encode("ascii"))
        deadline = time.monotonic() + args.wait
        while time.monotonic() < deadline:
            chunk = port.read(4096)
            if chunk:
                data.extend(chunk)
            time.sleep(0.005)
    finally:
        port.close()
    text = data.decode("ascii", "replace")
    print(text, end="" if text.endswith("\n") or not text else "\n")
    return 0 if data else 1


def _add_port(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--port", required=True, help="USART3 adapter port, e.g. COM7")
    parser.add_argument("--baud", type=int, default=115200)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="gc-host",
        description="STM32 tracked-car host tool. Serial port must be wired to USART3 (115200 8N1).",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("monitor", help="decode telemetry; optional CSV recording")
    _add_port(p)
    p.add_argument("--hz", type=int, choices=range(0, 51), help="first send 0x05 telemetry rate")
    p.add_argument("--duration", type=float, default=0.0, help="seconds, 0 means until Ctrl-C")
    p.add_argument("--every", type=int, default=1, help="print every Nth telemetry frame")
    p.add_argument("--timeout-ms", type=int, default=3000, help="0 disables no-data timeout")
    p.add_argument("--csv", help="write all telemetry fields to this CSV file")
    p.set_defaults(func=_cmd_monitor)

    p = sub.add_parser("drive", help="stream velocity at a fixed rate; Ctrl-C latches ESTOP")
    _add_port(p)
    p.add_argument("--v", type=int, default=0, help="mm/s, +forward")
    p.add_argument("--w", type=int, default=0, help="mrad/s, +counter-clockwise")
    p.add_argument("--seconds", type=float, default=1.0)
    p.add_argument("--rate", type=float, default=50.0, help="frames per second")
    p.add_argument("--hz", type=int, choices=range(1, 51), default=TELEMETRY_HZ_DEFAULT)
    p.add_argument("--allow-latched", action="store_true", help=argparse.SUPPRESS)
    p.set_defaults(func=_cmd_drive)

    p = sub.add_parser(
        "step",
        help="zero -> target -> zero profile; requires telemetry and can record CSV",
    )
    _add_port(p)
    p.add_argument("--v", type=int, default=200, help="mm/s, +forward")
    p.add_argument("--w", type=int, default=0, help="mrad/s, +counter-clockwise")
    p.add_argument("--pre", type=float, default=0.5, help="zero-speed lead-in seconds")
    p.add_argument("--on", type=float, default=3.0, help="target-command seconds")
    p.add_argument("--post", type=float, default=2.0, help="zero-speed recovery seconds")
    p.add_argument("--rate", type=float, default=50.0, help="velocity command frames per second")
    p.add_argument("--hz", type=int, choices=range(1, 51), default=50, help="telemetry rate during test")
    p.add_argument("--startup-timeout", type=float, default=1.5, help="seconds to wait for first telemetry")
    p.add_argument("--csv", help="write synchronized telemetry samples to this CSV")
    p.add_argument("--yaw-hold-cdeg", type=int, default=None,
                   help="enable 0x06 relative heading hold (CCW/left +, 0.01deg); w must stay 0")
    p.add_argument("--max-loop-gap", type=float, default=0.25,
                   help="latch E-stop if the host loop stalls longer than this many seconds")
    p.add_argument("--v-ramp", type=float, default=0.0,
                   help="linearly ramp v from 0 to --v over this many seconds at the start of 'on'")
    p.set_defaults(func=_cmd_step)

    p = sub.add_parser("estop", help="send latched software E-stop")
    _add_port(p)
    p.set_defaults(func=_cmd_estop)

    p = sub.add_parser("clear", help="request E-stop clear and wait for telemetry confirmation")
    _add_port(p)
    p.add_argument("--timeout", type=float, default=3.0)
    p.set_defaults(func=_cmd_clear)

    p = sub.add_parser("console", help="send one text command to the USART1 debug console")
    _add_port(p)
    p.add_argument("--cmd", required=True, help="e.g. stat, dump, stop, clear, pid:0,3,12,0")
    p.add_argument("--wait", type=float, default=0.6, help="seconds to collect logs/responses")
    p.set_defaults(func=_cmd_console)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return int(args.func(args))
