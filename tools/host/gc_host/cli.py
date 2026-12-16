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
        return serial.Serial(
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
        f"flags=0x{int(t.flags):04X} estop={int(t.estop_latched)} "
        f"fresh={int(t.cmd_fresh)} imu={int(t.imu_valid)} "
        f"cmd=({t.cmd_v_mm_s},{t.cmd_w_mrad_s}) "
        f"meas_vw=({t.meas_v_mm_s},{t.meas_w_mrad_s}) "
        f"rpm=({t.meas_rpm_left:.1f},{t.meas_rpm_right:.1f}) "
        f"duty=({t.duty_left},{t.duty_right}) yaw={t.yaw_deg:.2f} "
        f"imu_age={t.imu_age_ms} overruns={t.ctrl_overruns} "
        f"max_late={t.ctrl_max_late_ms}ms drops={t.telemetry_drops}"
    )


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
        deadline = time.monotonic() + args.timeout
        last: Telemetry | None = None
        while time.monotonic() < deadline:
            frames = _read_available(port, parser)
            for frame in frames:
                status = _telemetry_from_frame(frame)
                if status is not None:
                    last = status
            if last is not None and not last.estop_latched:
                print(_fmt_telemetry(last))
                print("E-stop cleared; no velocity has been sent")
                return 0
            time.sleep(0.005)
        print("clear not confirmed (still latched, moving, or no telemetry)", file=sys.stderr)
        if last is not None:
            print(_fmt_telemetry(last), file=sys.stderr)
        return 1
    finally:
        port.close()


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

    p = sub.add_parser("estop", help="send latched software E-stop")
    _add_port(p)
    p.set_defaults(func=_cmd_estop)

    p = sub.add_parser("clear", help="request E-stop clear and wait for telemetry confirmation")
    _add_port(p)
    p.add_argument("--timeout", type=float, default=3.0)
    p.set_defaults(func=_cmd_clear)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return int(args.func(args))
