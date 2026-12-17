from __future__ import annotations

import io
import sys
import types
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import patch

from gc_host.cli import _cmd_drive, _cmd_step, _wait_live_telemetry, build_parser
from gc_host.protocol import (
    CMD_TELEMETRY_CFG,
    FrameParser,
    Telemetry,
    TelemetryFlags,
    estop_frame,
    set_telemetry_hz_frame,
    telemetry_frame,
    velocity_frame,
)


class FakeSerial:
    instances: list["FakeSerial"] = []
    fail_on_write: int | None = None

    def __init__(self, **kwargs) -> None:
        self.kwargs = kwargs
        self.writes: list[bytes] = []
        self.read_calls = 0
        self.in_waiting = 0
        self.closed = False
        FakeSerial.instances.append(self)

    def write(self, data: bytes) -> int:
        if FakeSerial.fail_on_write is not None:
            if len(self.writes) + 1 == FakeSerial.fail_on_write:
                FakeSerial.fail_on_write = None
                raise KeyboardInterrupt
        self.writes.append(bytes(data))
        return len(data)

    def read(self, size: int = 0) -> bytes:
        self.read_calls += 1
        return b""

    def close(self) -> None:
        self.closed = True


class CliTests(unittest.TestCase):
    def setUp(self) -> None:
        FakeSerial.instances = []
        FakeSerial.fail_on_write = None

    def _run_drive(self, extra: list[str]) -> tuple[int, str, str]:
        argv = ["drive", "--port", "COM_TEST"] + extra
        args = build_parser().parse_args(argv)
        out, err = io.StringIO(), io.StringIO()
        fake_module = types.SimpleNamespace(Serial=FakeSerial)
        with patch.dict(sys.modules, {"serial": fake_module}):
            with redirect_stdout(out), redirect_stderr(err):
                code = _cmd_drive(args)
        return code, out.getvalue(), err.getvalue()

    def test_help_has_no_serial_dependency(self) -> None:
        help_text = build_parser().format_help()
        for command in ("monitor", "drive", "step", "estop", "clear", "console"):
            self.assertIn(command, help_text)

    def test_normal_drive_streams_then_sends_zero_and_closes(self) -> None:
        code, out, err = self._run_drive(
            ["--v", "100", "--w", "0", "--rate", "100", "--seconds", "0.03"]
        )
        self.assertEqual(code, 0)
        port = FakeSerial.instances[0]
        self.assertTrue(port.closed)
        self.assertEqual(port.writes[0], set_telemetry_hz_frame(20))
        self.assertIn(velocity_frame(100, 0), port.writes)
        self.assertEqual(port.writes[-5:], [velocity_frame(0, 0)] * 5)
        self.assertNotIn(estop_frame(), port.writes)
        self.assertIn("no telemetry received", err)

    def test_interrupted_drive_sends_estop_not_old_velocity(self) -> None:
        FakeSerial.fail_on_write = 2  # first velocity write is interrupted
        code, out, err = self._run_drive(["--v", "100", "--seconds", "1"])
        self.assertEqual(code, 130)
        port = FakeSerial.instances[0]
        self.assertTrue(port.closed)
        self.assertEqual(port.writes[-3:], [estop_frame()] * 3)
        self.assertIn("ESTOP sent after interrupted drive", err)
        self.assertNotIn(velocity_frame(100, 0), port.writes)

    def test_out_of_range_velocity_is_refused_before_opening_port(self) -> None:
        with self.assertRaises(SystemExit):
            self._run_drive(["--v", "1001", "--seconds", "0.01"])
        self.assertEqual(FakeSerial.instances, [])

    def test_live_telemetry_gate_rejects_stale_burst_then_accepts_live_stream(self) -> None:
        def status(seq: int, uptime_ms: int, hz: int) -> Telemetry:
            return Telemetry(
                version=1, flags=TelemetryFlags(0), mode=0, sequence=seq,
                uptime_ms=uptime_ms, estop_count=0, ctrl_overruns=0,
                ctrl_max_late_ms=0, telemetry_hz=hz, cmd_v_mm_s=0, cmd_w_mrad_s=0,
                meas_v_mm_s=0, meas_w_mrad_s=0, meas_rpm_left=0.0,
                meas_rpm_right=0.0, target_rpm_left=0, target_rpm_right=0,
                duty_left=0, duty_right=0, yaw_deg=0.0, imu_age_ms=65535,
                telemetry_drops=0,
            )

        class HandshakeSerial:
            """Simulates a WCH burst backlog and firmware 0x05 rate changes."""
            in_waiting = 0

            def __init__(self) -> None:
                self.rate = 20
                self.queue = bytearray(
                    telemetry_frame(status(1, 10_000, 20)) + telemetry_frame(status(2, 10_050, 20))
                )
                self.writes: list[int] = []
                self.resets = 0

            def write(self, data: bytes) -> int:
                for frame in FrameParser().feed(data):
                    if frame.cmd == CMD_TELEMETRY_CFG:
                        self.rate = frame.payload[0]
                        self.writes.append(self.rate)
                        if self.rate == 37:  # marker acknowledged by new-rate frames
                            self.queue.extend(telemetry_frame(status(100, 20_000, 37)))
                        elif self.rate == 50:  # expected stream arrives as a burst
                            self.queue.extend(telemetry_frame(status(501, 30_000, 50)))
                            self.queue.extend(telemetry_frame(status(502, 30_020, 50)))
                return len(data)

            def read(self, size: int = 0) -> bytes:
                out = bytes(self.queue)
                self.queue.clear()
                return out

            def reset_input_buffer(self) -> None:
                self.queue.clear()
                self.resets += 1

        port = HandshakeSerial()
        with patch("gc_host.cli.time.sleep", lambda _dt: None):
            got = _wait_live_telemetry(port, FrameParser(), 0.2, 50)
        self.assertIsNotNone(got)
        assert got is not None
        # stale hz=20 backlog was ignored, marker hz=37 was observed before the
        # reset, and only then was the expected hz=50 stream requested/accepted.
        self.assertEqual(port.writes, [37, 50])
        self.assertEqual(port.resets, 1)
        self.assertEqual(got.sequence, 502)
        self.assertEqual(got.telemetry_hz, 50)

    def test_live_telemetry_gate_times_out_when_marker_never_acknowledged(self) -> None:
        class SilentSerial:
            in_waiting = 0

            def write(self, data: bytes) -> int:
                return len(data)

            def read(self, size: int = 0) -> bytes:
                return b""

        got = _wait_live_telemetry(SilentSerial(), FrameParser(), 0.01, 50)
        self.assertIsNone(got)

    def test_step_host_pause_latches_estop_instead_of_resuming_motion(self) -> None:
        class StallPort:
            in_waiting = 0

            def __init__(self) -> None:
                self.writes: list[bytes] = []

            def write(self, data: bytes) -> int:
                self.writes.append(data)
                return len(data)

            def read(self, size: int = 0) -> bytes:
                return b""

            def close(self) -> None:
                pass

        port = StallPort()
        args = types.SimpleNamespace(
            port="COM_TEST", baud=115200, v=100, w=0, pre=0.0, on=1.0, post=0.0,
            rate=20.0, hz=20, startup_timeout=1.0, csv=None, yaw_hold_cdeg=None,
            max_loop_gap=0.25,
        )
        # start=100.0; first loop=100.0; pause query=100.001; next loop was
        # descheduled until 100.30 (>250ms), so it must not send another target.
        with patch("gc_host.cli._open_serial", return_value=port), \
             patch("gc_host.cli._wait_live_telemetry", return_value=types.SimpleNamespace(
                 estop_latched=False, version=3, safety_state=1, safety_reason=0,
                 safety_coverage_pct=100, safety_frame_age_ms=1)), \
             patch("gc_host.cli.time.monotonic", side_effect=[100.0, 100.0, 100.001, 100.3]), \
             patch("gc_host.cli.time.sleep", lambda _dt: None), \
             redirect_stderr(io.StringIO()) as err, redirect_stdout(io.StringIO()):
            with self.assertRaises(RuntimeError) as cm:
                _cmd_step(args)
        self.assertIn("exceeded --max-loop-gap", str(cm.exception))
        self.assertEqual(port.writes, [set_telemetry_hz_frame(20), velocity_frame(100, 0)] + [estop_frame()] * 3)
        self.assertIn("ESTOP sent", err.getvalue())

    def test_step_refuses_when_n10_safety_not_ready(self) -> None:
        port = FakeSerial()
        args = types.SimpleNamespace(
            port="COM_TEST", baud=115200, v=100, w=0, pre=0.0, on=1.0, post=0.0,
            rate=20.0, hz=20, startup_timeout=1.0, csv=None, yaw_hold_cdeg=None,
            max_loop_gap=0.25,
        )
        not_ready = types.SimpleNamespace(
            estop_latched=False, version=3, safety_state=0, safety_reason=0,
            safety_coverage_pct=40, safety_frame_age_ms=3,
        )
        with patch("gc_host.cli._open_serial", return_value=port), \
             patch("gc_host.cli._wait_live_telemetry", return_value=not_ready), \
             redirect_stderr(io.StringIO()) as err, redirect_stdout(io.StringIO()):
            code = _cmd_step(args)
        self.assertEqual(code, 5)
        self.assertIn("refusing to move", err.getvalue())
        self.assertEqual(port.writes, [set_telemetry_hz_frame(20)] + [velocity_frame(0, 0)] * 3)
        self.assertTrue(port.closed)


if __name__ == "__main__":
    unittest.main()
