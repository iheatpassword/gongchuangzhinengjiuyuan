from __future__ import annotations

import io
import sys
import types
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest.mock import patch

from gc_host.cli import _cmd_drive, _wait_live_telemetry, build_parser
from gc_host.protocol import (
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

        # Simulated host clock: stale frames arrive together; live frames arrive
        # 20 ms apart with uptime advancing 20 ms each.
        clock = [0.0]
        batches = [
            (0.0, telemetry_frame(status(1, 10_000, 50)) + telemetry_frame(status(2, 10_050, 50))),
            (0.02, telemetry_frame(status(500, 30_000, 50))),
            (0.04, telemetry_frame(status(501, 30_020, 50))),
        ]

        class ScriptedSerial:
            in_waiting = 0

            def read(self, size: int = 0) -> bytes:
                out = bytearray()
                while batches and clock[0] + 1e-9 >= batches[0][0]:
                    out.extend(batches.pop(0)[1])
                return bytes(out)

        def fake_sleep(dt: float) -> None:
            clock[0] += dt

        with patch("gc_host.cli.time.monotonic", side_effect=lambda: clock[0]), \
             patch("gc_host.cli.time.sleep", side_effect=fake_sleep):
            got = _wait_live_telemetry(ScriptedSerial(), FrameParser(), 0.2, 50)
        self.assertIsNotNone(got)
        assert got is not None
        self.assertEqual(got.sequence, 501)
        self.assertEqual(got.uptime_ms, 30_020)


if __name__ == "__main__":
    unittest.main()
