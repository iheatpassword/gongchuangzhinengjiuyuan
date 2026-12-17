from __future__ import annotations

import unittest

from gc_host.protocol import (
    CMD_CLEAR_ESTOP,
    CMD_ESTOP,
    CMD_SERVO,
    CMD_TELEMETRY,
    CMD_TELEMETRY_CFG,
    CMD_VELOCITY,
    FrameParser,
    MAX_PAYLOAD,
    ProtocolError,
    Telemetry,
    TelemetryFlags,
    clear_estop_frame,
    crc8,
    decode_telemetry,
    encode_frame,
    estop_frame,
    servo_frame,
    set_telemetry_hz_frame,
    telemetry_frame,
    velocity_frame,
    yaw_hold_frame,
    yaw_release_frame,
    turn_frame,
)


# One complete status frame with deliberately non-symmetric field values.
GOLDEN_TELEMETRY_FRAME = bytes.fromhex(
    "AA 55 01 81 38 "
    "01 05 00 00 04 03 02 01 03 02 01 00 02 00 00 00 "
    "03 00 00 00 04 00 14 00 2C 01 0C FE 7B 00 D3 FF "
    "00 00 48 41 00 00 50 C0 64 00 38 FF 4D 00 A8 FF "
    "66 E6 F6 42 2A 00 01 00 A6"
)


class FrameEncodingTests(unittest.TestCase):
    def test_documented_legacy_frames_stay_byte_exact(self) -> None:
        """These byte strings are the examples already published in README."""
        vectors = [
            (velocity_frame(0, 0), "AA 55 01 01 04 00 00 00 00 79"),
            (velocity_frame(200, 0), "AA 55 01 01 04 C8 00 00 00 63"),
            (velocity_frame(300, 500), "AA 55 01 01 04 2C 01 F4 01 73"),
            (velocity_frame(200, -1000), "AA 55 01 01 04 C8 00 18 FC 66"),
            (servo_frame(90), "AA 55 01 02 02 5A 00 16"),
        ]
        for actual, expected in vectors:
            with self.subTest(expected=expected):
                self.assertEqual(actual.hex(" ").upper(), expected)

    def test_new_control_frames(self) -> None:
        self.assertEqual(estop_frame().hex(" ").upper(), "AA 55 01 03 00 54")
        self.assertEqual(clear_estop_frame().hex(" ").upper(), "AA 55 01 04 00 3F")
        self.assertEqual(set_telemetry_hz_frame(20).hex(" ").upper(), "AA 55 01 05 01 14 AF")
        self.assertEqual(set_telemetry_hz_frame(0).hex(" ").upper(), "AA 55 01 05 01 00 C3")
        self.assertEqual(estop_frame()[2:5], bytes((1, CMD_ESTOP, 0)))
        self.assertEqual(clear_estop_frame()[2:5], bytes((1, CMD_CLEAR_ESTOP, 0)))
        self.assertEqual(yaw_hold_frame(0).hex(" ").upper(), "AA 55 01 06 02 00 00 C0")
        self.assertEqual(yaw_hold_frame(9000).hex(" ").upper(), "AA 55 01 06 02 28 23 2F")
        self.assertEqual(yaw_hold_frame(-9000).hex(" ").upper(), "AA 55 01 06 02 D8 DC C8")
        self.assertEqual(yaw_release_frame().hex(" ").upper(), "AA 55 01 07 00 00")
        self.assertEqual(turn_frame(0).hex(" ").upper(), "AA 55 01 08 02 00 00 04")
        self.assertEqual(turn_frame(9000).hex(" ").upper(), "AA 55 01 08 02 28 23 EB")
        self.assertEqual(turn_frame(-9000).hex(" ").upper(), "AA 55 01 08 02 D8 DC 0C")

    def test_crc_reference_vector(self) -> None:
        # Body = DEV CMD LEN for the E-stop frame above.
        self.assertEqual(crc8(bytes((1, 3, 0))), 0x54)

    def test_invalid_inputs_are_rejected_not_truncated(self) -> None:
        with self.assertRaises(ValueError):
            velocity_frame(32768, 0)
        with self.assertRaises(ValueError):
            velocity_frame(0, -32769)
        with self.assertRaises(ValueError):
            servo_frame(181)
        with self.assertRaises(ValueError):
            set_telemetry_hz_frame(51)
        with self.assertRaises(ValueError):
            turn_frame(18001)
        with self.assertRaises(ValueError):
            encode_frame(1, bytes(MAX_PAYLOAD + 1))
        with self.assertRaises(ValueError):
            encode_frame(256)
        with self.assertRaises(ValueError):
            yaw_hold_frame(-18001)
        with self.assertRaises(ValueError):
            yaw_hold_frame(18001)


class TelemetryTests(unittest.TestCase):
    def test_golden_frame_decodes_every_field(self) -> None:
        self.assertEqual(len(GOLDEN_TELEMETRY_FRAME), 62)
        self.assertEqual(GOLDEN_TELEMETRY_FRAME[3], CMD_TELEMETRY)
        self.assertEqual(GOLDEN_TELEMETRY_FRAME[4], 56)
        status = decode_telemetry(GOLDEN_TELEMETRY_FRAME[5:-1])
        self.assertEqual(status.version, 1)
        self.assertEqual(
            status.flags,
            TelemetryFlags.ESTOP_LATCHED | TelemetryFlags.IMU_VALID,
        )
        self.assertTrue(status.estop_latched)
        self.assertFalse(status.cmd_fresh)
        self.assertEqual(status.mode, 0)
        self.assertEqual(status.sequence, 0x01020304)
        self.assertEqual(status.uptime_ms, 0x00010203)
        self.assertEqual(status.estop_count, 2)
        self.assertEqual(status.ctrl_overruns, 3)
        self.assertEqual(status.ctrl_max_late_ms, 4)
        self.assertEqual(status.telemetry_hz, 20)
        self.assertEqual(status.cmd_v_mm_s, 300)
        self.assertEqual(status.cmd_w_mrad_s, -500)
        self.assertEqual(status.meas_v_mm_s, 123)
        self.assertEqual(status.meas_w_mrad_s, -45)
        self.assertEqual(status.meas_rpm_left, 12.5)
        self.assertEqual(status.meas_rpm_right, -3.25)
        self.assertEqual(status.target_rpm_left, 100)
        self.assertEqual(status.target_rpm_right, -200)
        self.assertEqual(status.duty_left, 77)
        self.assertEqual(status.duty_right, -88)
        self.assertAlmostEqual(status.yaw_deg, 123.45, places=4)
        self.assertEqual(status.imu_age_ms, 42)
        self.assertEqual(status.telemetry_drops, 1)
        self.assertEqual(status.yaw_target_cdeg, 0)
        self.assertEqual(status.yaw_error_cdeg, 0)
        self.assertEqual(status.yaw_cmd_mrad_s, 0)

    def test_roundtrip_and_negative_extremes(self) -> None:
        status = Telemetry(
            version=1,
            flags=TelemetryFlags(0),
            mode=0,
            sequence=0xFFFFFFFF,
            uptime_ms=0xFFFFFFFE,
            estop_count=0,
            ctrl_overruns=0,
            ctrl_max_late_ms=0,
            telemetry_hz=50,
            cmd_v_mm_s=-32768,
            cmd_w_mrad_s=32767,
            meas_v_mm_s=-1000,
            meas_w_mrad_s=3000,
            meas_rpm_left=-400.0,
            meas_rpm_right=400.0,
            target_rpm_left=-32768,
            target_rpm_right=32767,
            duty_left=-1000,
            duty_right=1000,
            yaw_deg=359.99,
            imu_age_ms=65535,
            telemetry_drops=65535,
        )
        frame = telemetry_frame(status)
        self.assertEqual(len(frame), 62)
        decoded = decode_telemetry(frame[5:-1])
        self.assertEqual(decoded.sequence, status.sequence)
        self.assertEqual(decoded.cmd_v_mm_s, -32768)
        self.assertEqual(decoded.duty_left, -1000)
        self.assertAlmostEqual(decoded.yaw_deg, 359.99, places=3)
        self.assertFalse(decoded.estop_latched)
        self.assertFalse(decoded.imu_valid)
        self.assertEqual(decoded.telemetry_drops, 65535)

    def test_decode_rejects_wrong_length_or_version(self) -> None:
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(55))
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(57))
        payload = bytearray(GOLDEN_TELEMETRY_FRAME[5:-1])
        payload[0] = 2
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(payload))

    def test_v2_heading_telemetry_roundtrip(self) -> None:
        status = Telemetry(
            version=2, flags=TelemetryFlags.YAW_HOLD | TelemetryFlags.CMD_FRESH | TelemetryFlags.IMU_VALID,
            mode=1, sequence=7, uptime_ms=1234, estop_count=0, ctrl_overruns=0,
            ctrl_max_late_ms=1, telemetry_hz=50, cmd_v_mm_s=200, cmd_w_mrad_s=35,
            meas_v_mm_s=190, meas_w_mrad_s=30, meas_rpm_left=80.5, meas_rpm_right=82.5,
            target_rpm_left=80, target_rpm_right=82, duty_left=260, duty_right=265,
            yaw_deg=12.34, imu_age_ms=6, telemetry_drops=0,
            yaw_target_cdeg=9000, yaw_error_cdeg=-125, yaw_cmd_mrad_s=35, reserved=0,
        )
        frame = telemetry_frame(status)
        self.assertEqual(len(frame), 70)
        self.assertEqual(frame[4], 64)
        self.assertEqual(frame[5], 2)
        decoded = decode_telemetry(frame[5:-1])
        self.assertEqual(decoded.mode, 1)
        self.assertEqual(decoded.yaw_target_cdeg, 9000)
        self.assertEqual(decoded.yaw_error_cdeg, -125)
        self.assertEqual(decoded.yaw_cmd_mrad_s, 35)
        self.assertTrue(decoded.flags & TelemetryFlags.YAW_HOLD)
        self.assertFalse(decoded.flags & TelemetryFlags.YAW_FAULT)
        self.assertEqual(decoded.version, 2)

    def test_v2_bad_length_rejected(self) -> None:
        payload = bytearray(64)
        payload[0] = 2
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(payload[:56]))
        payload[0] = 3
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(payload))

    def test_v3_safety_telemetry_roundtrip(self) -> None:
        status = Telemetry(
            version=3, flags=TelemetryFlags.CMD_FRESH | TelemetryFlags.IMU_VALID,
            mode=0, sequence=123456, uptime_ms=987654, estop_count=0, ctrl_overruns=2,
            ctrl_max_late_ms=3, telemetry_hz=20, cmd_v_mm_s=200, cmd_w_mrad_s=0,
            meas_v_mm_s=198, meas_w_mrad_s=-2, meas_rpm_left=80.1, meas_rpm_right=80.4,
            target_rpm_left=81, target_rpm_right=81, duty_left=250, duty_right=252,
            yaw_deg=10.5, imu_age_ms=4, telemetry_drops=0,
            yaw_target_cdeg=0, yaw_error_cdeg=0, yaw_cmd_mrad_s=0, reserved=0,
            safety_state=3, safety_coverage_pct=100, safety_fresh_sectors=72,
            safety_flags=1, safety_reason=0x0038, safety_nearest_mm=432,
            safety_nearest_angle_cdeg=-2250, safety_front_mm=432,
            safety_frame_age_ms=7, safety_latch_count=5, safety_max_latency_ms=19,
            safety_last_brake_ms=987000, safety_last_brake_age_ms=654,
        )
        frame = telemetry_frame(status)
        self.assertEqual(len(frame), 94)
        self.assertEqual(frame[4], 88)
        self.assertEqual(frame[5], 3)
        decoded = decode_telemetry(frame[5:-1])
        self.assertEqual(decoded.version, 3)
        self.assertEqual(decoded.sequence, status.sequence)
        self.assertEqual(decoded.meas_v_mm_s, status.meas_v_mm_s)
        for name in (
            "safety_state", "safety_coverage_pct", "safety_fresh_sectors",
            "safety_flags", "safety_reason", "safety_nearest_mm",
            "safety_nearest_angle_cdeg", "safety_front_mm", "safety_frame_age_ms",
            "safety_latch_count", "safety_max_latency_ms", "safety_last_brake_ms",
            "safety_last_brake_age_ms",
        ):
            self.assertEqual(getattr(decoded, name), getattr(status, name), name)
        self.assertTrue(decoded.safety_latched)
        self.assertFalse(decoded.safety_ready)
        self.assertEqual(decoded.safety_reason, 0x0038)
        self.assertEqual(decoded.safety_nearest_angle_cdeg, -2250)
        self.assertEqual(decoded.safety_last_brake_ms, 987000)
        self.assertEqual(decoded.safety_last_brake_age_ms, 654)

        # v1/v2 frames still decode and default the v3 tail to zero.
        old = telemetry_frame(Telemetry(
            version=2, flags=TelemetryFlags(0), mode=0, sequence=1, uptime_ms=2,
            estop_count=0, ctrl_overruns=0, ctrl_max_late_ms=0, telemetry_hz=20,
            cmd_v_mm_s=0, cmd_w_mrad_s=0, meas_v_mm_s=0, meas_w_mrad_s=0,
            meas_rpm_left=0.0, meas_rpm_right=0.0, target_rpm_left=0,
            target_rpm_right=0, duty_left=0, duty_right=0, yaw_deg=0.0,
            imu_age_ms=0, telemetry_drops=0,
        ))
        self.assertEqual(len(old), 70)
        decoded_old = decode_telemetry(old[5:-1])
        self.assertEqual(decoded_old.version, 2)
        self.assertEqual(decoded_old.safety_state, 0)
        self.assertEqual(decoded_old.safety_nearest_mm, 0)
        self.assertFalse(decoded_old.safety_latched)

        # v3 payload must be exactly 88 bytes; v2 length with v3 version fails.
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes([3]) + bytes(86))

    def test_v3_bad_length_rejected(self) -> None:
        payload = bytearray(88)
        payload[0] = 3
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(payload[:64]))
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(payload + b"\x00"))

    def test_v4_heading_diag_roundtrip_and_v3_defaults(self) -> None:
        status = Telemetry(
            version=4, flags=TelemetryFlags.YAW_HOLD | TelemetryFlags.CMD_FRESH | TelemetryFlags.IMU_VALID,
            mode=1, sequence=0x01020304, uptime_ms=123456, estop_count=0, ctrl_overruns=0,
            ctrl_max_late_ms=1, telemetry_hz=20, cmd_v_mm_s=100, cmd_w_mrad_s=205,
            meas_v_mm_s=98, meas_w_mrad_s=180, meas_rpm_left=40.2, meas_rpm_right=47.8,
            target_rpm_left=33, target_rpm_right=48, duty_left=150, duty_right=200,
            yaw_deg=17.25, imu_age_ms=2, telemetry_drops=0,
            yaw_target_cdeg=1000, yaw_error_cdeg=953, yaw_cmd_mrad_s=205, reserved=0,
            safety_state=1, safety_coverage_pct=100, safety_fresh_sectors=72, safety_flags=0,
            safety_reason=0, safety_nearest_mm=873, safety_nearest_angle_cdeg=8750,
            safety_front_mm=1322, safety_frame_age_ms=2, safety_latch_count=3,
            safety_max_latency_ms=4, safety_last_brake_ms=0xFFFFFFFF, safety_last_brake_age_ms=65535,
            heading_i_mrad_s=-123, heading_w_limit_mrad_s=800,
        )
        frame = telemetry_frame(status)
        self.assertEqual(len(frame), 98)
        self.assertEqual(frame[4], 92)
        self.assertEqual(frame[5], 4)
        decoded = decode_telemetry(frame[5:-1])
        self.assertEqual(decoded.version, 4)
        self.assertEqual(decoded.heading_i_mrad_s, -123)
        self.assertEqual(decoded.heading_w_limit_mrad_s, 800)
        self.assertEqual(decoded.yaw_error_cdeg, 953)
        self.assertEqual(decoded.safety_nearest_angle_cdeg, 8750)
        self.assertEqual(decoded.safety_last_brake_ms, 0xFFFFFFFF)

        # v3 frames still decode and default the v4 tail to zero.
        old = Telemetry(
            version=3, flags=TelemetryFlags(0), mode=0, sequence=1, uptime_ms=2,
            estop_count=0, ctrl_overruns=0, ctrl_max_late_ms=0, telemetry_hz=20,
            cmd_v_mm_s=0, cmd_w_mrad_s=0, meas_v_mm_s=0, meas_w_mrad_s=0,
            meas_rpm_left=0.0, meas_rpm_right=0.0, target_rpm_left=0,
            target_rpm_right=0, duty_left=0, duty_right=0, yaw_deg=0.0,
            imu_age_ms=0, telemetry_drops=0,
        )
        old_frame = telemetry_frame(old)
        self.assertEqual(len(old_frame), 94)
        old_decoded = decode_telemetry(old_frame[5:-1])
        self.assertEqual(old_decoded.version, 3)
        self.assertEqual(old_decoded.heading_i_mrad_s, 0)
        self.assertEqual(old_decoded.heading_w_limit_mrad_s, 0)

        # v4 payload must be exactly 92 bytes.
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes([4]) + bytes(90))
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes([4]) + bytes(92))

    def test_stream_parser_accepts_frame_larger_than_old_64(self) -> None:
        status = Telemetry(
            version=3, flags=TelemetryFlags(0), mode=0, sequence=1, uptime_ms=1,
            estop_count=0, ctrl_overruns=0, ctrl_max_late_ms=0, telemetry_hz=20,
            cmd_v_mm_s=0, cmd_w_mrad_s=0, meas_v_mm_s=0, meas_w_mrad_s=0,
            meas_rpm_left=0.0, meas_rpm_right=0.0, target_rpm_left=0,
            target_rpm_right=0, duty_left=0, duty_right=0, yaw_deg=0.0,
            imu_age_ms=0, telemetry_drops=0,
        )
        frame = telemetry_frame(status)
        parser = FrameParser()
        frames = parser.feed(frame[:-1]) + parser.feed(frame[-1:])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].cmd, CMD_TELEMETRY)
        self.assertEqual(len(frames[0].payload), 88)
        self.assertEqual(parser.crc_errors, 0)
        self.assertEqual(parser.length_errors, 0)


class StreamParserTests(unittest.TestCase):
    def test_fragmented_and_concatenated_frames(self) -> None:
        first = GOLDEN_TELEMETRY_FRAME
        second = velocity_frame(200, 0)
        combined = first + second
        parser = FrameParser()
        frames = []
        for byte in combined:
            frames.extend(parser.feed(bytes((byte,))))
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].cmd, CMD_TELEMETRY)
        self.assertEqual(frames[1].cmd, CMD_VELOCITY)
        self.assertEqual(frames[1].payload, bytes.fromhex("C8 00 00 00"))
        self.assertEqual(parser.buffered_bytes, 0)
        self.assertEqual(parser.crc_errors, 0)

    def test_garbage_before_frame_and_split_sof(self) -> None:
        parser = FrameParser()
        self.assertEqual(parser.feed(b"\x00\x11\x22\xAA"), [])
        frames = parser.feed(b"\x55" + estop_frame()[2:] + clear_estop_frame())
        self.assertEqual([f.cmd for f in frames], [CMD_ESTOP, CMD_CLEAR_ESTOP])
        self.assertEqual(parser.discarded_bytes, 3)

    def test_bad_crc_is_rejected_then_resyncs(self) -> None:
        parser = FrameParser()
        broken = bytearray(servo_frame(90))
        broken[-1] ^= 0xFF
        self.assertEqual(parser.feed(broken), [])
        self.assertEqual(parser.crc_errors, 1)
        frames = parser.feed(velocity_frame(0, 0))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].cmd, CMD_VELOCITY)

    def test_invalid_length_byte_resyncs(self) -> None:
        parser = FrameParser()
        bogus = bytes((0xAA, 0x55, 0x01, 0x01, MAX_PAYLOAD + 1))
        self.assertEqual(parser.feed(bogus), [])
        self.assertEqual(parser.length_errors, 1)
        frames = parser.feed(velocity_frame(0, 0))
        self.assertEqual(len(frames), 1)
if __name__ == "__main__":
    unittest.main()
