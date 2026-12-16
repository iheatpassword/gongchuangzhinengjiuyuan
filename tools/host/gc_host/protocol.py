"""Wire protocol for USART3, firmware telemetry v2 (decoder also accepts v1).

This module is deliberately free of serial/OS dependencies so it can be tested
offline. All multi-byte fields are little-endian; the checksum covers
DEV, CMD, LEN and PAYLOAD (not AA 55 or the checksum byte itself).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import IntFlag
import struct
from typing import Final

SOF: Final[bytes] = b"\xAA\x55"
DEVICE_ID: Final[int] = 0x01
MAX_PAYLOAD: Final[int] = 64

CMD_VELOCITY: Final[int] = 0x01
CMD_SERVO: Final[int] = 0x02
CMD_ESTOP: Final[int] = 0x03
CMD_CLEAR_ESTOP: Final[int] = 0x04
CMD_TELEMETRY_CFG: Final[int] = 0x05
CMD_YAW_HOLD: Final[int] = 0x06
CMD_YAW_RELEASE: Final[int] = 0x07
CMD_TELEMETRY: Final[int] = 0x81
CMD_ERROR: Final[int] = 0xFF

TELEMETRY_VERSION: Final[int] = 2
TELEMETRY_V1_SIZE: Final[int] = 56
TELEMETRY_SIZE: Final[int] = 64
TELEMETRY_HZ_DEFAULT: Final[int] = 20
TELEMETRY_HZ_MAX: Final[int] = 50

# Firmware input limits (USART3 0x01); the firmware also clamps to these.
MAX_V_MM_S: Final[int] = 1000
MAX_V_MRAD_S: Final[int] = 3000

MODE_DIRECT: Final[int] = 0
MODE_YAW_HOLD: Final[int] = 1
MODE_YAW_FAULT: Final[int] = 2

# Layout (offsets in bytes):
#  0 version u8          1 flags u16        3 mode u8
#  4 sequence u32        8 uptime_ms u32   12 estop_count u32
# 16 ctrl_overruns u32  20 ctrl_max_late_ms u16  22 telemetry_hz u16
# 24 cmd_v i16          26 cmd_w i16       28 meas_v i16   30 meas_w i16
# 32 meas_rpm_left f32  36 meas_rpm_right f32
# 40 target_rpm_left i16 42 target_rpm_right i16
# 44 duty_left i16      46 duty_right i16  48 yaw_deg f32
# 52 imu_age_ms u16     54 telemetry_drops u16
# v2 tail (offsets 56..63): yaw_target_cdeg i16, yaw_error_cdeg i16,
# yaw_cmd_mrad_s i16, reserved u16.
_TELEMETRY_V1_STRUCT = struct.Struct("<BHBIIIIHHhhhhffhhhhfHH")
assert _TELEMETRY_V1_STRUCT.size == TELEMETRY_V1_SIZE
_TELEMETRY_STRUCT = struct.Struct("<BHBIIIIHHhhhhffhhhhfHHhhhH")
assert _TELEMETRY_STRUCT.size == TELEMETRY_SIZE


class ProtocolError(ValueError):
    """A malformed or unsupported wire message."""


class TelemetryFlags(IntFlag):
    ESTOP_LATCHED = 1 << 0
    CMD_FRESH = 1 << 1
    IMU_VALID = 1 << 2
    WATCHDOG_ENABLED = 1 << 3
    RESET_WATCHDOG = 1 << 4
    LEFT_PID_ON = 1 << 5
    RIGHT_PID_ON = 1 << 6
    YAW_HOLD = 1 << 7
    YAW_FAULT = 1 << 8


@dataclass(frozen=True)
class Frame:
    dev: int
    cmd: int
    payload: bytes


@dataclass(frozen=True)
class Telemetry:
    version: int
    flags: TelemetryFlags
    mode: int
    sequence: int
    uptime_ms: int
    estop_count: int
    ctrl_overruns: int
    ctrl_max_late_ms: int
    telemetry_hz: int
    cmd_v_mm_s: int
    cmd_w_mrad_s: int
    meas_v_mm_s: int
    meas_w_mrad_s: int
    meas_rpm_left: float
    meas_rpm_right: float
    target_rpm_left: int
    target_rpm_right: int
    duty_left: int
    duty_right: int
    yaw_deg: float
    imu_age_ms: int
    telemetry_drops: int
    # v2 新字段；为兼容 v1 旧日志，默认 0。
    yaw_target_cdeg: int = 0
    yaw_error_cdeg: int = 0
    yaw_cmd_mrad_s: int = 0
    reserved: int = 0

    @property
    def estop_latched(self) -> bool:
        return bool(self.flags & TelemetryFlags.ESTOP_LATCHED)

    @property
    def imu_valid(self) -> bool:
        return bool(self.flags & TelemetryFlags.IMU_VALID)

    @property
    def cmd_fresh(self) -> bool:
        return bool(self.flags & TelemetryFlags.CMD_FRESH)

    @property
    def watchdog_enabled(self) -> bool:
        return bool(self.flags & TelemetryFlags.WATCHDOG_ENABLED)

    @property
    def reset_by_watchdog(self) -> bool:
        return bool(self.flags & TelemetryFlags.RESET_WATCHDOG)

    def as_dict(self) -> dict[str, object]:
        row = asdict(self)
        row["flags"] = int(self.flags)
        return row


def crc8(data: bytes | bytearray | memoryview) -> int:
    """CRC-8/SMBUS: polynomial 0x07, initial value 0x00."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def _byte(value: int, name: str) -> int:
    if not isinstance(value, int) or not 0 <= value <= 0xFF:
        raise ValueError(f"{name} must be an integer in 0..255")
    return value


def _int16(value: int, name: str) -> int:
    if not isinstance(value, int) or not -32768 <= value <= 32767:
        raise ValueError(f"{name} must be an integer in -32768..32767")
    return value


def encode_frame(cmd: int, payload: bytes = b"", dev: int = DEVICE_ID) -> bytes:
    """Build one AA55 frame. Raises ValueError for invalid field values."""
    dev = _byte(dev, "dev")
    cmd = _byte(cmd, "cmd")
    if not isinstance(payload, (bytes, bytearray, memoryview)):
        raise TypeError("payload must be bytes-like")
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload length {len(payload)} exceeds {MAX_PAYLOAD}")
    body = bytes((dev, cmd, len(payload))) + payload
    return SOF + body + bytes((crc8(body),))


def velocity_frame(v_mm_s: int, w_mrad_s: int) -> bytes:
    """0x01: linear mm/s (+forward), angular mrad/s (+counter-clockwise)."""
    payload = struct.pack("<hh", _int16(v_mm_s, "v_mm_s"), _int16(w_mrad_s, "w_mrad_s"))
    return encode_frame(CMD_VELOCITY, payload)


def servo_frame(angle_deg: int) -> bytes:
    """0x02: servo angle in whole degrees, 0..180 inclusive."""
    if not isinstance(angle_deg, int) or not 0 <= angle_deg <= 180:
        raise ValueError("angle_deg must be an integer in 0..180")
    return encode_frame(CMD_SERVO, struct.pack("<h", angle_deg))


def estop_frame() -> bytes:
    return encode_frame(CMD_ESTOP)


def clear_estop_frame() -> bytes:
    return encode_frame(CMD_CLEAR_ESTOP)


def set_telemetry_hz_frame(hz: int) -> bytes:
    if not isinstance(hz, int) or not 0 <= hz <= TELEMETRY_HZ_MAX:
        raise ValueError(f"hz must be an integer in 0..{TELEMETRY_HZ_MAX}")
    return encode_frame(CMD_TELEMETRY_CFG, bytes((hz,)))


def yaw_hold_frame(delta_ccw_cdeg: int) -> bytes:
    """0x06: hold/enable relative heading. Positive delta = CCW/left, ±18000."""
    if not isinstance(delta_ccw_cdeg, int) or not -18000 <= delta_ccw_cdeg <= 18000:
        raise ValueError("delta_ccw_cdeg must be an integer in -18000..18000")
    return encode_frame(CMD_YAW_HOLD, struct.pack("<h", delta_ccw_cdeg))


def yaw_release_frame() -> bytes:
    """0x07: return to direct velocity mode; old speed commands are discarded."""
    return encode_frame(CMD_YAW_RELEASE)


def telemetry_frame(status: Telemetry) -> bytes:
    """0x81: encode a Telemetry into one frame (mainly for tests/replay)."""
    values = (
        status.version,
        int(status.flags),
        status.mode,
        status.sequence,
        status.uptime_ms,
        status.estop_count,
        status.ctrl_overruns,
        status.ctrl_max_late_ms,
        status.telemetry_hz,
        status.cmd_v_mm_s,
        status.cmd_w_mrad_s,
        status.meas_v_mm_s,
        status.meas_w_mrad_s,
        status.meas_rpm_left,
        status.meas_rpm_right,
        status.target_rpm_left,
        status.target_rpm_right,
        status.duty_left,
        status.duty_right,
        status.yaw_deg,
        status.imu_age_ms,
        status.telemetry_drops,
        status.yaw_target_cdeg,
        status.yaw_error_cdeg,
        status.yaw_cmd_mrad_s,
        status.reserved,
    )
    if status.version == 1:
        return encode_frame(CMD_TELEMETRY, _TELEMETRY_V1_STRUCT.pack(*values[:22]))
    if status.version == TELEMETRY_VERSION:
        return encode_frame(CMD_TELEMETRY, _TELEMETRY_STRUCT.pack(*values))
    raise ValueError(f"unsupported telemetry version {status.version}")


def decode_telemetry(payload: bytes) -> Telemetry:
    if not payload:
        raise ProtocolError(
            "empty telemetry payload"
        )
    version = payload[0]
    if version == 1:
        if len(payload) != TELEMETRY_V1_SIZE:
            raise ProtocolError(f"telemetry v1 payload is {len(payload)} bytes, expected {TELEMETRY_V1_SIZE}")
        values = list(_TELEMETRY_V1_STRUCT.unpack(payload))
        values.extend((0, 0, 0, 0))
    elif version == TELEMETRY_VERSION:
        if len(payload) != TELEMETRY_SIZE:
            raise ProtocolError(f"telemetry v2 payload is {len(payload)} bytes, expected {TELEMETRY_SIZE}")
        values = list(_TELEMETRY_STRUCT.unpack(payload))
    else:
        raise ProtocolError(f"unsupported telemetry version {version}")
    values[1] = TelemetryFlags(values[1])
    return Telemetry(*values)


class FrameParser:
    """Incremental stream parser with byte-wise resynchronisation."""

    def __init__(self) -> None:
        self._buffer = bytearray()
        self.frames_ok = 0
        self.crc_errors = 0
        self.length_errors = 0
        self.discarded_bytes = 0

    @property
    def buffered_bytes(self) -> int:
        return len(self._buffer)

    def feed(self, data: bytes | bytearray | memoryview) -> list[Frame]:
        self._buffer.extend(data)
        frames: list[Frame] = []

        while True:
            start = self._buffer.find(SOF)
            if start < 0:
                # Keep a trailing AA: a split SOF can arrive with the next read.
                keep = 1 if self._buffer and self._buffer[-1] == SOF[0] else 0
                self.discarded_bytes += len(self._buffer) - keep
                if keep:
                    del self._buffer[:-1]
                else:
                    self._buffer.clear()
                break
            if start:
                self.discarded_bytes += start
                del self._buffer[:start]
            if len(self._buffer) < 5:
                break

            length = self._buffer[4]
            if length > MAX_PAYLOAD:
                self.length_errors += 1
                self.discarded_bytes += 1
                del self._buffer[:1]
                continue

            total = 6 + length
            if len(self._buffer) < total:
                break

            frame_bytes = bytes(self._buffer[:total])
            if crc8(frame_bytes[2:-1]) != frame_bytes[-1]:
                self.crc_errors += 1
                self.discarded_bytes += 1
                del self._buffer[:1]
                continue

            frames.append(Frame(frame_bytes[2], frame_bytes[3], frame_bytes[5:-1]))
            self.frames_ok += 1
            del self._buffer[:total]

        return frames
