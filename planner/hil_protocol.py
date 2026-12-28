"""Software protocol layer and watchdog for hardware-in-the-loop (HIL) style tests.

The module defines two binary frames exchanged with an industrial AMR chassis,
a stream decoder, and a deterministic supervisor that gates motion commands.
It has only been exercised with synthetic bytes and injected faults. No real
chassis has been connected, no functional-safety assessment has been made, and
plain Python gives no hard real-time guarantee.

Frame layout, little-endian and unpadded:

    offset size field
    0      2    sync word, bytes AA 55
    2      1    protocol version, 1
    3      1    frame type, 1 = motion command, 2 = chassis telemetry
    4      1    reserved, must be 0
    5      1    payload length in bytes, fixed per type
    6      2    sequence, uint16, wraps from 65535 to 0
    8      8    sender monotonic timestamp, uint64 microseconds
    16     N    payload
    16+N   2    CRC-16 over offsets 2 .. 16+N-1

Motion command payload, 8 bytes, 26-byte frame, nominally 100 Hz:

    field                type    unit     resolution  accepted range
    linear velocity      int16   m/s      0.001       -3 .. 3
    angular velocity     int16   rad/s    0.001       -6 .. 6
    tray tilt limit      uint16  deg      0.01        0 .. 30
    formation slot       uint8   index    1           0 .. 3
    flags                uint8   bit 0 = emergency stop, bits 1-7 reserved

Chassis telemetry payload, 15 bytes, 33-byte frame, 20-100 Hz:

    field                type    unit     resolution  accepted range
    roll/pitch/yaw rate  3xint16 rad/s    0.001       -30 .. 30
    roll, pitch          2xint16 deg      0.01        -90 .. 90
    left/right wheel     2xint16 m/s      0.001       -5 .. 5
    flags                uint8   bit 0 = emergency stop, bits 1-7 reserved

Range ends are inclusive. Encoding rounds to the nearest step, so the error is
at most half a step. Values outside the range, NaN and infinities raise
PayloadRangeError and are never clipped or wrapped.

The checksum is CRC-16/CCITT-FALSE, also called CRC-16/IBM-3740: polynomial
0x1021, initial value 0xFFFF, no input or output reflection, no final XOR,
check value 0x29B1 for b"123456789". It is stored low byte first.
"""

from __future__ import annotations

import binascii
import struct
from dataclasses import dataclass, fields

SYNC = b"\xaa\x55"
VERSION = 1
COMMAND_TYPE, TELEMETRY_TYPE = 1, 2
COMMAND_HZ = 100
TELEMETRY_HZ = 20, 100

MAX_LINEAR_MPS = 3.0
MAX_ANGULAR_RAD_S = 6.0
MAX_TRAY_TILT_DEG = 30.0
MAX_SLOT = 3
MAX_BODY_RATE_RAD_S = 30.0
MAX_BODY_TILT_DEG = 90.0
MAX_WHEEL_MPS = 5.0

_HEADER = struct.Struct("<2sBBBBHQ")
_COMMAND = struct.Struct("<hhHBB")
_TELEMETRY = struct.Struct("<hhhhhhhB")
_CRC = struct.Struct("<H")
_PAYLOAD_SIZE = {COMMAND_TYPE: _COMMAND.size, TELEMETRY_TYPE: _TELEMETRY.size}
_OVERHEAD = _HEADER.size + _CRC.size
_PREFIX = 6  # sync word through payload length
COMMAND_FRAME_SIZE = _OVERHEAD + _COMMAND.size
TELEMETRY_FRAME_SIZE = _OVERHEAD + _TELEMETRY.size
MAX_FRAME_SIZE = max(COMMAND_FRAME_SIZE, TELEMETRY_FRAME_SIZE)


class ProtocolError(ValueError):
    """Base class of every frame rejection."""


class FrameLengthError(ProtocolError):
    """Too short, too long, or a length field that does not match the type."""


class SyncError(ProtocolError):
    """The sync word is missing."""


class VersionError(ProtocolError):
    """The protocol version is not supported."""


class FrameTypeError(ProtocolError):
    """The frame type is unknown."""


class CrcError(ProtocolError):
    """The checksum does not match."""


class ReservedBitsError(ProtocolError):
    """A reserved bit is set in a frame whose checksum matches."""


class PayloadRangeError(ProtocolError):
    """A field is not a finite number of the right type inside its range."""


def _check_number(name: str, value: float, low: float, high: float) -> None:
    # NaN fails the comparison. bool is an int subclass, so compare exact types.
    if type(value) not in (int, float) or not low <= value <= high:
        raise PayloadRangeError(f"{name} must be a finite number in [{low}, {high}]")


def _check_int(name: str, value: int, high: int) -> None:
    if type(value) is not int or not 0 <= value <= high:
        raise PayloadRangeError(f"{name} must be an integer in [0, {high}]")


def _check_flag(name: str, value: bool) -> None:
    if type(value) is not bool:
        raise PayloadRangeError(f"{name} must be a bool")


@dataclass(frozen=True)
class MotionCommand:
    """Validated on construction. An emergency stop overrides any velocity."""

    linear_mps: float
    angular_rad_s: float
    slot: int = 0
    tray_tilt_limit_deg: float = 0.0
    emergency_stop: bool = False

    def __post_init__(self):
        _check_number("linear_mps", self.linear_mps, -MAX_LINEAR_MPS, MAX_LINEAR_MPS)
        _check_number("angular_rad_s", self.angular_rad_s, -MAX_ANGULAR_RAD_S, MAX_ANGULAR_RAD_S)
        _check_int("slot", self.slot, MAX_SLOT)
        _check_number("tray_tilt_limit_deg", self.tray_tilt_limit_deg, 0.0, MAX_TRAY_TILT_DEG)
        _check_flag("emergency_stop", self.emergency_stop)


@dataclass(frozen=True)
class ChassisTelemetry:
    """Validated on construction. Wheel speeds are encoder rim speeds."""

    roll_rate_rad_s: float
    pitch_rate_rad_s: float
    yaw_rate_rad_s: float
    roll_deg: float
    pitch_deg: float
    left_wheel_mps: float
    right_wheel_mps: float
    emergency_stop: bool = False

    def __post_init__(self):
        for name in ("roll_rate_rad_s", "pitch_rate_rad_s", "yaw_rate_rad_s"):
            _check_number(name, getattr(self, name), -MAX_BODY_RATE_RAD_S, MAX_BODY_RATE_RAD_S)
        for name in ("roll_deg", "pitch_deg"):
            _check_number(name, getattr(self, name), -MAX_BODY_TILT_DEG, MAX_BODY_TILT_DEG)
        for name in ("left_wheel_mps", "right_wheel_mps"):
            _check_number(name, getattr(self, name), -MAX_WHEEL_MPS, MAX_WHEEL_MPS)
        _check_flag("emergency_stop", self.emergency_stop)


@dataclass(frozen=True)
class Frame:
    sequence: int
    timestamp_us: int
    payload: MotionCommand | ChassisTelemetry


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE. The standard library routine uses polynomial 0x1021."""
    return binascii.crc_hqx(data, 0xFFFF)


def encode_frame(payload: MotionCommand | ChassisTelemetry, sequence: int,
                 timestamp_us: int) -> bytes:
    _check_int("sequence", sequence, 0xFFFF)
    _check_int("timestamp_us", timestamp_us, 0xFFFFFFFFFFFFFFFF)
    p = payload
    if isinstance(p, MotionCommand):
        kind = COMMAND_TYPE
        body = _COMMAND.pack(round(p.linear_mps * 1000), round(p.angular_rad_s * 1000),
                             round(p.tray_tilt_limit_deg * 100), p.slot, p.emergency_stop)
    elif isinstance(p, ChassisTelemetry):
        kind = TELEMETRY_TYPE
        body = _TELEMETRY.pack(round(p.roll_rate_rad_s * 1000), round(p.pitch_rate_rad_s * 1000),
                               round(p.yaw_rate_rad_s * 1000), round(p.roll_deg * 100),
                               round(p.pitch_deg * 100), round(p.left_wheel_mps * 1000),
                               round(p.right_wheel_mps * 1000), p.emergency_stop)
    else:
        raise TypeError("payload must be MotionCommand or ChassisTelemetry")
    data = _HEADER.pack(SYNC, VERSION, kind, 0, len(body), sequence, timestamp_us) + body
    return data + _CRC.pack(crc16(data[len(SYNC):]))


def _expected_size(data: bytes | bytearray) -> int:
    """Check the first six bytes and return the full frame size."""
    if data[:2] != SYNC:
        raise SyncError("sync word not found")
    if data[2] != VERSION:
        raise VersionError(f"unsupported protocol version {data[2]}")
    size = _PAYLOAD_SIZE.get(data[3])
    if size is None:
        raise FrameTypeError(f"unknown frame type {data[3]}")
    if data[5] != size:
        raise FrameLengthError(f"payload length {data[5]} does not match type {data[3]}")
    return _OVERHEAD + size


def decode_frame(data: bytes) -> Frame:
    """Decode exactly one frame.

    Checks run in this order: minimum length, sync, version, type, length
    field, total length, CRC, reserved bits, payload range. Reserved bits and
    ranges are judged only after the CRC, so those errors indicate a sender
    fault instead of line noise.
    """
    data = bytes(memoryview(data))
    if len(data) < _OVERHEAD:
        raise FrameLengthError(f"{len(data)} bytes is shorter than any frame")
    size = _expected_size(data)
    if len(data) != size:
        raise FrameLengthError(f"expected {size} bytes, received {len(data)}")
    if crc16(data[2:-2]) != _CRC.unpack_from(data, size - 2)[0]:
        raise CrcError("checksum mismatch")
    _, _, kind, reserved, _, sequence, timestamp_us = _HEADER.unpack_from(data)
    layout = _COMMAND if kind == COMMAND_TYPE else _TELEMETRY
    values = layout.unpack_from(data, _HEADER.size)
    if reserved or values[-1] & ~1:
        raise ReservedBitsError("reserved bits must be zero")
    stop = values[-1] == 1
    if kind == COMMAND_TYPE:
        linear, angular, tilt, slot, _ = values
        payload = MotionCommand(linear / 1000, angular / 1000, slot, tilt / 100, stop)
    else:
        p, q, r, roll, pitch, left, right, _ = values
        payload = ChassisTelemetry(p / 1000, q / 1000, r / 1000, roll / 100, pitch / 100,
                                   left / 1000, right / 1000, stop)
    return Frame(sequence, timestamp_us, payload)


class StreamDecoder:
    """Recover frames from arbitrary chunks of a byte stream.

    After a rejection the scan resumes one byte later, so a genuine frame that
    follows noise or a partial frame is still found. Each contiguous unusable
    region yields one error, the first one seen, until the next valid frame.
    Input is consumed in small slices: at most MAX_FRAME_SIZE - 1 bytes stay
    buffered between calls and at most BUFFER_LIMIT bytes during a call.
    """

    BUFFER_LIMIT = 256

    def __init__(self):
        self._buffer = bytearray()
        self._in_error = False

    @property
    def buffered(self) -> int:
        return len(self._buffer)

    def feed(self, data: bytes) -> list[Frame | ProtocolError]:
        """Return frames and errors in stream order."""
        events: list[Frame | ProtocolError] = []
        data = bytes(memoryview(data))
        step = self.BUFFER_LIMIT - MAX_FRAME_SIZE
        for start in range(0, len(data), step):
            self._buffer += data[start:start + step]
            self._drain(events)
        return events

    def _reject(self, count: int, error: ProtocolError,
                events: list[Frame | ProtocolError]) -> None:
        del self._buffer[:count]
        if not self._in_error:
            events.append(error)
            self._in_error = True

    def _drain(self, events: list[Frame | ProtocolError]) -> None:
        buffer = self._buffer
        while buffer:
            start = buffer.find(SYNC)
            if start < 0:
                # A trailing first sync byte may be completed by the next chunk.
                start = len(buffer) - (buffer[-1] == SYNC[0])
            if start:
                self._reject(start, SyncError("bytes outside a frame"), events)
            if len(buffer) < _PREFIX:
                return
            try:
                size = _expected_size(buffer)
                if len(buffer) < size:
                    return
                frame = decode_frame(buffer[:size])
            except ProtocolError as error:
                self._reject(1, error, events)
                continue
            del buffer[:size]
            self._in_error = False
            events.append(frame)


RUNNING, DEGRADED, SAFE_HOLD = "RUNNING", "DEGRADED", "SAFE_HOLD"

# Latch reasons and fault counter keys.
NOT_STARTED = "NOT_STARTED"
FRAME_ERROR = "FRAME_ERROR"
FRAME_LOSS = "FRAME_LOSS"
OUT_OF_ORDER = "OUT_OF_ORDER"
DUPLICATE = "DUPLICATE"
TELEMETRY_CLOCK_ROLLBACK = "TELEMETRY_CLOCK_ROLLBACK"
LOCAL_CLOCK_ROLLBACK = "LOCAL_CLOCK_ROLLBACK"
HEARTBEAT_TIMEOUT = "HEARTBEAT_TIMEOUT"
SENSOR_LIMIT = "SENSOR_LIMIT"
EMERGENCY_STOP = "EMERGENCY_STOP"

SAFE_COMMAND = MotionCommand(0.0, 0.0, emergency_stop=True)
IDLE_COMMAND = MotionCommand(0.0, 0.0)


@dataclass(frozen=True)
class SafetyLimits:
    """Placeholder thresholds to be tuned on a real chassis.

    Both timeouts are exclusive: an age equal to the timeout is still valid.
    Sensor limits are inclusive in the same way.
    """

    heartbeat_timeout_us: int = 150_000
    command_timeout_us: int = 150_000
    hold_fault_score: int = 5
    recovery_frames: int = 20
    reset_frames: int = 3
    degraded_linear_mps: float = 0.3
    degraded_angular_rad_s: float = 0.5
    max_tilt_deg: float = 15.0
    max_body_rate_rad_s: float = 5.0
    max_wheel_mps: float = 3.5

    def __post_init__(self):
        # The one-second ceiling stops a typo from disabling the watchdog.
        ranges = {
            "heartbeat_timeout_us": (1, 1_000_000), "command_timeout_us": (1, 1_000_000),
            "hold_fault_score": (2, 1000), "recovery_frames": (1, 1000), "reset_frames": (1, 1000),
            "degraded_linear_mps": (0, MAX_LINEAR_MPS),
            "degraded_angular_rad_s": (0, MAX_ANGULAR_RAD_S),
            "max_tilt_deg": (0, MAX_BODY_TILT_DEG),
            "max_body_rate_rad_s": (0, MAX_BODY_RATE_RAD_S), "max_wheel_mps": (0, MAX_WHEEL_MPS),
        }
        for field in fields(self):
            value = getattr(self, field.name)
            low, high = ranges[field.name]
            if low:
                valid = type(value) is int and low <= value <= high
            else:
                valid = type(value) in (int, float) and 0 < value <= high
            if not valid:
                raise ValueError(f"{field.name} is outside its allowed range")


class WatchdogSafetySupervisor:
    """Gate motion commands on telemetry health. Not a certified safety function.

    Every method takes the caller's monotonic time in integer microseconds.
    No system clock is read, so equal call sequences give equal results. Call
    tick() periodically: it detects a silent link and returns the command to
    send. Telemetry timestamps come from another clock and are only compared
    with each other.

    from        trigger                                         to
    SAFE_HOLD   start() before any latched fault, link healthy  RUNNING
    SAFE_HOLD   reset() after a latched fault, link healthy     RUNNING
    RUNNING     soft fault                                      DEGRADED
    DEGRADED    recovery_frames consecutive clean frames        RUNNING
    DEGRADED    fault score reaches hold_fault_score            SAFE_HOLD
    any         hard fault                                      SAFE_HOLD

    The initial state is SAFE_HOLD with reason NOT_STARTED. Healthy link means
    that the last reset_frames telemetry frames were clean, arrived after the
    latch and are fresh, and that no emergency stop is pending. A clean frame
    is accepted without a gap, within sensor limits and with the stop released.

    Soft faults: malformed frame or CRC error, duplicate, out of order,
    telemetry clock not advancing, each scoring 1, and frame loss, scoring 1 per
    missing frame. A corrupted frame therefore scores 1 on arrival and 1 more
    for the gap it leaves. The score clears only on return to RUNNING. A burst
    of loss can pass straight from RUNNING to SAFE_HOLD.

    Hard faults: emergency stop, heartbeat timeout, sensor limit (including a
    CRC-valid payload outside the wire range), and the caller's clock moving
    backwards.

    Rejected frames never refresh the heartbeat, sequence or time baseline. A
    CRC-valid emergency stop still latches when its frame is a duplicate or old.
    A gap is accepted: the newer frame is valid, but it counts as loss.
    Sequence differences are taken modulo 65536: 1 to 32767 is newer.
    """

    def __init__(self, limits: SafetyLimits = SafetyLimits()):
        if not isinstance(limits, SafetyLimits):
            raise TypeError("limits must be SafetyLimits")
        self.limits = limits
        self.state = SAFE_HOLD
        self.reason: str | None = NOT_STARTED
        self.fault_counts: dict[str, int] = {}
        self.fault_score = 0
        self._clean = 0
        self._now_us = 0
        self._heartbeat_us: int | None = None
        self._sequence: int | None = None
        self._timestamp_us = 0
        self._command: MotionCommand | None = None
        self._issued_us = -1  # newest accepted issue time
        self._enabled_us = 0
        self._stop_issued_us: int | None = None  # pending upstream emergency stop

    def start(self, now_us: int) -> bool:
        """Leave the initial hold. Use reset() once a fault has latched."""
        self._advance(now_us)
        return self.reason == NOT_STARTED and self._enable()

    def reset(self, now_us: int) -> bool:
        """Clear a latched fault if the link is healthy. False leaves the latch."""
        self._advance(now_us)
        return self.state == SAFE_HOLD and self.reason != NOT_STARTED and self._enable()

    def resynchronize(self, now_us: int) -> bool:
        """In SAFE_HOLD only, forget the telemetry baseline without releasing.

        Needed after a chassis restart or an outage longer than half the
        sequence range, when all further frames would look old. New clean
        frames and an explicit start() or reset() are still required.
        """
        self._advance(now_us)
        if self.state != SAFE_HOLD:
            return False
        self._sequence = self._heartbeat_us = None
        self._clean = 0
        return True

    def submit_command(self, command: MotionCommand, issued_us: int, now_us: int) -> bool:
        """Offer an upstream command and return whether it may drive motion.

        issued_us uses the same clock as now_us. Commands that are expired, from
        the future, not newer than the previous one, or issued no later than the
        latest start or reset are refused. Nothing is stored during SAFE_HOLD.
        An emergency stop always latches, and only a newer command without the
        stop flag releases that request for a later reset().
        """
        if not isinstance(command, MotionCommand):
            raise TypeError("command must be MotionCommand")
        self._check_time(issued_us)
        self._advance(now_us)
        if command.emergency_stop:
            self._stop_issued_us = max(min(issued_us, now_us), self._stop_issued_us or 0)
            self._hold(EMERGENCY_STOP)
            return False
        if (not self._issued_us < issued_us <= now_us
                or now_us - issued_us > self.limits.command_timeout_us):
            return False
        self._issued_us = issued_us
        if self._stop_issued_us is not None and issued_us > self._stop_issued_us:
            self._stop_issued_us = None
        if self.state == SAFE_HOLD or issued_us <= self._enabled_us:
            return False
        self._command = command
        return True

    def receive_telemetry(self, data: bytes, now_us: int) -> bool:
        """Decode one complete telemetry frame and return whether it was accepted."""
        try:
            event: Frame | ProtocolError = decode_frame(data)
        except ProtocolError as error:
            event = error
        return self.receive_event(event, now_us)

    def receive_event(self, event: Frame | ProtocolError, now_us: int) -> bool:
        """Process one StreamDecoder event. The timeout is evaluated first."""
        if not isinstance(event, (Frame, ProtocolError)):
            raise TypeError("event must be Frame or ProtocolError")
        self._advance(now_us)
        if isinstance(event, PayloadRangeError):
            self._hold(SENSOR_LIMIT)
            return False
        if isinstance(event, ProtocolError) or not isinstance(event.payload, ChassisTelemetry):
            self._soft_fault(FRAME_ERROR)
            return False
        telemetry = event.payload
        if telemetry.emergency_stop:
            self._hold(EMERGENCY_STOP)

        missing = 0
        if self._sequence is not None:
            delta = (event.sequence - self._sequence) & 0xFFFF
            if delta == 0:
                self._soft_fault(DUPLICATE)
                return False
            if delta >= 0x8000:
                self._soft_fault(OUT_OF_ORDER)
                return False
            if event.timestamp_us <= self._timestamp_us:
                self._soft_fault(TELEMETRY_CLOCK_ROLLBACK)
                return False
            missing = delta - 1
        self._sequence, self._timestamp_us = event.sequence, event.timestamp_us
        self._heartbeat_us = now_us

        if self._outside_limits(telemetry):
            self._hold(SENSOR_LIMIT)
        elif missing:
            self._soft_fault(FRAME_LOSS, missing)
        elif not telemetry.emergency_stop:
            self._clean += 1
            if self.state == DEGRADED and self._clean >= self.limits.recovery_frames:
                self.state, self.reason, self.fault_score = RUNNING, None, 0
        return True

    def tick(self, now_us: int) -> MotionCommand:
        """Evaluate timeouts and return the command that may be sent now.

        SAFE_HOLD always returns SAFE_COMMAND. Without a current upstream command
        the result is IDLE_COMMAND: zero velocity, no latch. DEGRADED scales both
        velocities by one factor, which keeps the path curvature.
        """
        self._advance(now_us)
        if self.state == SAFE_HOLD:
            return SAFE_COMMAND
        command = self._command
        if command is None or now_us - self._issued_us > self.limits.command_timeout_us:
            self._command = None
            return IDLE_COMMAND
        if self.state == RUNNING:
            return command
        v_max, w_max = self.limits.degraded_linear_mps, self.limits.degraded_angular_rad_s
        v, w = command.linear_mps, command.angular_rad_s
        ratio = max(abs(v) / v_max, abs(w) / w_max)
        if ratio <= 1:
            return command
        return MotionCommand(min(v_max, max(-v_max, v / ratio)),
                             min(w_max, max(-w_max, w / ratio)),
                             command.slot, command.tray_tilt_limit_deg)

    @staticmethod
    def _check_time(value: int) -> None:
        if type(value) is not int or value < 0:
            raise ValueError("time must be a nonnegative integer in microseconds")

    def _advance(self, now_us: int) -> None:
        self._check_time(now_us)
        if now_us < self._now_us:
            # Ages can no longer be trusted. Adopt the new clock but require
            # new telemetry, a reset, and commands issued after that reset.
            self._heartbeat_us = None
            self._issued_us = -1
            if self._stop_issued_us is not None:
                self._stop_issued_us = min(self._stop_issued_us, now_us)
            self._hold(LOCAL_CLOCK_ROLLBACK)
        self._now_us = now_us
        if (self._heartbeat_us is not None
                and now_us - self._heartbeat_us > self.limits.heartbeat_timeout_us):
            self._heartbeat_us = None
            self._hold(HEARTBEAT_TIMEOUT)

    def _enable(self) -> bool:
        # Every fault and every latch zeroes _clean, so the count also proves
        # that the stop is released and the readings are within limits.
        if (self._heartbeat_us is None or self._clean < self.limits.reset_frames
                or self._stop_issued_us is not None):
            return False
        self.state, self.reason = RUNNING, None
        self.fault_score = self._clean = 0
        self._command = None
        self._enabled_us = self._now_us
        return True

    def _count(self, fault: str) -> None:
        self.fault_counts[fault] = self.fault_counts.get(fault, 0) + 1
        self._clean = 0

    def _soft_fault(self, fault: str, score: int = 1) -> None:
        self._count(fault)
        if self.state == SAFE_HOLD:
            return
        self.fault_score += score
        self.state, self.reason = DEGRADED, fault
        if self.fault_score >= self.limits.hold_fault_score:
            self._latch(fault)

    def _hold(self, fault: str) -> None:
        self._count(fault)
        self._latch(fault)

    def _latch(self, fault: str) -> None:
        """Keep the first reason while held. Later faults only add to the counts."""
        if self.state != SAFE_HOLD or self.reason == NOT_STARTED:
            self.reason = fault
        self.state = SAFE_HOLD
        self._command = None

    def _outside_limits(self, t: ChassisTelemetry) -> bool:
        limits = self.limits
        return (max(abs(t.roll_deg), abs(t.pitch_deg)) > limits.max_tilt_deg
                or max(abs(t.roll_rate_rad_s), abs(t.pitch_rate_rad_s),
                       abs(t.yaw_rate_rad_s)) > limits.max_body_rate_rad_s
                or max(abs(t.left_wheel_mps),
                       abs(t.right_wheel_mps)) > limits.max_wheel_mps)
