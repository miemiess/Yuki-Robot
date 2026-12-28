"""Synthetic frames and injected faults only. No chassis hardware is involved."""

import dataclasses
import math
import random
import statistics
import struct
import time
import unittest

from planner import hil_protocol as hil
from planner.hil_protocol import (
    DEGRADED, IDLE_COMMAND, RUNNING, SAFE_COMMAND, SAFE_HOLD, ChassisTelemetry, CrcError, Frame,
    FrameLengthError, FrameTypeError, MotionCommand, PayloadRangeError, ProtocolError,
    ReservedBitsError, SafetyLimits, StreamDecoder, SyncError, VersionError,
    WatchdogSafetySupervisor, crc16, decode_frame, encode_frame,
)

MS = 1000
PERIOD = 10 * MS
COMMAND = MotionCommand(1.234, -0.567, 2, 12.34)
TELEMETRY = ChassisTelemetry(0.011, -0.022, 0.333, 1.25, -2.5, 0.8, 0.9)
FAST = MotionCommand(1.2, 1.0, 1, 10.0)


def with_crc(data):
    """Recompute the checksum so that checks behind it can be reached."""
    return bytes(data[:-2]) + struct.pack("<H", crc16(bytes(data[2:-2])))


def patched(frame, offset, value):
    data = bytearray(frame)
    data[offset] = value
    return with_crc(data)


class Rig:
    """Drive a supervisor with a simulated 100 Hz chassis and explicit time."""

    def __init__(self, limits=SafetyLimits(), sequence=0, start=True):
        self.sup = WatchdogSafetySupervisor(limits)
        self.now = 1_000_000
        self.sequence = sequence
        self.offset = 5_000_000  # chassis clock minus local clock
        if start:
            self.good(limits.reset_frames)
            if not self.sup.start(self.now):
                raise AssertionError("rig did not start")

    def frame(self, sequence=None, timestamp=None, **changes):
        return encode_frame(dataclasses.replace(TELEMETRY, **changes),
                            self.sequence if sequence is None else sequence,
                            self.now + self.offset if timestamp is None else timestamp)

    def send(self, wait=PERIOD, **kwargs):
        """Advance time and deliver the next frame in sequence."""
        self.now += wait
        self.sequence = (self.sequence + 1) & 0xFFFF
        return self.sup.receive_telemetry(self.frame(**kwargs), self.now)

    def good(self, count=1):
        return all([self.send() for _ in range(count)])

    def drive(self, command=FAST):
        """Submit a command issued just now and return the gated output."""
        self.now += 1
        self.sup.submit_command(command, self.now, self.now)
        return self.sup.tick(self.now)


class CodecTests(unittest.TestCase):
    def test_crc_variant(self):
        self.assertEqual(crc16(b"123456789"), 0x29B1)
        self.assertEqual(crc16(b""), 0xFFFF)

        def bitwise(data):
            crc = 0xFFFF
            for byte in data:
                crc ^= byte << 8
                for _ in range(8):
                    crc = (crc << 1 ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
            return crc

        rng = random.Random(1)
        for size in range(40):
            data = rng.randbytes(size)
            self.assertEqual(crc16(data), bitwise(data))

    def test_exact_layout(self):
        self.assertEqual((hil.COMMAND_FRAME_SIZE, hil.TELEMETRY_FRAME_SIZE), (26, 33))
        frame = encode_frame(MotionCommand(1.0, -1.0, 2, 12.34, True), 0x1234, 0x0102030405060708)
        self.assertEqual(frame[:-2].hex(), "aa55" "01" "01" "00" "08" "3412" "0807060504030201"
                         "e803" "18fc" "d204" "02" "01")
        self.assertEqual(frame[-2:], struct.pack("<H", crc16(frame[2:-2])))
        frame = encode_frame(ChassisTelemetry(1, 2, 3, 4, 5, -1, 1), 1, 2)
        self.assertEqual(frame[:-2].hex(), "aa55" "01" "02" "00" "0f" "0100" "0200000000000000"
                         "e803" "d007" "b80b" "9001" "f401" "18fc" "e803" "00")

    def test_round_trip_and_boundaries(self):
        v, w, tilt = hil.MAX_LINEAR_MPS, hil.MAX_ANGULAR_RAD_S, hil.MAX_TRAY_TILT_DEG
        rate, body, wheel = hil.MAX_BODY_RATE_RAD_S, hil.MAX_BODY_TILT_DEG, hil.MAX_WHEEL_MPS
        payloads = [
            COMMAND, TELEMETRY, MotionCommand(0, 0),
            MotionCommand(v, w, hil.MAX_SLOT, tilt, True), MotionCommand(-v, -w, 0, 0.0),
            ChassisTelemetry(rate, rate, rate, body, body, wheel, wheel, True),
            ChassisTelemetry(-rate, -rate, -rate, -body, -body, -wheel, -wheel),
        ]
        for payload in payloads:
            for sequence, stamp in ((0, 0), (0xFFFF, 2**64 - 1)):
                with self.subTest(payload=payload, sequence=sequence):
                    data = encode_frame(payload, sequence, stamp)
                    self.assertEqual(decode_frame(data), Frame(sequence, stamp, payload))
                    self.assertEqual(decode_frame(bytearray(data)), decode_frame(data))

    def test_quantization_error_is_at_most_half_a_step(self):
        rng = random.Random(2)
        for _ in range(300):
            sent = MotionCommand(rng.uniform(-3, 3), rng.uniform(-6, 6), 0, rng.uniform(0, 30))
            got = decode_frame(encode_frame(sent, 0, 0)).payload
            self.assertLessEqual(abs(got.linear_mps - sent.linear_mps), 0.0005 + 1e-12)
            self.assertLessEqual(abs(got.angular_rad_s - sent.angular_rad_s), 0.0005 + 1e-12)
            self.assertLessEqual(abs(got.tray_tilt_limit_deg - sent.tray_tilt_limit_deg),
                                 0.005 + 1e-12)

    def test_invalid_values_raise_before_any_bytes_exist(self):
        limits = {
            COMMAND: {"linear_mps": 3, "angular_rad_s": 6, "tray_tilt_limit_deg": 30},
            TELEMETRY: {"roll_rate_rad_s": 30, "pitch_rate_rad_s": 30, "yaw_rate_rad_s": 30,
                        "roll_deg": 90, "pitch_deg": 90, "left_wheel_mps": 5,
                        "right_wheel_mps": 5},
        }
        for payload, names in limits.items():
            for name, limit in names.items():
                low = 0 if name == "tray_tilt_limit_deg" else -limit
                for bad in (math.nan, math.inf, -math.inf, math.nextafter(limit, math.inf),
                            math.nextafter(low, -math.inf), 70_000, 10**400, True, None, "1"):
                    with self.subTest(name=name, bad=str(bad)[:12]):
                        with self.assertRaises(PayloadRangeError):
                            encode_frame(dataclasses.replace(payload, **{name: bad}), 0, 0)
        for bad in (-1, 4, 1.0, True, None):
            with self.assertRaises(PayloadRangeError):
                dataclasses.replace(COMMAND, slot=bad)
        for payload in (COMMAND, TELEMETRY):
            for bad in (0, 1, None):
                with self.assertRaises(PayloadRangeError):
                    dataclasses.replace(payload, emergency_stop=bad)
        for bad in (-1, 0x10000, 1.0, True, None):
            with self.assertRaises(PayloadRangeError):
                encode_frame(COMMAND, bad, 0)
        for bad in (-1, 2**64, 1.0, math.nan):
            with self.assertRaises(PayloadRangeError):
                encode_frame(COMMAND, 0, bad)
        with self.assertRaises(TypeError):
            encode_frame(None, 0, 0)

    def test_every_single_bit_flip_is_rejected(self):
        for payload in (COMMAND, TELEMETRY):
            frame = encode_frame(payload, 513, 123_456_789)
            for bit in range(len(frame) * 8):
                with self.subTest(kind=type(payload).__name__, bit=bit):
                    data = bytearray(frame)
                    data[bit // 8] ^= 1 << bit % 8
                    with self.assertRaises(ProtocolError):
                        decode_frame(data)

    def test_length_errors(self):
        for payload in (COMMAND, TELEMETRY):
            frame = encode_frame(payload, 1, 2)
            for size in range(len(frame)):
                with self.subTest(size=size), self.assertRaises(FrameLengthError):
                    decode_frame(frame[:size])
            with self.assertRaises(FrameLengthError):
                decode_frame(frame + b"\0")
            for length in (0, len(frame) - 19, len(frame) - 17, 255):
                with self.assertRaises(FrameLengthError):
                    decode_frame(patched(frame, 5, length))
        # The two types may not borrow each other's length.
        with self.assertRaises(FrameLengthError):
            decode_frame(patched(encode_frame(COMMAND, 1, 2), 3, hil.TELEMETRY_TYPE))

    def test_header_errors_with_a_valid_checksum(self):
        for payload in (COMMAND, TELEMETRY):
            frame = encode_frame(payload, 1, 2)
            for offset, values, error in ((0, (0, 0x55), SyncError), (1, (0, 0xAA), SyncError),
                                          (2, (0, 2, 255), VersionError),
                                          (3, (0, 3, 255), FrameTypeError)):
                for value in values:
                    with self.subTest(offset=offset, value=value), self.assertRaises(error):
                        decode_frame(patched(frame, offset, value))

    def test_reserved_bits_and_crc_are_distinguished(self):
        for payload in (COMMAND, TELEMETRY):
            frame = encode_frame(payload, 1, 2)
            for bit in range(8):
                with self.subTest(bit=bit), self.assertRaises(ReservedBitsError):
                    decode_frame(patched(frame, 4, 1 << bit))
                if bit:
                    with self.assertRaises(ReservedBitsError):
                        decode_frame(patched(frame, len(frame) - 3, 1 << bit))
            data = bytearray(frame)
            data[4] = 1
            with self.assertRaises(CrcError):
                decode_frame(data)

    def test_payload_range_is_checked_on_decode(self):
        def forged(payload, offset, fmt, value):
            data = bytearray(encode_frame(payload, 1, 2))
            struct.pack_into(fmt, data, 16 + offset, value)
            return with_crc(data)

        cases = [(COMMAND, 0, "<h", 3001), (COMMAND, 0, "<h", -32768), (COMMAND, 2, "<h", 6001),
                 (COMMAND, 4, "<H", 3001), (COMMAND, 6, "<B", 4)]
        cases += [(TELEMETRY, offset, "<h", sign * raw)
                  for offset, raw in zip(range(0, 14, 2), (30001,) * 3 + (9001,) * 2 + (5001,) * 2)
                  for sign in (1, -1)]
        for case in cases:
            with self.subTest(case=case[1:]), self.assertRaises(PayloadRangeError):
                decode_frame(forged(*case))

    def test_random_bytes_only_raise_protocol_errors(self):
        rng = random.Random(3)
        frames = [encode_frame(COMMAND, 1, 2), encode_frame(TELEMETRY, 1, 2)]
        for i in range(6000):
            if i % 2:
                data = rng.randbytes(rng.randrange(60))
            else:
                data = bytearray(rng.choice(frames))
                for _ in range(rng.randrange(1, 5)):
                    data[rng.randrange(2, len(data))] = rng.randrange(256)
                data = with_crc(data)
            try:
                frame = decode_frame(data)
            except ProtocolError:
                continue
            self.assertEqual(encode_frame(frame.payload, frame.sequence, frame.timestamp_us),
                             bytes(data))


class StreamTests(unittest.TestCase):
    def setUp(self):
        self.frames = [encode_frame(COMMAND if i % 2 else TELEMETRY, i, i) for i in range(6)]
        self.expected = [decode_frame(f) for f in self.frames]

    def test_any_chunking_gives_the_same_events(self):
        data = (b"\x01\xaa" + self.frames[0] + self.frames[1][:11] + self.frames[2]
                + b"\xaa\x55\xaa\x55" + self.frames[3] + b"\xaa" + self.frames[4])
        whole = StreamDecoder().feed(data)
        self.assertEqual([e for e in whole if isinstance(e, Frame)],
                         [self.expected[i] for i in (0, 2, 3, 4)])
        self.assertEqual(sum(isinstance(e, ProtocolError) for e in whole), 4)
        for size in (1, 2, 7, 32, 33, 34):
            decoder, events = StreamDecoder(), []
            for i in range(0, len(data), size):
                events += decoder.feed(data[i:i + size])
            with self.subTest(size=size):
                self.assertEqual(list(map(repr, events)), list(map(repr, whole)))
                self.assertEqual(decoder.buffered, 0)

    def test_corrupted_frame_gives_one_error_and_resynchronizes(self):
        bad = bytearray(self.frames[1])
        bad[17] ^= 4
        events = StreamDecoder().feed(self.frames[0] + bad + self.frames[2])
        self.assertEqual([type(e) for e in events], [Frame, CrcError, Frame])

    def test_buffer_is_bounded(self):
        rng = random.Random(4)
        decoder = StreamDecoder()
        header = self.frames[0][:6]
        for chunk in (b"\0" * 100_000, hil.SYNC * 5000, header * 5000, rng.randbytes(50_000)):
            decoder.feed(chunk)
            self.assertLess(decoder.buffered, hil.MAX_FRAME_SIZE)
        # A false header can hold back fewer bytes than one full frame.
        events = decoder.feed(self.frames[0] + self.frames[1] + self.frames[2])
        self.assertEqual(events[-1], self.expected[2])

    def test_random_noise_between_frames(self):
        rng = random.Random(5)
        decoder, found = StreamDecoder(), []
        for frame in self.frames * 50:
            noise = bytes(b for b in rng.randbytes(rng.randrange(80)) if b != hil.SYNC[0])
            found += [e for e in decoder.feed(noise + frame) if isinstance(e, Frame)]
        self.assertEqual(found, self.expected * 50)


class StartTests(unittest.TestCase):
    def test_no_motion_before_telemetry_and_start(self):
        rig = Rig(start=False)
        self.assertEqual((rig.sup.state, rig.sup.reason), (SAFE_HOLD, hil.NOT_STARTED))
        self.assertEqual(rig.drive(), SAFE_COMMAND)
        self.assertFalse(rig.sup.start(rig.now))
        self.assertFalse(rig.sup.reset(rig.now))
        rig.good(2)
        self.assertFalse(rig.sup.start(rig.now))
        rig.good(50)
        self.assertEqual(rig.drive(), SAFE_COMMAND)
        self.assertFalse(rig.sup.reset(rig.now))  # nothing latched: start() is required
        self.assertTrue(rig.sup.start(rig.now))
        self.assertEqual(rig.sup.tick(rig.now), IDLE_COMMAND)
        self.assertEqual(rig.drive(), FAST)
        self.assertFalse(rig.sup.start(rig.now))
        self.assertFalse(rig.sup.reset(rig.now))

    def test_fault_before_start_needs_reset(self):
        rig = Rig(start=False)
        rig.send(emergency_stop=True)
        rig.good(3)
        self.assertEqual(rig.sup.reason, hil.EMERGENCY_STOP)
        self.assertFalse(rig.sup.start(rig.now))
        self.assertTrue(rig.sup.reset(rig.now))

    def test_limits_are_validated(self):
        for name in ("heartbeat_timeout_us", "command_timeout_us", "hold_fault_score",
                     "recovery_frames", "reset_frames"):
            for bad in (0, -1, 1.5, True, None, 10**9, math.nan):
                with self.subTest(name=name, bad=bad), self.assertRaises(ValueError):
                    SafetyLimits(**{name: bad})
        for name in ("degraded_linear_mps", "degraded_angular_rad_s", "max_tilt_deg",
                     "max_body_rate_rad_s", "max_wheel_mps"):
            for bad in (0, -1, 1000, True, None, math.nan, math.inf):
                with self.subTest(name=name, bad=bad), self.assertRaises(ValueError):
                    SafetyLimits(**{name: bad})
        with self.assertRaises(ValueError):
            SafetyLimits(hold_fault_score=1)
        with self.assertRaises(TypeError):
            WatchdogSafetySupervisor(None)

    def test_invalid_arguments(self):
        sup = WatchdogSafetySupervisor()
        for bad in (-1, 1.0, True, None, math.nan):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                sup.tick(bad)
        with self.assertRaises(ValueError):
            sup.submit_command(FAST, -1, 0)
        with self.assertRaises(TypeError):
            sup.submit_command(None, 0, 0)
        with self.assertRaises(TypeError):
            sup.receive_event(None, 0)


class TimeoutTests(unittest.TestCase):
    def test_heartbeat_boundary_on_tick(self):
        for age_ms, state in ((149, RUNNING), (150, RUNNING), (151, SAFE_HOLD)):
            with self.subTest(age_ms=age_ms):
                rig = Rig()
                rig.sup.tick(rig.now + age_ms * MS)
                self.assertEqual(rig.sup.state, state)
        rig = Rig()
        self.assertEqual(rig.sup.tick(rig.now + 150 * MS + 1), SAFE_COMMAND)
        self.assertEqual(rig.sup.reason, hil.HEARTBEAT_TIMEOUT)

    def test_heartbeat_boundary_on_late_frame(self):
        for age_ms, state in ((149, RUNNING), (150, RUNNING), (151, SAFE_HOLD)):
            with self.subTest(age_ms=age_ms):
                rig = Rig()
                self.assertTrue(rig.send(wait=age_ms * MS))
                self.assertEqual(rig.sup.state, state)

    def test_custom_timeout(self):
        rig = Rig(SafetyLimits(heartbeat_timeout_us=60 * MS))
        rig.sup.tick(rig.now + 60 * MS)
        self.assertEqual(rig.sup.state, RUNNING)
        rig.sup.tick(rig.now + 60 * MS + 1)
        self.assertEqual(rig.sup.state, SAFE_HOLD)

    def test_rejected_frames_do_not_refresh_anything(self):
        def corrupt(rig):
            data = bytearray(rig.frame(sequence=rig.sequence + 1))
            data[20] ^= 1
            return data

        cases = {
            hil.FRAME_ERROR: corrupt,
            hil.DUPLICATE: lambda rig: rig.frame(),
            hil.OUT_OF_ORDER: lambda rig: rig.frame(sequence=rig.sequence - 1),
            hil.TELEMETRY_CLOCK_ROLLBACK:
                lambda rig: rig.frame(sequence=rig.sequence + 1, timestamp=1),
        }
        for fault, build in cases.items():
            with self.subTest(fault=fault):
                rig = Rig(sequence=100)
                last_good = rig.now
                rig.now += 100 * MS
                self.assertFalse(rig.sup.receive_telemetry(build(rig), rig.now))
                self.assertEqual((rig.sup.state, rig.sup.reason), (DEGRADED, fault))
                rig.sup.tick(last_good + 150 * MS)
                self.assertEqual(rig.sup.state, DEGRADED)
                rig.sup.tick(last_good + 150 * MS + 1)
                self.assertEqual((rig.sup.state, rig.sup.reason),
                                 (SAFE_HOLD, hil.HEARTBEAT_TIMEOUT))
                # The next genuine frame still follows the last accepted one.
                rig.now = last_good + 160 * MS
                self.assertTrue(rig.send())
                self.assertNotIn(hil.FRAME_LOSS, rig.sup.fault_counts)

    def test_local_clock_rollback(self):
        rig = Rig()
        rig.drive()
        rig.now -= 1
        self.assertEqual(rig.sup.tick(rig.now), SAFE_COMMAND)
        self.assertEqual(rig.sup.reason, hil.LOCAL_CLOCK_ROLLBACK)
        self.assertFalse(rig.sup.reset(rig.now))
        rig.now, rig.offset = 1000, rig.offset + 2_000_000  # local clock restarts, chassis does not
        rig.good(3)
        self.assertFalse(rig.sup.reset(rig.now - PERIOD))  # going back again latches again
        rig.good(3)
        self.assertTrue(rig.sup.reset(rig.now))
        self.assertEqual(rig.drive(), FAST)


class SequenceTests(unittest.TestCase):
    def test_wrap_is_not_a_fault(self):
        rig = Rig(sequence=0xFFF0)
        self.assertTrue(rig.good(40))
        self.assertLess(rig.sequence, 40)
        self.assertEqual((rig.sup.state, rig.sup.fault_counts), (RUNNING, {}))

    def test_loss_duplicate_and_order_across_the_wrap(self):
        rig = Rig(sequence=0xFFFC)
        self.assertEqual(rig.sequence, 0xFFFF)
        rig.sequence = 1
        self.assertTrue(rig.send())  # 0 and 1 are missing
        self.assertEqual((rig.sup.state, rig.sup.reason, rig.sup.fault_score),
                         (DEGRADED, hil.FRAME_LOSS, 2))
        rig.now += PERIOD
        self.assertFalse(rig.sup.receive_telemetry(rig.frame(sequence=0xFFFF), rig.now))
        self.assertEqual(rig.sup.reason, hil.OUT_OF_ORDER)
        self.assertFalse(rig.sup.receive_telemetry(rig.frame(), rig.now))
        self.assertEqual((rig.sup.reason, rig.sup.fault_score), (hil.DUPLICATE, 4))

    def test_half_range_boundary(self):
        for delta, accepted in ((0x7FFF, True), (0x8000, False)):
            rig = Rig()
            rig.sequence += delta - 1
            self.assertEqual(rig.send(), accepted)

    def test_large_burst_loss_holds_at_once(self):
        for missing, state in ((4, DEGRADED), (5, SAFE_HOLD)):
            rig = Rig()
            rig.sequence += missing
            rig.send()
            self.assertEqual(rig.sup.state, state)

    def test_chassis_timestamp_must_advance(self):
        for shift, accepted in ((-1, False), (0, False), (1, True)):
            rig = Rig()
            last = rig.now + rig.offset
            self.assertEqual(rig.send(timestamp=last + shift), accepted)
            self.assertEqual(rig.sup.state, RUNNING if accepted else DEGRADED)

    def test_chassis_restart_needs_resynchronize(self):
        rig = Rig(sequence=500)
        self.assertFalse(rig.sup.resynchronize(rig.now))  # only allowed in SAFE_HOLD
        rig.sequence, rig.offset = -1, -rig.now
        rig.good(30)
        self.assertEqual(rig.sup.state, SAFE_HOLD)
        self.assertFalse(rig.sup.reset(rig.now))
        self.assertTrue(rig.sup.resynchronize(rig.now))
        self.assertFalse(rig.sup.reset(rig.now))
        self.assertEqual(rig.sup.state, SAFE_HOLD)
        rig.good(3)
        self.assertTrue(rig.sup.reset(rig.now))


class DegradedTests(unittest.TestCase):
    def bad(self, rig):
        rig.sup.receive_telemetry(b"noise", rig.now)

    def test_speed_is_limited_and_curvature_kept(self):
        rig = Rig()
        self.bad(rig)
        for command in (FAST, MotionCommand(-3, 0.1), MotionCommand(0.1, -6), MotionCommand(3, 6)):
            out = rig.drive(command)
            self.assertLessEqual(abs(out.linear_mps), 0.3)
            self.assertLessEqual(abs(out.angular_rad_s), 0.5)
            self.assertAlmostEqual(out.linear_mps * command.angular_rad_s,
                                   out.angular_rad_s * command.linear_mps)
            self.assertGreater(out.linear_mps * command.linear_mps, 0)
            self.assertEqual((out.slot, out.tray_tilt_limit_deg, out.emergency_stop),
                             (command.slot, command.tray_tilt_limit_deg, False))
        slow = MotionCommand(0.2, 0.1)
        self.assertEqual(rig.drive(slow), slow)

    def test_recovery_needs_consecutive_clean_frames(self):
        rig = Rig()
        self.bad(rig)
        rig.good(19)
        self.assertEqual(rig.sup.state, DEGRADED)
        self.bad(rig)
        rig.good(19)
        self.assertEqual((rig.sup.state, rig.sup.fault_score), (DEGRADED, 2))
        rig.good()
        self.assertEqual((rig.sup.state, rig.sup.reason, rig.sup.fault_score), (RUNNING, None, 0))
        self.assertEqual(rig.drive(), FAST)

    def test_accumulated_soft_faults_hold(self):
        rig = Rig()
        for count in range(1, 6):
            self.assertEqual(rig.sup.state, RUNNING if count == 1 else DEGRADED)
            self.bad(rig)
            rig.good(5)
        self.assertEqual((rig.sup.state, rig.sup.reason), (SAFE_HOLD, hil.FRAME_ERROR))
        self.assertEqual(rig.drive(), SAFE_COMMAND)

    def test_command_frame_on_the_telemetry_link_is_a_fault(self):
        rig = Rig()
        self.assertFalse(rig.sup.receive_telemetry(encode_frame(FAST, 9, 9), rig.now))
        self.assertEqual((rig.sup.state, rig.sup.reason), (DEGRADED, hil.FRAME_ERROR))


class HoldTests(unittest.TestCase):
    def test_sensor_limits(self):
        limits = {"roll_deg": 15.0, "pitch_deg": 15.0, "roll_rate_rad_s": 5.0,
                  "pitch_rate_rad_s": 5.0, "yaw_rate_rad_s": 5.0,
                  "left_wheel_mps": 3.5, "right_wheel_mps": 3.5}
        for name, limit in limits.items():
            for sign in (1, -1):
                with self.subTest(name=name, sign=sign):
                    rig = Rig()
                    rig.send(**{name: sign * limit})
                    self.assertEqual(rig.sup.state, RUNNING)
                    rig.send(**{name: sign * (limit + 0.01)})
                    self.assertEqual((rig.sup.state, rig.sup.reason),
                                     (SAFE_HOLD, hil.SENSOR_LIMIT))
                    self.assertEqual(rig.drive(), SAFE_COMMAND)

    def test_payload_outside_wire_range_is_a_sensor_fault(self):
        rig = Rig()
        data = bytearray(rig.frame(sequence=rig.sequence + 1))
        struct.pack_into("<h", data, 16, 32767)
        self.assertFalse(rig.sup.receive_telemetry(with_crc(data), rig.now))
        self.assertEqual((rig.sup.state, rig.sup.reason), (SAFE_HOLD, hil.SENSOR_LIMIT))

    def test_safe_output_is_constant_zero_with_stop(self):
        self.assertEqual(SAFE_COMMAND, MotionCommand(0.0, 0.0, 0, 0.0, True))
        rig = Rig()
        rig.send(emergency_stop=True)
        outputs = {encode_frame(rig.drive(), 0, 0) for _ in range(20)}
        self.assertEqual(outputs, {encode_frame(SAFE_COMMAND, 0, 0)})

    def test_latch_survives_recovered_link(self):
        rig = Rig()
        rig.sup.tick(rig.now + 151 * MS)
        rig.now += 151 * MS
        for _ in range(100):
            rig.good()
            self.assertEqual(rig.drive(), SAFE_COMMAND)
        self.assertEqual((rig.sup.state, rig.sup.reason), (SAFE_HOLD, hil.HEARTBEAT_TIMEOUT))
        self.assertTrue(rig.sup.reset(rig.now))
        self.assertEqual((rig.sup.state, rig.sup.reason), (RUNNING, None))

    def test_reset_refused_until_stop_released_and_healthy(self):
        rig = Rig()
        rig.send(emergency_stop=True)
        self.assertEqual(rig.sup.reason, hil.EMERGENCY_STOP)
        for _ in range(5):
            rig.send(emergency_stop=True)
            self.assertFalse(rig.sup.reset(rig.now))
        rig.good(2)
        self.assertFalse(rig.sup.reset(rig.now))
        rig.send(roll_deg=20.0)
        rig.good(2)
        self.assertFalse(rig.sup.reset(rig.now))
        rig.good(1)
        self.assertFalse(rig.sup.reset(rig.now + 151 * MS))  # healthy but stale
        self.assertEqual(rig.sup.state, SAFE_HOLD)
        rig.now += 151 * MS
        rig.good(2)
        self.assertFalse(rig.sup.reset(rig.now))
        rig.good(1)
        self.assertTrue(rig.sup.reset(rig.now))

    def test_frames_before_the_latch_do_not_count(self):
        rig = Rig()
        rig.good(50)
        rig.now += 1
        rig.sup.submit_command(MotionCommand(0, 0, emergency_stop=True), rig.now, rig.now)
        rig.now += 1
        rig.sup.submit_command(FAST, rig.now, rig.now)  # releases the upstream request
        self.assertFalse(rig.sup.reset(rig.now))

    def test_old_frame_with_stop_still_latches(self):
        rig = Rig(sequence=10)
        frame = rig.frame(sequence=rig.sequence - 1, emergency_stop=True)
        self.assertFalse(rig.sup.receive_telemetry(frame, rig.now))
        self.assertEqual((rig.sup.state, rig.sup.reason), (SAFE_HOLD, hil.EMERGENCY_STOP))


class CommandTests(unittest.TestCase):
    def test_old_command_is_dead_after_reset(self):
        rig = Rig()
        self.assertEqual(rig.drive(), FAST)
        rig.send(emergency_stop=True)
        rig.now += 1
        queued = rig.now
        rig.good(3)
        self.assertTrue(rig.sup.reset(rig.now))
        reset_at = rig.now
        self.assertEqual(rig.sup.tick(rig.now), IDLE_COMMAND)
        rig.now += 1
        for issued in (queued, reset_at):  # recent enough, but not issued after the reset
            self.assertFalse(rig.sup.submit_command(FAST, issued, rig.now))
            self.assertEqual(rig.sup.tick(rig.now), IDLE_COMMAND)
        self.assertEqual(rig.drive(), FAST)

    def test_command_expires_by_issue_time(self):
        rig = Rig()
        rig.now += 1
        issued = rig.now
        self.assertTrue(rig.sup.submit_command(FAST, issued, rig.now))
        while rig.now < issued + 140 * MS:
            rig.good()
        self.assertEqual(rig.sup.tick(issued + 150 * MS), FAST)
        self.assertEqual(rig.sup.tick(issued + 150 * MS + 1), IDLE_COMMAND)
        self.assertEqual(rig.sup.state, RUNNING)

    def test_stale_future_and_reordered_commands_are_refused(self):
        rig = Rig()
        start = rig.now
        rig.good(30)
        submit = rig.sup.submit_command
        self.assertFalse(submit(FAST, rig.now + 1, rig.now))
        self.assertFalse(submit(FAST, start + 1, rig.now))
        self.assertTrue(submit(FAST, rig.now, rig.now))
        self.assertFalse(submit(MotionCommand(3, 0), rig.now, rig.now))
        self.assertFalse(submit(MotionCommand(3, 0), rig.now - 1, rig.now))
        self.assertEqual(rig.sup.tick(rig.now), FAST)

    def test_upstream_stop_latches_until_a_newer_release(self):
        rig = Rig()
        rig.now += 1
        stop_at = rig.now
        stop = MotionCommand(1.0, 0.0, emergency_stop=True)
        rig.sup.submit_command(stop, stop_at, rig.now)
        self.assertEqual(rig.sup.tick(rig.now), SAFE_COMMAND)
        rig.good(3)
        self.assertFalse(rig.sup.reset(rig.now))
        rig.sup.submit_command(FAST, stop_at, rig.now)  # not newer than the stop
        self.assertFalse(rig.sup.reset(rig.now))
        rig.now += 1
        self.assertFalse(rig.sup.submit_command(FAST, rig.now, rig.now))
        self.assertTrue(rig.sup.reset(rig.now))
        self.assertEqual(rig.sup.tick(rig.now), IDLE_COMMAND)

    def test_expired_stop_command_is_still_honoured(self):
        rig = Rig()
        rig.good(50)
        rig.sup.submit_command(MotionCommand(0, 0, emergency_stop=True), 0, rig.now)
        self.assertEqual(rig.sup.state, SAFE_HOLD)


class ReplayTests(unittest.TestCase):
    def run_faults(self, seed):
        """Random mixture of faults, resets and commands. Return the full trace."""
        rng = random.Random(seed)
        rig = Rig()
        decoder = StreamDecoder()
        trace = []
        for _ in range(1500):
            rig.now += rng.choice((5, 10, 10, 10, 20)) * MS
            if rng.random() < 0.005:
                rig.now += 160 * MS
            rig.sequence = (rig.sequence + 1 + (rng.random() < 0.03)) & 0xFFFF
            data = bytearray(rig.frame(emergency_stop=rng.random() < 0.005,
                                       roll_deg=20.0 if rng.random() < 0.005 else 0.0))
            if rng.random() < 0.03:
                data[rng.randrange(len(data))] ^= 1 << rng.randrange(8)
            if rng.random() < 0.03:
                data = data * 2
            if rng.random() < 0.02:
                data = data[:rng.randrange(len(data))]
            for event in decoder.feed(data):
                rig.sup.receive_event(event, rig.now)
            if rng.random() < 0.1:
                rig.sup.reset(rig.now)
            out = rig.drive()
            if rig.sup.state == SAFE_HOLD:
                self.assertEqual(out, SAFE_COMMAND)
            elif rig.sup.state == DEGRADED:
                self.assertLessEqual(abs(out.linear_mps), 0.3)
            trace.append((rig.sup.state, rig.sup.reason, rig.sup.fault_score, out,
                          tuple(rig.sup.fault_counts.items())))
        return trace

    def test_same_faults_give_the_same_trace(self):
        for seed in range(3):
            trace = self.run_faults(seed)
            self.assertEqual(trace, self.run_faults(seed))
            self.assertEqual({step[0] for step in trace}, {RUNNING, DEGRADED, SAFE_HOLD})

    def test_random_bytes_never_enable_motion(self):
        rng = random.Random(6)
        sup, decoder = WatchdogSafetySupervisor(), StreamDecoder()
        for now in range(1, 3000):
            data = rng.randbytes(rng.randrange(50))
            sup.receive_telemetry(data, now)
            for event in decoder.feed(data):
                sup.receive_event(event, now)
            sup.submit_command(FAST, now, now)
            self.assertFalse(sup.start(now) or sup.reset(now))
            self.assertEqual(sup.tick(now), SAFE_COMMAND)


class PerformanceTests(unittest.TestCase):
    def test_median_cost_is_far_below_the_frame_period(self):
        """Loose regression guard, not a latency guarantee."""
        rig = Rig()
        costs = []
        for _ in range(1000):
            rig.now += PERIOD
            rig.sequence = (rig.sequence + 1) & 0xFFFF
            start = time.perf_counter_ns()
            rig.sup.receive_telemetry(rig.frame(), rig.now)
            rig.sup.submit_command(FAST, rig.now, rig.now)
            encode_frame(rig.sup.tick(rig.now), rig.sequence, rig.now)
            costs.append(time.perf_counter_ns() - start)
        self.assertEqual(rig.sup.state, RUNNING)
        self.assertLess(statistics.median(costs), 2_000_000)  # 20 % of a 10 ms period


if __name__ == "__main__":
    unittest.main()
