import struct
import threading

import pytest

from src import protocol_v2
from src.protocol import (
    DualDecoder,
    FRAME_LENGTH,
    Link,
    LinkError,
    Mode,
    decode,
    make_frame,
)
from src.protocol_v2 import MessageType


def test_frames_exactly_match_attached_protocol_examples():
    # 夹爪回执0x0013是实车下位机扩展，必须与机械臂0x0012区分。
    assert Mode.ACK_GRIPPER == 0x0013
    assert Mode.ACK_ARM == 0x0012
    assert Mode.ERROR_ARM == 0x10FF
    assert make_frame(Mode.MOVE_A, 0, 300, 260) == bytes.fromhex(
        "FF 00 02 00 00 01 2C 01 04 A2 AC FE"
    )
    assert make_frame(Mode.ACK_CHASSIS, 0, 0, 0) == bytes.fromhex(
        "FF 00 11 00 00 00 00 00 00 05 4E FE"
    )
    assert make_frame(Mode.ACK_ARM, 0, 0, 0) == bytes.fromhex(
        "FF 00 12 00 00 00 00 00 00 05 7D FE"
    )
    assert decode(bytearray(make_frame(Mode.ACK_GRIPPER))).mode == 0x0013
    assert make_frame(Mode.BUTTON_START, 0, 0, 0) == bytes.fromhex(
        "FF 00 20 00 00 00 00 00 00 C6 6E FE"
    )


def test_frame_round_trip():
    raw = make_frame(Mode.MOVE_V, 190, 190, -90)
    assert len(raw) == FRAME_LENGTH
    buffer = bytearray(raw)
    decoded = decode(buffer)
    assert (decoded.mode, decoded.x, decoded.y, decoded.z) == (
        Mode.MOVE_V,
        190,
        190,
        -90,
    )
    assert buffer == bytearray()


def test_gripper_fields_are_xyz():
    decoded = decode(bytearray(make_frame(Mode.GRIPPER, -100, 0, 0)))
    assert (decoded.mode, decoded.x, decoded.y, decoded.z) == (
        Mode.GRIPPER,
        -100,
        0,
        0,
    )


def test_decoder_skips_bad_prefix_and_bad_frame():
    good = make_frame(Mode.MOVE_A, -130, 130, 220)
    bad = bytearray(good)
    bad[9] ^= 0xFF
    buffer = bytearray(b"noise") + bad + good
    decoded = decode(buffer)
    assert (decoded.mode, decoded.x, decoded.y, decoded.z) == (
        Mode.MOVE_A,
        -130,
        130,
        220,
    )


def v2_frame(message_type, seq, payload=b"", session=0x01020304):
    return protocol_v2.encode_frame(
        protocol_v2.Frame(message_type, seq, session, payload)
    )


def test_dual_decoder_separates_v1_and_v2_on_one_stream():
    v1_first = make_frame(Mode.MOVE_V, 190, 190, 0)
    v2 = v2_frame(MessageType.RESULT, 0x21, protocol_v2.result_payload(0x11, 0, 2))
    v1_second = make_frame(Mode.ACK_CHASSIS)
    decoder = DualDecoder()
    v1_frames, v2_frames = decoder.feed(
        b"noise" + v1_first + v2 + v1_second
    )
    assert [item.mode for item in v1_frames] == [
        Mode.MOVE_V,
        Mode.ACK_CHASSIS,
    ]
    assert [frame.seq for frame in v2_frames] == [0x21]


def test_dual_decoder_payloads_do_not_cross_protocol():
    # V1载荷里包含A5 5A（X=-23206=0xA55A补码），V2载荷里包含FF FE。
    v1 = make_frame(Mode.MOVE_V, -23206, 0, 0)
    assert b"\xA5\x5A" in v1
    v2 = v2_frame(MessageType.SENSOR_SAMPLE, 5, b"\xFF\xFE\xFF\x00")
    decoder = DualDecoder()
    v1_frames, v2_frames = decoder.feed(v1 + v2)
    assert [item.x for item in v1_frames] == [-23206]
    assert [frame.payload for frame in v2_frames] == [b"\xFF\xFE\xFF\x00"]


def test_dual_decoder_handles_fragmented_v2_frame():
    v2 = v2_frame(MessageType.SCAN_REQ, 9, protocol_v2.scan_request_payload(
        1, 2, 0, 2, 3, 1800, 5
    ))
    decoder = DualDecoder()
    assert decoder.feed(v2[:7]) == ([], [])
    v1_frames, v2_frames = decoder.feed(v2[7:])
    assert v1_frames == []
    assert [frame.seq for frame in v2_frames] == [9]


def test_dual_decoder_bad_crc_resyncs_to_next_frames():
    bad_v2 = bytearray(v2_frame(MessageType.RESULT, 3))
    bad_v2[-1] ^= 0xFF
    good_v2 = v2_frame(MessageType.RESULT, 4)
    good_v1 = make_frame(Mode.ACK_ARM)
    decoder = DualDecoder()
    v1_frames, v2_frames = decoder.feed(bytes(bad_v2) + good_v2 + good_v1)
    assert [item.mode for item in v1_frames] == [Mode.ACK_ARM]
    assert [frame.seq for frame in v2_frames] == [4]


class FakeSerial:
    """模拟下位机：对SCAN_REQ按协议回SENSOR_SAMPLE流和RESULT。"""

    def __init__(self):
        self.tx = []
        self.rx = bytearray()
        self.lock = threading.Lock()
        self.is_open = True

    def write(self, data):
        data = bytes(data)
        self.tx.append(data)
        if data[:4] == b"\xA5\x5A\x02\x01":
            self._answer_hello(data)
        elif data[:4] == b"\xA5\x5A\x02\x11":
            self._answer_scan(data)
        return len(data)

    def _answer_hello(self, request):
        seq = struct.unpack_from(">H", request, 4)[0]
        session = struct.unpack_from(">I", request, 6)[0]
        reply = v2_frame(
            MessageType.HELLO_ACK,
            seq,
            protocol_v2.hello_payload(protocol_v2.Capability.ULTRASONIC_SCAN),
            session,
        )
        with self.lock:
            self.rx.extend(reply)

    def _answer_scan(self, request):
        seq = struct.unpack_from(">H", request, 4)[0]
        session = struct.unpack_from(">I", request, 6)[0]
        reply = b""
        for index, distance in enumerate((430, 438)):
            reply += v2_frame(
                MessageType.SENSOR_SAMPLE,
                seq,
                struct.pack(
                    ">BBBBHII", 2, index, 0, 0, distance, 10 + index, 500 + index
                ),
                session,
            )
        reply += v2_frame(
            MessageType.RESULT,
            seq,
            protocol_v2.result_payload(0x11, 0, 2),
            session,
        )
        with self.lock:
            self.rx.extend(reply)

    def read(self, size):
        with self.lock:
            chunk = bytes(self.rx[:size])
            del self.rx[:size]
            return chunk

    def reset_input_buffer(self):
        with self.lock:
            self.rx.clear()

    def close(self):
        self.is_open = False


def test_link_scan_ultrasonic_exchange_over_fake_serial():
    serial = FakeSerial()
    link = Link(None, serial_instance=serial)
    try:
        samples, result = link.scan_ultrasonic(
            node=1, map_direction=2, expected_heading=0, channel=2,
            max_samples=3, timeout_ms=1800, map_revision=5,
        )
        assert [(s.distance_mm, s.status) for s in samples] == [(430, 0), (438, 0)]
        assert (result.operation, result.status, result.detail) == (0x11, 0, 2)
        request = serial.tx[0]
        assert request[:4] == b"\xA5\x5A\x02\x11"
    finally:
        link.close()


def test_link_v2_handshake_requires_scan_capability():
    serial = FakeSerial()
    link = Link(None, serial_instance=serial)
    try:
        hello = link.negotiate_v2(timeout=0.2)
        assert hello.feature_mask & protocol_v2.Capability.ULTRASONIC_SCAN
        assert serial.tx[0][:4] == b"\xA5\x5A\x02\x01"
    finally:
        link.close()


def test_link_v2_handshake_rejects_missing_scan_capability():
    class NoScanSerial(FakeSerial):
        def _answer_hello(self, request):
            seq = struct.unpack_from(">H", request, 4)[0]
            session = struct.unpack_from(">I", request, 6)[0]
            reply = v2_frame(
                MessageType.HELLO_ACK,
                seq,
                protocol_v2.hello_payload(0),
                session,
            )
            with self.lock:
                self.rx.extend(reply)

    link = Link(None, serial_instance=NoScanSerial())
    try:
        with pytest.raises(LinkError, match="缺少避障必需能力"):
            link.negotiate_v2(timeout=0.2)
    finally:
        link.close()


def test_link_v2_exchange_timeout_raises_link_error():
    class SilentSerial(FakeSerial):
        def _answer_scan(self, request):
            pass

    link = Link(None, serial_instance=SilentSerial())
    try:
        with pytest.raises(LinkError, match="超时"):
            link.scan_ultrasonic(
                node=1, map_direction=2, expected_heading=0, channel=2,
                max_samples=3, timeout_ms=100, map_revision=5,
            )
    finally:
        link.close()


def test_link_still_waits_v1_ack_alongside_v2(monkeypatch):
    serial = FakeSerial()
    link = Link(None, serial_instance=serial)

    def fake_ack():
        with serial.lock:
            serial.rx.extend(make_frame(Mode.ACK_CHASSIS))

    original_write = serial.write

    def write_with_ack(data):
        written = original_write(data)
        if bytes(data)[1:3] == b"\x00\x01":
            threading.Timer(0.01, fake_ack).start()
        return written

    serial.write = write_with_ack
    try:
        link.send_and_wait(
            lambda: link.move_v(850, 0, 0), Mode.ACK_CHASSIS, 5.0, "move"
        )
    finally:
        link.close()
