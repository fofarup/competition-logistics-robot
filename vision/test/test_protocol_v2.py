from src.protocol_v2 import (
    FaultSource,
    Frame,
    Capability,
    MessageType,
    ResultStatus,
    StreamDecoder,
    ack_payload,
    encode_frame,
    fault_payload,
    hello_payload,
    move_rel_payload,
    result_payload,
    scan_request_payload,
    status_payload,
    unpack_ack,
    unpack_fault,
    unpack_result,
    unpack_sensor_sample,
    unpack_status,
    unpack_hello,
)


SESSION = 0x01020304


def test_hello_vector_matches_protocol_document():
    raw = encode_frame(Frame(MessageType.HELLO, 1, SESSION, hello_payload()))
    assert raw.hex(" ").upper() == (
        "A5 5A 02 01 00 01 01 02 03 04 00 06 "
        "02 02 00 00 00 3F DE 71"
    )
    hello = unpack_hello(hello_payload(Capability.ULTRASONIC_SCAN))
    assert hello.protocol_version == 2
    assert hello.capability_version == 2
    assert hello.feature_mask == Capability.ULTRASONIC_SCAN


def test_move_vector_matches_protocol_document():
    payload = move_rel_payload(850, 0, 9000, 0, 8, 5, 1)
    raw = encode_frame(Frame(MessageType.MOVE_REL, 0x2B, SESSION, payload))
    assert raw.hex(" ").upper().endswith(
        "00 00 03 52 00 00 00 00 23 28 00 08 05 01 70 46"
    )


def test_scan_request_vector_matches_protocol_document():
    payload = scan_request_payload(1, 2, 0, 2, 3, 1800, 5)
    raw = encode_frame(Frame(MessageType.SCAN_REQ, 0x20, SESSION, payload))
    assert raw.hex(" ").upper() == (
        "A5 5A 02 11 00 20 01 02 03 04 00 0B "
        "01 02 00 02 03 07 08 00 00 00 05 B2 AB"
    )


def test_stream_decoder_handles_noise_fragmentation_and_sticky_frames():
    first = encode_frame(Frame(MessageType.STATUS_REQ, 3, SESSION))
    second = encode_frame(Frame(MessageType.SCAN_CANCEL, 4, SESSION, b"\x00\x20"))
    decoder = StreamDecoder()
    assert decoder.feed(b"noise" + first[:7]) == []
    frames = decoder.feed(first[7:] + second)
    assert [frame.seq for frame in frames] == [3, 4]


def test_stream_decoder_skips_bad_crc_and_recovers_next_frame():
    bad = bytearray(encode_frame(Frame(MessageType.STATUS_REQ, 3, SESSION)))
    bad[-1] ^= 0xFF
    good = encode_frame(Frame(MessageType.STATUS_REQ, 4, SESSION))
    frames = StreamDecoder().feed(bad + good)
    assert [frame.seq for frame in frames] == [4]


def test_result_vector_matches_protocol_document():
    raw = encode_frame(
        Frame(MessageType.RESULT, 0x21, SESSION, result_payload(0x11, 0, 2))
    )
    assert raw.hex(" ").upper() == (
        "A5 5A 02 82 00 21 01 02 03 04 00 06 "
        "11 00 00 00 00 02 6D 77"
    )


def test_ack_and_status_and_fault_round_trip():
    assert unpack_ack(ack_payload(0x13, 3)) == (0x13, 3)
    status = unpack_status(status_payload(2, 0x09, 0, 0, 123456))
    assert (
        status.state,
        status.busy_bits,
        status.scan_channel,
        status.fault_code,
        status.uptime_ms,
    ) == (2, 0x09, 0, 0, 123456)
    fault = unpack_fault(fault_payload(3, 5, 77))
    assert (fault.source, fault.code, fault.info) == (
        FaultSource.ULTRASONIC,
        5,
        77,
    )
    result = unpack_result(result_payload(0x11, ResultStatus.TIMEOUT, 1))
    assert (result.operation, result.status, result.detail) == (
        0x11,
        ResultStatus.TIMEOUT,
        1,
    )


def test_sensor_sample_payload_round_trip():
    payload = bytes.fromhex("00 00 00 00 01 F4 00 00 00 07 00 00 00 64")
    item = unpack_sensor_sample(payload)
    assert (item.channel, item.status, item.distance_mm) == (0, 0, 500)
    assert (item.sensor_sequence, item.timestamp_ms) == (7, 100)
