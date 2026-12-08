"""动态避障V2串口帧及常用载荷编解码，不接触真实串口。"""
from dataclasses import dataclass
from enum import IntEnum, IntFlag
import struct


MAGIC = b"\xA5\x5A"
VERSION = 2
MAX_PAYLOAD = 64
HEADER_FORMAT = ">2sBBHIH"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)


class MessageType(IntEnum):
    HELLO = 0x01
    HEARTBEAT = 0x02
    MOVE_REL = 0x10
    SCAN_REQ = 0x11
    SCAN_CANCEL = 0x12
    STOP = 0x13
    STATUS_REQ = 0x14
    ARM_MOVE = 0x20
    CLAW_SET = 0x21
    HELLO_ACK = 0x80
    ACK = 0x81
    RESULT = 0x82
    SENSOR_SAMPLE = 0x83
    STATUS = 0x84
    SCAN_RESULT = 0x85
    START_EVENT = 0x90
    FAULT_EVENT = 0x91


class Capability(IntFlag):
    """HELLO/HELLO_ACK 功能位；两端只声明实际已经实现的能力。"""

    ULTRASONIC_SCAN = 1 << 0
    MOVE_REL = 1 << 1
    ARM_MOVE = 1 << 2
    CLAW_SET = 1 << 3
    STATUS = 1 << 4
    FAULT_EVENT = 1 << 5


HOST_CAPABILITIES = (
    Capability.ULTRASONIC_SCAN
    | Capability.MOVE_REL
    | Capability.ARM_MOVE
    | Capability.CLAW_SET
    | Capability.STATUS
    | Capability.FAULT_EVENT
)


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


@dataclass(frozen=True)
class Frame:
    message_type: int
    seq: int
    session_id: int
    payload: bytes = b""


def encode_frame(frame):
    payload = bytes(frame.payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("V2载荷不能超过64字节")
    if not 0 <= int(frame.seq) <= 0xFFFF:
        raise ValueError("seq超出u16")
    if not 0 <= int(frame.session_id) <= 0xFFFFFFFF:
        raise ValueError("session_id超出u32")
    head = struct.pack(
        HEADER_FORMAT,
        MAGIC,
        VERSION,
        int(frame.message_type),
        int(frame.seq),
        int(frame.session_id),
        len(payload),
    )
    raw = head + payload
    return raw + struct.pack(">H", crc16(raw))


class StreamDecoder:
    """支持半帧、粘包、垃圾字节和CRC错误后重新同步。"""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while True:
            start = self.buffer.find(MAGIC)
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == MAGIC[:1] else b""
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < HEADER_SIZE:
                break
            magic, version, message_type, seq, session_id, payload_len = struct.unpack_from(
                HEADER_FORMAT, self.buffer
            )
            if magic != MAGIC or version != VERSION or payload_len > MAX_PAYLOAD:
                del self.buffer[0]
                continue
            total = HEADER_SIZE + payload_len + 2
            if len(self.buffer) < total:
                break
            raw = bytes(self.buffer[:total])
            received_crc = struct.unpack_from(">H", raw, total - 2)[0]
            if received_crc != crc16(raw[:-2]):
                del self.buffer[0]
                continue
            frames.append(
                Frame(
                    message_type=message_type,
                    seq=seq,
                    session_id=session_id,
                    payload=raw[HEADER_SIZE:-2],
                )
            )
            del self.buffer[:total]
        return frames


@dataclass(frozen=True)
class HelloPayload:
    protocol_version: int
    capability_version: int
    feature_mask: int


def hello_payload(
    feature_mask=HOST_CAPABILITIES,
    protocol_version=VERSION,
    capability_version=2,
):
    """编码 HELLO 或 HELLO_ACK 的 6 字节能力载荷。"""
    return struct.pack(
        ">BBI",
        int(protocol_version),
        int(capability_version),
        int(feature_mask),
    )


def unpack_hello(payload):
    """解析并校验 HELLO/HELLO_ACK 载荷长度。"""
    if len(payload) != 6:
        raise ValueError("HELLO载荷必须是6字节")
    return HelloPayload(*struct.unpack(">BBI", payload))


def move_rel_payload(dx_mm, dy_mm, dyaw_cdeg, profile_id, from_node, to_node, edge_count):
    return struct.pack(
        ">iihBBBB",
        dx_mm,
        dy_mm,
        dyaw_cdeg,
        profile_id,
        from_node,
        to_node,
        edge_count,
    )


def scan_request_payload(
    node,
    map_direction,
    expected_heading,
    channel,
    max_samples,
    timeout_ms,
    map_revision,
):
    return struct.pack(
        ">BBBBBHI",
        node,
        map_direction,
        expected_heading,
        channel,
        max_samples,
        timeout_ms,
        map_revision,
    )


@dataclass(frozen=True)
class SensorSamplePayload:
    channel: int
    sample_index: int
    status: int
    distance_mm: int
    sensor_sequence: int
    timestamp_ms: int


def unpack_sensor_sample(payload):
    if len(payload) != 14:
        raise ValueError("SENSOR_SAMPLE载荷必须是14字节")
    channel, index, status, _reserved, distance, sequence, timestamp = struct.unpack(
        ">BBBBHII", payload
    )
    return SensorSamplePayload(channel, index, status, distance, sequence, timestamp)


@dataclass(frozen=True)
class ScanResultPayload:
    map_revision: int
    node: int
    map_direction: int
    channel: int
    obstacle_class: int
    representative_distance_mm: int
    valid_count: int
    total_count: int


def unpack_scan_result(payload):
    if len(payload) != 12:
        raise ValueError("SCAN_RESULT载荷必须是12字节")
    return ScanResultPayload(*struct.unpack(">IBBBBHBB", payload))


class AckStatus(IntEnum):
    OK = 0
    ERROR = 1
    UNSUPPORTED = 2
    BUSY = 3


class ResultStatus(IntEnum):
    DONE = 0
    TIMEOUT = 1
    FAULT = 2
    CANCELLED = 3
    BAD_REQUEST = 4


class McuState(IntEnum):
    IDLE = 0
    MOVING = 1
    SCANNING = 2
    FAULT = 3


class FaultSource(IntEnum):
    CHASSIS = 0
    ARM = 1
    CLAW = 2
    ULTRASONIC = 3
    SYSTEM = 4


def ack_payload(acked_type, status=AckStatus.OK):
    """通用回执：回显被确认的消息类型及处理状态，共2字节。"""
    return struct.pack(">BB", int(acked_type), int(status))


def unpack_ack(payload):
    if len(payload) != 2:
        raise ValueError("ACK载荷必须是2字节")
    acked_type, status = struct.unpack(">BB", payload)
    return acked_type, AckStatus(status)


@dataclass(frozen=True)
class ResultPayload:
    operation: int
    status: int
    detail: int


def result_payload(operation, status, detail=0):
    """操作最终结果：operation=被报告的消息类型，detail对扫描为实采样本数。"""
    return struct.pack(">BBI", int(operation), int(status), int(detail))


def unpack_result(payload):
    if len(payload) != 6:
        raise ValueError("RESULT载荷必须是6字节")
    operation, status, detail = struct.unpack(">BBI", payload)
    return ResultPayload(operation, ResultStatus(status), detail)


@dataclass(frozen=True)
class StatusPayload:
    state: int
    busy_bits: int
    scan_channel: int
    fault_code: int
    uptime_ms: int


def status_payload(
    state,
    busy_bits=0,
    scan_channel=0xFF,
    fault_code=0,
    uptime_ms=0,
):
    """下位机状态：busy_bits位0底盘/1机械臂/2夹爪/3超声波；无扫描时通道0xFF。"""
    return struct.pack(
        ">BBBHI",
        int(state),
        int(busy_bits),
        int(scan_channel),
        int(fault_code),
        int(uptime_ms),
    )


def unpack_status(payload):
    if len(payload) != 9:
        raise ValueError("STATUS载荷必须是9字节")
    state, busy_bits, scan_channel, fault_code, uptime_ms = struct.unpack(
        ">BBBHI", payload
    )
    return StatusPayload(McuState(state), busy_bits, scan_channel, fault_code, uptime_ms)


def fault_payload(source, code, info=0):
    """异步故障事件：source见FaultSource，code为下位机故障码，info为附加信息。"""
    return struct.pack(">BBI", int(source), int(code), int(info))


@dataclass(frozen=True)
class FaultPayload:
    source: int
    code: int
    info: int


def unpack_fault(payload):
    if len(payload) != 6:
        raise ValueError("FAULT_EVENT载荷必须是6字节")
    source, code, info = struct.unpack(">BBI", payload)
    return FaultPayload(FaultSource(source), code, info)
