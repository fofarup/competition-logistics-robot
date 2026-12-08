"""STM32 12字节V1协议、V2避障扩展协议与单命令回执管理。

V1保持既有约定：底盘 move_v 车体相对坐标，+X 向右、-X 向左、+Y 向前、
-Y 向后，Z 为旋转角度。V2帧（A5 5A开头）承载动态避障的扫描请求、
超声波样本和状态回传，帧定义见 src/protocol_v2.py 与 docs/serial_protocol.md。
两种帧共用同一条串口，由 DualDecoder 按帧头分派，互不串扰。
"""
from collections import defaultdict, deque
import random
import struct
import threading
import time

from src import protocol_v2
from src.protocol_v2 import MessageType

FRAME_LENGTH = 12
_PAYLOAD_FORMAT = ">Hhhh"
V2_HEADER_SIZE = protocol_v2.HEADER_SIZE
V2_MAGIC = protocol_v2.MAGIC


class Mode:
    MOVE_V = 0x0001
    MOVE_A = 0x0002
    GRIPPER = 0x0003
    # 斜向相对移动：X/Y轴整体相对发令时车身向右偏45°，到位同样回0x0011。
    MOVE_DIAG = 0x0004
    ACK_CHASSIS = 0x0011
    ACK_ARM = 0x0012
    # 实车下位机扩展：夹爪完成返回0x0013。附件协议图没有列出该值，
    # 但运行时必须以已确认的实车固件定义为准，不能复用机械臂0x0012。
    ACK_GRIPPER = 0x0013
    BUTTON_START = 0x0020
    ERROR_ARM = 0x10FF


class LinkError(RuntimeError):
    """串口接收线程或物理链路异常。"""


class CommandRejected(LinkError):
    """下位机已明确拒绝一条命令，而不是完成回执丢失。"""

    def __init__(self, frame, label=""):
        self.frame = frame
        prefix = f"{label}: " if label else ""
        super().__init__(
            f"{prefix}收到错误帧0x{frame.mode:04X}，"
            f"状态={frame.x}，恢复={frame.y}，就绪={frame.z}"
        )


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def make_frame(mode: int, x=0, y=0, z=0) -> bytes:
    values = (int(mode), round(x), round(y), round(z))
    if any(not -32768 <= value <= 32767 for value in values[1:]):
        raise ValueError(f"协议字段超出 i16 范围: {values[1:]}")
    head = b"\xFF" + struct.pack(_PAYLOAD_FORMAT, *values)
    return head + struct.pack(">H", crc16(head)) + b"\xFE"


class Frame:
    def __init__(self, raw: bytes):
        self.mode, self.x, self.y, self.z = struct.unpack(
            _PAYLOAD_FORMAT, raw[1:9]
        )

    def __repr__(self):
        return f"Frame(0x{self.mode:04X}, {self.x}, {self.y}, {self.z})"


def decode(buffer: bytearray):
    """从可变缓冲区剥出一帧V1；数据不足或暂时没有合法帧时返回 None。"""
    while True:
        start = buffer.find(b"\xFF")
        if start < 0:
            buffer.clear()
            return None
        if start:
            del buffer[:start]
        if len(buffer) < FRAME_LENGTH:
            return None
        raw = bytes(buffer[:FRAME_LENGTH])
        valid_tail = raw[-1] == 0xFE
        valid_crc = struct.unpack_from(">H", raw, 9)[0] == crc16(raw[:9])
        if valid_tail and valid_crc:
            del buffer[:FRAME_LENGTH]
            return Frame(raw)
        del buffer[0]


_NEED_MORE = object()


class DualDecoder:
    """同一条串口上同时剥离V1(FF开头)与V2(A5 5A开头)两种帧。

    每次取缓冲区里最早出现的帧头分派：V2按整帧解析并校验，V1按12字节
    解析并校验；校验失败只丢弃帧头后继续重新同步。因此V2载荷里的FF、
    V1载荷里的A5 5A都不会被误当成另一种帧的开头。
    """

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        v1_frames = []
        v2_frames = []
        self.buffer.extend(data)
        while True:
            v2_at = self.buffer.find(V2_MAGIC)
            v1_at = self.buffer.find(b"\xFF")
            if v2_at < 0 and v1_at < 0:
                # 只保留可能构成半个帧头的末尾字节，其余视为噪声丢弃。
                tail = self.buffer[-1:]
                keep = tail if tail in (b"\xA5", b"\xFF") else b""
                del self.buffer[:]
                if keep:
                    self.buffer.extend(keep)
                break
            use_v2 = v1_at < 0 or (0 <= v2_at < v1_at)
            start = v2_at if use_v2 else v1_at
            outcome = (
                self._extract_v2(start) if use_v2 else self._extract_v1(start)
            )
            if outcome is _NEED_MORE:
                break
            if outcome is not None:
                (v2_frames if use_v2 else v1_frames).append(outcome)
        return v1_frames, v2_frames

    def _extract_v1(self, start):
        if len(self.buffer) < start + FRAME_LENGTH:
            return _NEED_MORE
        del self.buffer[:start]
        raw = bytes(self.buffer[:FRAME_LENGTH])
        valid_tail = raw[-1] == 0xFE
        valid_crc = struct.unpack_from(">H", raw, 9)[0] == crc16(raw[:9])
        if valid_tail and valid_crc:
            del self.buffer[:FRAME_LENGTH]
            return Frame(raw)
        del self.buffer[:1]
        return None

    def _extract_v2(self, start):
        if len(self.buffer) < start + V2_HEADER_SIZE:
            return _NEED_MORE
        header = struct.unpack_from(
            protocol_v2.HEADER_FORMAT, self.buffer, start
        )
        _, version, message_type, seq, session_id, payload_len = header
        if version != protocol_v2.VERSION or payload_len > protocol_v2.MAX_PAYLOAD:
            del self.buffer[start : start + 2]
            return None
        total = V2_HEADER_SIZE + payload_len + 2
        if len(self.buffer) < start + total:
            return _NEED_MORE
        raw = bytes(self.buffer[start : start + total])
        received_crc = struct.unpack_from(">H", raw, total - 2)[0]
        if received_crc != protocol_v2.crc16(raw[:-2]):
            del self.buffer[start : start + 2]
            return None
        del self.buffer[: start + total]
        return protocol_v2.Frame(
            message_type=message_type,
            seq=seq,
            session_id=session_id,
            payload=raw[V2_HEADER_SIZE : total - 2],
        )


class Link:
    """真实串口链路：单接收线程统一分发不同动作组的完成回执。

    底盘与机械臂组可能同时各有一条未完成命令，因此不能让两个调用线程
    直接竞争读取串口。本类只启动一个接收线程，按 mode 维护回执计数并用
    Condition 唤醒对应等待者；串口写入仍用独立锁保证12字节帧不会交叉。
    """

    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        serial_instance=None,
        trace=False,
    ):
        if serial_instance is None:
            import serial
            serial_instance = serial.Serial(port, baudrate, timeout=0.05)
        self.ser = serial_instance
        self.trace = bool(trace)
        # 清掉上次进程退出后可能残留在驱动缓冲区中的旧回执。协议没有命令
        # 序号，若保留旧0x0011/0x0012/0x0013，可能被误认为新命令完成。
        reset_input = getattr(self.ser, "reset_input_buffer", None)
        if reset_input is not None:
            reset_input()
        self._rx = DualDecoder()
        # poll() 只供诊断使用；限制缓存长度，避免正常比赛从不调用 poll()
        # 时，长时间运行把所有历史回执一直留在内存中。
        self._frames = deque(maxlen=256)
        self._v2_frames = deque(maxlen=256)
        self._v2_seq = random.randrange(0x10000)
        # 会话号每次进程启动随机生成；下位机所有回包都必须回显该值，
        # 上位机据此丢弃其他来源（如调试器）发出的V2帧。
        self.v2_session_id = random.randrange(1, 0x100000000)
        self._counts = defaultdict(int)
        self._latest = {}
        self._condition = threading.Condition()
        self._write_lock = threading.Lock()
        self._stop = threading.Event()
        self._reader_error = None
        self._reader = threading.Thread(
            target=self._reader_loop,
            name="new-gc-serial-reader",
            daemon=True,
        )
        self._reader.start()

    def _reader_loop(self):
        while not self._stop.is_set():
            try:
                data = self.ser.read(256)
            except Exception as exc:
                # pyserial 在不同版本/平台可能抛 SerialException、OSError
                # 或其包装异常。接收线程一旦退出，必须唤醒全部回执等待者，
                # 让状态机安全停止，不能让动作线程一直等到超时。
                if not self._stop.is_set():
                    with self._condition:
                        self._reader_error = exc
                        self._condition.notify_all()
                return
            if not data:
                continue
            if self.trace:
                print(f"  [串口RX原始] {data.hex(' ').upper()}", flush=True)
            with self._condition:
                v1_frames, v2_frames = self._rx.feed(data)
                for item in v1_frames:
                    self._frames.append(item)
                    self._counts[item.mode] += 1
                    self._latest[item.mode] = item
                    if self.trace:
                        print(
                            f"  [串口RX有效] mode=0x{item.mode:04X} "
                            f"xyz=({item.x},{item.y},{item.z})",
                            flush=True,
                        )
                for frame in v2_frames:
                    self._v2_frames.append(frame)
                    if self.trace:
                        print(
                            f"  [串口RX-V2] type=0x{int(frame.message_type):02X} "
                            f"seq={frame.seq} len={len(frame.payload)} "
                            f"{frame.payload.hex(' ').upper()}",
                            flush=True,
                        )
                self._condition.notify_all()

    def _write(self, raw):
        with self._write_lock:
            if self._reader_error is not None:
                raise LinkError(f"串口接收线程异常: {self._reader_error}")
            written = self.ser.write(raw)
            if written is not None and written != len(raw):
                raise LinkError(
                    f"串口只写入 {written}/{len(raw)} 字节，命令帧不完整"
                )
            if self.trace:
                print(f"  [串口TX完成] {raw.hex(' ').upper()}", flush=True)

    def move_v(self, x, y, z=0):
        self._write(make_frame(Mode.MOVE_V, x, y, z))

    def move_diag(self, x, y, z=0):
        """斜向相对移动(0x0004)：X/Y轴相对发令时车身向右偏45°。"""
        self._write(make_frame(Mode.MOVE_DIAG, x, y, z))

    def move_a(self, x, y, z=0):
        self._write(make_frame(Mode.MOVE_A, x, y, z))

    def gripper(self, x, y=0, z=0):
        """夹爪按电控定义直接发送 X/Y/Z，不把 Y 解释为执行时间。"""
        self._write(make_frame(Mode.GRIPPER, x, y, z))

    def poll(self):
        """兼容只读诊断：取走接收线程已经解析好的帧，不直接读取串口。"""
        with self._condition:
            frames = list(self._frames)
            self._frames.clear()
            return frames

    def flush(self):
        self.poll()

    def send_and_wait(
        self, send, ack_mode, timeout, label="", reject_modes=()
    ):
        """发送一次并无限等待指定回执；不同回执类型可被并行等待。

        timeout 现在表示“等待提示间隔”，不是失败超时。到达间隔后只打印
        提示并继续等待，绝不重发命令；串口接收线程真正异常时仍抛出
        LinkError，使状态机停止，防止失去通信后继续动作。
        """
        # 读取旧回执计数和真正写串口放在同一个 Condition 临界区内。
        # 接收线程也必须取得该锁才能登记回执，因此“发送前残留回执”不会
        # 恰好插入两者之间而被误认为本条命令的完成回执。
        reject_modes = tuple(int(mode) for mode in reject_modes)
        with self._condition:
            before = self._counts[ack_mode]
            rejected_before = {
                mode: self._counts[mode] for mode in reject_modes
            }
            send()
        report_interval = max(float(timeout), 0.1)
        report_at = time.monotonic() + report_interval
        with self._condition:
            while self._counts[ack_mode] <= before:
                if self._reader_error is not None:
                    raise LinkError(f"串口接收线程异常: {self._reader_error}")
                for mode, old_count in rejected_before.items():
                    if self._counts[mode] > old_count:
                        raise CommandRejected(self._latest[mode], label)
                remaining = report_at - time.monotonic()
                if remaining <= 0:
                    print(
                        f"  .. {label or hex(ack_mode)} 已等待"
                        f"{report_interval:g}s，未收到0x{ack_mode:04X}，继续等待"
                    )
                    report_at = time.monotonic() + report_interval
                    continue
                self._condition.wait(timeout=remaining)
            if self._counts[ack_mode] > before:
                return self._latest[ack_mode]

    def wait_for_start(self, poll_interval=0.05):
        del poll_interval  # Condition 由接收线程直接唤醒，不再轮询。
        with self._condition:
            while self._counts[Mode.BUTTON_START] == 0:
                if self._reader_error is not None:
                    raise LinkError(f"串口接收线程异常: {self._reader_error}")
                self._condition.wait()
            return self._latest[Mode.BUTTON_START]

    def poll_v2(self):
        """只读诊断：取走已缓存的V2帧（不含SENSOR_SAMPLE采集过程中的帧）。"""
        with self._condition:
            frames = list(self._v2_frames)
            self._v2_frames.clear()
            return frames

    def send_v2(self, message_type, payload=b""):
        """发送一帧V2并递增seq；必须持有self._condition时调用。"""
        seq = self._v2_seq
        self._v2_seq = (self._v2_seq + 1) % 0x10000
        raw = protocol_v2.encode_frame(
            protocol_v2.Frame(message_type, seq, self.v2_session_id, payload)
        )
        self._write(raw)
        return seq

    def v2_exchange(
        self,
        message_type,
        payload,
        final_type,
        collect_types=(),
        timeout=5.0,
        label="",
    ):
        """发送V2请求并等待同seq的final_type帧，途中收集collect_types帧。

        下位机对同一条请求的所有回包都回显seq和session_id；其他seq的
        异步帧只在缓存里标记跳过，不影响本次交换。超时抛LinkError，让
        状态机停止，绝不带着未知路况继续盲走。
        """
        seen = set()
        collect_set = {int(item) for item in collect_types}
        collected = []
        deadline = time.monotonic() + float(timeout)
        with self._condition:
            seq = self.send_v2(message_type, payload)
            while True:
                final = None
                for frame in self._v2_frames:
                    if id(frame) in seen:
                        continue
                    seen.add(id(frame))
                    if (
                        frame.seq != seq
                        or frame.session_id != self.v2_session_id
                    ):
                        continue
                    if int(frame.message_type) == int(final_type):
                        final = frame
                    elif int(frame.message_type) in collect_set:
                        collected.append(frame)
                if final is not None:
                    return collected, final
                if self._reader_error is not None:
                    raise LinkError(f"串口接收线程异常: {self._reader_error}")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise LinkError(
                        f"V2 {label or hex(int(message_type))} 等待"
                        f"0x{int(final_type):02X}超时{float(timeout):g}s"
                    )
                self._condition.wait(timeout=remaining)

    def scan_ultrasonic(
        self,
        node,
        map_direction,
        expected_heading,
        channel,
        max_samples,
        timeout_ms,
        map_revision,
    ):
        """请求下位机采集一路超声波样本，返回(样本列表, RESULT载荷)。

        RESULT超时按"下位机测量超时+2秒裕量"计算；下位机RESULT非DONE时
        样本可能不足，由调用方按不安全分类处理。
        """
        payload = protocol_v2.scan_request_payload(
            node,
            map_direction,
            expected_heading,
            channel,
            max_samples,
            timeout_ms,
            map_revision,
        )
        frames, final = self.v2_exchange(
            MessageType.SCAN_REQ,
            payload,
            MessageType.RESULT,
            collect_types=(MessageType.SENSOR_SAMPLE,),
            timeout=2.0 + float(timeout_ms) / 1000.0,
            label=f"扫描node={int(node)}dir={int(map_direction)}ch={int(channel)}",
        )
        samples = [
            protocol_v2.unpack_sensor_sample(frame.payload) for frame in frames
        ]
        return samples, protocol_v2.unpack_result(final.payload)

    def negotiate_v2(
        self,
        required_features=protocol_v2.Capability.ULTRASONIC_SCAN,
        timeout=2.0,
    ):
        """在任何避障运动前确认下位机协议版本和能力。

        下位机必须用同一 seq/session 返回 HELLO_ACK。版本不一致、载荷
        损坏、缺少必需能力或超时都抛出 LinkError；调用方不得静默退回
        固定路线，否则赛场存在障碍时会把通信问题误当成道路畅通。
        """
        _collected, reply = self.v2_exchange(
            MessageType.HELLO,
            protocol_v2.hello_payload(),
            MessageType.HELLO_ACK,
            timeout=timeout,
            label="HELLO能力协商",
        )
        try:
            hello = protocol_v2.unpack_hello(reply.payload)
        except (ValueError, struct.error) as exc:
            raise LinkError(f"下位机HELLO_ACK载荷无效: {exc}") from exc
        if hello.protocol_version != protocol_v2.VERSION:
            raise LinkError(
                "上下位机V2版本不一致: "
                f"上位机={protocol_v2.VERSION}，下位机={hello.protocol_version}"
            )
        required = int(required_features)
        missing = required & ~hello.feature_mask
        if missing:
            raise LinkError(
                f"下位机缺少避障必需能力位0x{missing:08X}，禁止开始运动"
            )
        return hello

    def close(self):
        self._stop.set()
        with self._condition:
            if self._reader_error is None:
                self._reader_error = LinkError("串口链路已关闭")
            self._condition.notify_all()
        if self.ser and getattr(self.ser, "is_open", True):
            self.ser.close()
        if self._reader is not threading.current_thread():
            self._reader.join(timeout=1.0)
