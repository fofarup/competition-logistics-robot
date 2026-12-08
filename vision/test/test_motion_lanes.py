"""验证底盘组与机械臂/夹爪组的回执互不阻塞、同组严格串行。"""
from queue import Empty, Queue
import threading
import time

import config.settings as C
from src.motion import MotionController
from src.protocol import Link, Mode, decode, make_frame


class FakeSerial:
    def __init__(self):
        self.is_open = True
        self.incoming = Queue()
        self.writes = Queue()

    def read(self, _size):
        try:
            return self.incoming.get(timeout=0.01)
        except Empty:
            return b""

    def write(self, raw):
        self.writes.put(decode(bytearray(raw)))
        return len(raw)

    def ack(self, mode):
        self.incoming.put(make_frame(mode, 0, 0, 0))

    def arm_error(self, status, recovery=0, ready=1):
        self.incoming.put(make_frame(Mode.ERROR_ARM, status, recovery, ready))

    def close(self):
        self.is_open = False


def next_write(serial, timeout=0.5):
    return serial.writes.get(timeout=timeout)


def test_two_lanes_overlap_but_each_lane_waits_for_its_own_ack():
    serial = FakeSerial()
    link = Link("fake", serial_instance=serial)
    motion = MotionController(link)

    chassis = threading.Thread(
        target=lambda: motion.drive_path(((10, 0, 0), (20, 0, 0)), "底盘测试")
    )

    def manipulator_sequence():
        motion.arm((0, 300, 330), "机械臂测试")
        motion.gripper((-100, 0, 0), "夹爪测试")

    manipulator = threading.Thread(target=manipulator_sequence)
    try:
        chassis.start()
        manipulator.start()
        first = next_write(serial)
        second = next_write(serial)
        assert {first.mode, second.mode} == {Mode.MOVE_V, Mode.MOVE_A}

        # 机械臂完成后，同组夹爪可以继续；底盘尚未完成也不会阻挡它。
        serial.ack(Mode.ACK_ARM)
        gripper = next_write(serial)
        assert gripper.mode == Mode.GRIPPER
        assert chassis.is_alive()

        # 夹爪完成只结束机械臂组，不会冒充底盘0x0011回执。
        serial.ack(Mode.ACK_GRIPPER)
        manipulator.join(timeout=0.5)
        assert not manipulator.is_alive()
        assert serial.writes.empty()

        # 第一条底盘回执到达后，底盘组才能发送路线中的第二条命令。
        serial.ack(Mode.ACK_CHASSIS)
        second_drive = next_write(serial)
        assert (second_drive.mode, second_drive.x) == (Mode.MOVE_V, 20)
        serial.ack(Mode.ACK_CHASSIS)
        chassis.join(timeout=0.5)
        assert not chassis.is_alive()
    finally:
        # 测试断言失败时也解除可能仍在等待的线程，避免测试进程挂起。
        for mode in (Mode.ACK_ARM, Mode.ACK_GRIPPER, Mode.ACK_CHASSIS):
            serial.ack(mode)
        chassis.join(timeout=0.2)
        manipulator.join(timeout=0.2)
        link.close()


def test_arm_and_gripper_share_one_lane_even_from_different_threads():
    serial = FakeSerial()
    link = Link("fake", serial_instance=serial)
    motion = MotionController(link)
    arm = threading.Thread(target=lambda: motion.arm((0, 300, 330), "arm"))
    gripper = threading.Thread(
        target=lambda: motion.gripper((-100, 0, 0), "gripper")
    )
    try:
        arm.start()
        gripper.start()
        first = next_write(serial)
        time.sleep(0.05)
        assert serial.writes.empty()  # 第二个同组命令仍被组锁拦住。
        first_ack = (
            Mode.ACK_ARM if first.mode == Mode.MOVE_A else Mode.ACK_GRIPPER
        )
        serial.ack(first_ack)
        second = next_write(serial)
        assert {first.mode, second.mode} == {Mode.MOVE_A, Mode.GRIPPER}
        second_ack = (
            Mode.ACK_ARM if second.mode == Mode.MOVE_A else Mode.ACK_GRIPPER
        )
        serial.ack(second_ack)
        arm.join(timeout=0.5)
        gripper.join(timeout=0.5)
        assert not arm.is_alive() and not gripper.is_alive()
    finally:
        serial.ack(Mode.ACK_ARM)
        serial.ack(Mode.ACK_GRIPPER)
        arm.join(timeout=0.2)
        gripper.join(timeout=0.2)
        link.close()


def test_parallel_route_writes_chassis_before_starting_arm():
    serial = FakeSerial()
    link = Link("fake", serial_instance=serial)
    motion = MotionController(link)
    worker = threading.Thread(
        target=lambda: motion.run_parallel(
            lambda: motion.drive(100, 0, 0, "区域转移"),
            lambda: motion.arm((0, 300, 330), "行驶中收臂"),
            "底盘优先测试",
        )
    )
    try:
        worker.start()
        first = next_write(serial)
        second = next_write(serial)
        assert first.mode == Mode.MOVE_V
        assert second.mode == Mode.MOVE_A
        serial.ack(Mode.ACK_ARM)
        serial.ack(Mode.ACK_CHASSIS)
        worker.join(timeout=0.5)
        assert not worker.is_alive()
    finally:
        serial.ack(Mode.ACK_ARM)
        serial.ack(Mode.ACK_CHASSIS)
        worker.join(timeout=0.2)
        link.close()


def test_missing_ack_does_not_resend_or_stop_and_late_ack_completes():
    """提示间隔到达后仍只保留原命令，迟到回执可以正常解锁。"""
    serial = FakeSerial()
    link = Link("fake", serial_instance=serial)
    finished = threading.Event()

    def send_command():
        link.send_and_wait(
            lambda: link.move_a(0, 300, 290),
            Mode.ACK_ARM,
            0.03,
            "无限等待测试",
        )
        finished.set()

    worker = threading.Thread(target=send_command)
    try:
        worker.start()
        assert next_write(serial).mode == Mode.MOVE_A
        time.sleep(0.08)  # 已跨过至少两个提示间隔。
        assert worker.is_alive()
        assert serial.writes.empty()  # 不允许自动重发绝对/相对动作。
        serial.ack(Mode.ACK_ARM)
        worker.join(timeout=0.5)
        assert finished.is_set()
    finally:
        serial.ack(Mode.ACK_ARM)
        worker.join(timeout=0.2)
        link.close()


def test_retryable_arm_error_retries_same_absolute_command(monkeypatch):
    """10FF(19,*,1)不能继续死等旧命令，应短暂等待后安全重发。"""
    monkeypatch.setattr(C, "ARM_RETRY_INTERVAL_S", 0.0)
    serial = FakeSerial()
    link = Link("fake", serial_instance=serial)
    motion = MotionController(link)
    worker = threading.Thread(
        target=lambda: motion.arm((0, 370, 290), "颜色抓取观察位")
    )
    try:
        worker.start()
        first = next_write(serial)
        assert (first.mode, first.x, first.y, first.z) == (
            Mode.MOVE_A, 0, 370, 290
        )
        serial.arm_error(C.ARM_RETRYABLE_STATUS, ready=1)
        retry = next_write(serial)
        assert (retry.mode, retry.x, retry.y, retry.z) == (
            Mode.MOVE_A, 0, 370, 290
        )
        serial.ack(Mode.ACK_ARM)
        worker.join(timeout=0.5)
        assert not worker.is_alive()
    finally:
        serial.ack(Mode.ACK_ARM)
        worker.join(timeout=0.2)
        link.close()


def test_configured_ready_errors_finish_without_ack_or_resend():
    """10FF状态11/20且Z=1时结束等待，不再死等0012或重发。"""
    for status in C.ARM_IGNORED_STATUSES:
        serial = FakeSerial()
        link = Link("fake", serial_instance=serial)
        motion = MotionController(link)
        finished = threading.Event()

        def run_arm():
            motion.arm((110, 115, 340), "车载物料盘1正上方")
            finished.set()

        worker = threading.Thread(target=run_arm)
        try:
            worker.start()
            assert next_write(serial).mode == Mode.MOVE_A
            serial.arm_error(status, ready=1)
            worker.join(timeout=0.5)
            assert finished.is_set()
            assert serial.writes.empty()
        finally:
            serial.ack(Mode.ACK_ARM)
            worker.join(timeout=0.2)
            link.close()
