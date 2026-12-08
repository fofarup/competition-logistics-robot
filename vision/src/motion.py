"""底盘组与机械臂/夹爪组的双通道动作封装。"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import threading
import time

import config.settings as C
from src.protocol import CommandRejected, Mode


class MotionController:
    def __init__(self, link):
        self.link = link
        # 同组严格串行：底盘一把锁；机械臂与夹爪共用另一把锁。
        # 两把锁互不关联，因此两个组可由不同线程同时等待各自回执。
        self._chassis_lane = threading.RLock()
        self._manipulator_lane = threading.RLock()
        self._parallel_context = threading.local()

    @contextmanager
    def chassis_route(self, label):
        """整条底盘路线（固定路线或避障行驶）独占底盘组。

        路线中途不允许其它线程插入底盘命令；机械臂组不受影响，仍可
        并行执行收臂等动作。
        """
        print(f"== {label} ==")
        with self._chassis_lane:
            yield

    def drive(self, x, y, z, label=""):
        with self._chassis_lane:
            print(f"  -> move_v({x}, {y}, {z}) {label}")
            chassis_sent = getattr(
                self._parallel_context, "chassis_sent", None
            )

            def send():
                self.link.move_v(x, y, z)
                if chassis_sent is not None:
                    chassis_sent.set()
                    self._parallel_context.chassis_sent = None

            self.link.send_and_wait(
                send,
                Mode.ACK_CHASSIS,
                C.COMMAND_TIMEOUT_S,
                label or f"move_v({x},{y},{z})",
            )

    def arm(self, xyz, label=""):
        with self._manipulator_lane:
            x, y, z = xyz
            attempt = 0
            while True:
                attempt += 1
                suffix = "" if attempt == 1 else f"（重试{attempt - 1}）"
                print(f"  -> move_a({x}, {y}, {z}) {label}{suffix}")
                try:
                    self.link.send_and_wait(
                        lambda: self.link.move_a(x, y, z),
                        Mode.ACK_ARM,
                        C.COMMAND_TIMEOUT_S,
                        label or f"move_a({x},{y},{z})",
                        reject_modes=(Mode.ERROR_ARM,),
                    )
                    return
                except CommandRejected as exc:
                    frame = exc.frame
                    # 11=到位超时，20=调平超时。按实车运行要求，仅当
                    # 下位机仍允许后续动作(Z=1)时结束等待并继续流程。
                    if frame.x in C.ARM_IGNORED_STATUSES and frame.z == 1:
                        print(
                            f"  .. {label or '机械臂动作'}收到状态={frame.x}，"
                            "按配置忽略并继续后续流程"
                        )
                        return
                    # 19=ARM_CONTROL_LEVEL_NOT_READY。Z=1 表示下位机仍可
                    # 接收机械臂动作，这是短暂调平未稳定，不是动作完成。
                    # 等待后重发同一条绝对坐标命令；其他错误立即停止流程。
                    if frame.x != C.ARM_RETRYABLE_STATUS or frame.z != 1:
                        raise
                    print(
                        f"  .. {label or '机械臂动作'}暂未调平稳定"
                        f"(状态={frame.x})，{C.ARM_RETRY_INTERVAL_S:g}s后重试"
                    )
                    time.sleep(C.ARM_RETRY_INTERVAL_S)

    def gripper(self, xyz, label=""):
        with self._manipulator_lane:
            x, y, z = xyz
            print(f"  -> gripper({x}, {y}, {z}) {label}")
            self.link.send_and_wait(
                lambda: self.link.gripper(x, y, z),
                Mode.ACK_GRIPPER,
                C.COMMAND_TIMEOUT_S,
                label or f"gripper({x},{y},{z})",
            )

    def drive_path(self, path, label):
        # 整条路线占用底盘组，防止其它线程的底盘命令插入路线中间。
        with self.chassis_route(label):
            for index, (x, y, z) in enumerate(path, 1):
                self.drive(x, y, z, f"{label} {index}/{len(path)}")

    def run_parallel(self, chassis_action, manipulator_action, label="双组并行动作"):
        """底盘首帧写入后并行执行两组动作，等待二者都完成。

        底盘动作优先提交；确认第一条底盘命令已经写入串口后，才启动机械臂
        动作。每组内部仍由各自的锁和回执控制，区域抓取顺序不受影响。
        """
        print(f"== {label} ==")
        chassis_sent = threading.Event()

        def run_chassis():
            self._parallel_context.chassis_sent = chassis_sent
            try:
                return chassis_action()
            finally:
                self._parallel_context.chassis_sent = None

        with ThreadPoolExecutor(max_workers=2, thread_name_prefix="motion-lane") as pool:
            chassis_future = pool.submit(run_chassis)
            while not chassis_sent.wait(timeout=0.01):
                if chassis_future.done():
                    chassis_future.result()
                    raise RuntimeError("底盘优先并行动作没有发送底盘命令")
            manipulator_future = pool.submit(manipulator_action)
            chassis_future.result()
            manipulator_future.result()
