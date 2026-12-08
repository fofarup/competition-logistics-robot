"""相机后台采集，只向业务层提供最新一帧。

传入下置相机的 Calibration 后，采集线程会在发布帧前完成整帧去畸变；
侧边扫码相机不传 Calibration，保持原始画面，避免误用下置相机内参。
"""
import threading
import time
from pathlib import Path

import cv2

from src.calibration import FrameUndistorter


def normalize_device(value):
    if isinstance(value, int) and not isinstance(value, bool):
        if value < 0:
            raise ValueError("相机编号必须大于或等于 0")
        return value
    text = str(value).strip()
    if text.isdigit():
        return int(text)
    path = Path(text).expanduser()
    if not path.is_absolute():
        raise ValueError("相机必须是数字编号或 /dev 下的绝对路径")
    if not path.exists():
        raise FileNotFoundError(f"相机设备不存在: {path}")
    return str(path)


class Camera:
    def __init__(
        self, device, width=1280, height=720, calibration=None, undistort_alpha=None
    ):
        self.device = normalize_device(device)
        self.width = width
        self.height = height
        self.cap = None
        self._frame = None
        self._frame_id = 0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self.calibration = calibration
        self.undistort_alpha = (
            None if undistort_alpha is None else float(undistort_alpha)
        )
        self._undistorter = None
        self._capture_error = None

    def open(self):
        self.cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = None
            raise RuntimeError(f"相机打不开或已被占用: {self.device}")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        with self._lock:
            self._frame = None
            self._frame_id = 0
        self._stop.clear()
        self._capture_error = None
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

    def _capture_loop(self):
        while not self._stop.is_set():
            ok, frame = self.cap.read()
            if ok:
                try:
                    frame = self._prepare_frame(frame)
                except Exception as exc:  # 后台线程异常必须反馈给主状态机
                    self._capture_error = exc
                    self._stop.set()
                    return
                with self._lock:
                    self._frame = frame
                    self._frame_id += 1

    def _prepare_frame(self, frame):
        """在发布下置相机帧前做一次整帧去畸变。

        独立成方法既便于测试，也确保业务层、网页和识别代码无法绕过
        处理步骤。未传 calibration 的侧边扫码相机直接返回原始帧。
        """
        if self.calibration is None:
            return frame
        height, width = frame.shape[:2]
        if (
            self._undistorter is None
            or self._undistorter.width != width
            or self._undistorter.height != height
        ):
            self._undistorter = FrameUndistorter(
                self.calibration,
                width,
                height,
                self.undistort_alpha,
            )
        return self._undistorter.apply(frame)

    def read_latest(self, timeout=2.0, after_id=None, with_id=False):
        """读取最新帧。

        after_id 不为 None 时，只返回编号严格大于 after_id 的新帧，避免稳定帧
        判断重复消费同一张缓存画面。with_id=True 返回 (frame_id, frame)。
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._capture_error is not None:
                raise RuntimeError(
                    f"相机画面处理失败: {self._capture_error}"
                ) from self._capture_error
            with self._lock:
                is_new = after_id is None or self._frame_id > after_id
                if self._frame is not None and is_new:
                    frame_id = self._frame_id
                    frame = self._frame.copy()
                    return (frame_id, frame) if with_id else frame
            time.sleep(0.01)
        return (None, None) if with_id else None

    def wait_ready(self, timeout=3.0, min_new_frames=3):
        """等待连续新画面，确保曝光和采集线程已稳定。"""
        min_new_frames = int(min_new_frames)
        if min_new_frames < 1:
            raise ValueError("相机预热帧数必须大于0")
        deadline = time.monotonic() + float(timeout)
        last_frame_id = None
        frames_seen = 0
        while frames_seen < min_new_frames:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError(
                    f"相机预热超时，连续新画面仅收到"
                    f"{frames_seen}/{min_new_frames}张: {self.device}"
                )
            frame_id, frame = self.read_latest(
                timeout=min(0.25, remaining),
                after_id=last_frame_id,
                with_id=True,
            )
            if frame is None:
                continue
            last_frame_id = frame_id
            frames_seen += 1
        return last_frame_id

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.cap:
            self.cap.release()
        self.cap = None
        with self._lock:
            self._frame = None
        self._undistorter = None
        self._capture_error = None
