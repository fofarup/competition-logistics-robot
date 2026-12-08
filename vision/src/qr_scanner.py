"""使用侧边相机读取比赛任务二维码。"""
import time

import cv2

import config.settings as C
from src.camera import Camera
from src.task import default_task_plan, parse_task_code


class QRScanner:
    """扫码失败不阻塞比赛流程，统一返回默认任务。"""

    def __init__(
        self,
        device=None,
        camera_factory=Camera,
        detector=None,
        on_camera_open=None,
        on_camera_close=None,
    ):
        self.device = device or C.SCAN_CAMERA_DEVICE
        self.camera_factory = camera_factory
        self.detector = detector or cv2.QRCodeDetector()
        # 仅用于把当前扫码相机交给非关键预览模块；回调失败不能影响扫码。
        self.on_camera_open = on_camera_open
        self.on_camera_close = on_camera_close
        self._camera = None
        self._opened_at = None

    @staticmethod
    def _notify(callback, camera, event):
        if callback is None:
            return
        try:
            callback(camera)
        except Exception as exc:
            print(f"!! {event}预览切换失败: {exc}，扫码继续")

    @staticmethod
    def _variants(frame):
        """生成少量互补画面，增强远距离、旋转和明暗不均二维码。"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        yield "原图", frame
        yield "灰度", gray
        yield "顺时针90度", cv2.rotate(gray, cv2.ROTATE_90_CLOCKWISE)
        yield "180度", cv2.rotate(gray, cv2.ROTATE_180)
        yield "逆时针90度", cv2.rotate(gray, cv2.ROTATE_90_COUNTERCLOCKWISE)
        # Otsu仅作为最后补充；原图优先，避免强二值化破坏清晰二维码。
        _threshold, binary = cv2.threshold(
            cv2.GaussianBlur(gray, (3, 3), 0),
            0,
            255,
            cv2.THRESH_BINARY + cv2.THRESH_OTSU,
        )
        yield "Otsu", binary

    def _decode_candidates(self, frame):
        """返回本帧所有不重复文本；单码失败时再尝试多码接口。"""
        seen = set()
        for variant_name, variant in self._variants(frame):
            try:
                text, _points, _straight = self.detector.detectAndDecode(variant)
            except cv2.error:
                text = ""
            if text:
                value = text.strip()
                if value not in seen:
                    seen.add(value)
                    yield value, variant_name

            multi = getattr(self.detector, "detectAndDecodeMulti", None)
            if multi is None:
                continue
            try:
                detected, texts, _points, _straight = multi(variant)
            except (cv2.error, ValueError):
                continue
            if not detected:
                continue
            for item in texts:
                value = item.strip() if item else ""
                if value and value not in seen:
                    seen.add(value)
                    yield value, f"{variant_name}/多码"

    def prepare(self):
        if self._camera is not None:
            return self._camera
        camera=self.camera_factory(self.device,C.CAMERA_WIDTH,C.CAMERA_HEIGHT)
        try:
            camera.open()
            camera.wait_ready(
                C.CAMERA_WARMUP_TIMEOUT_S,
                C.CAMERA_WARMUP_FRAMES,
            )
        except BaseException:
            camera.close()
            raise
        self._camera=camera
        self._opened_at=time.monotonic()
        self._notify(self.on_camera_open,camera,"扫码相机")
        print(
            f"侧边扫码相机已提前打开并预热"
            f"{C.CAMERA_WARMUP_FRAMES}帧: {self.device}"
        )
        return camera

    def close(self):
        camera=self._camera
        self._camera=None
        self._opened_at=None
        if camera is not None:
            self._notify(self.on_camera_close,camera,"下置相机")
            camera.close()

    def scan(self, timeout=None):
        timeout = C.QR_SCAN_TIMEOUT_S if timeout is None else float(timeout)
        camera = None
        camera_opened = False
        preview_started_at = None
        deadline = time.monotonic() + max(timeout, 0.0)
        last_frame_id = None
        frames_seen = 0
        last_report_at = time.monotonic()
        try:
            camera = self.prepare()
            camera_opened = True
            preview_started_at = self._opened_at if self.on_camera_open is not None else None
            while time.monotonic() < deadline:
                frame_id, frame = camera.read_latest(
                    timeout=0.25, after_id=last_frame_id, with_id=True
                )
                if frame is None:
                    continue
                last_frame_id = frame_id
                frames_seen += 1
                task = None
                for text, variant_name in self._decode_candidates(frame):
                    try:
                        task = parse_task_code(text)
                    except ValueError as exc:
                        print(
                            f"扫码得到无效内容 {text!r}（{variant_name}）："
                            f"{exc}，继续扫描"
                        )
                        continue
                    print(f"二维码解码方式: {variant_name}")
                    break
                if task is None:
                    now = time.monotonic()
                    if now - last_report_at >= 5.0:
                        print(
                            f"  .. 已检查{frames_seen}张侧边相机新画面，"
                            "尚未解码出有效四组任务码"
                        )
                        last_report_at = now
                    continue
                if preview_started_at is not None:
                    remaining = (
                        C.QR_PREVIEW_MIN_VISIBLE_S
                        - (time.monotonic() - preview_started_at)
                    )
                    if remaining > 0:
                        print(
                            f"二维码已识别，侧边相机继续实时显示"
                            f" {remaining:.1f}s"
                        )
                        # Camera后台采集线程仍在工作，网页看到的是实时画面。
                        time.sleep(remaining)
                print(f"✓ 扫码成功: {task.code}")
                return task
        except (OSError, RuntimeError, ValueError, cv2.error) as exc:
            print(f"!! 扫码相机不可用: {exc}")
        finally:
            self.close()

        task = default_task_plan()
        print(f"!! 扫码超时或不可用，使用默认任务: {task.code}")
        return task
