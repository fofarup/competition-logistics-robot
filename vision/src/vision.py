"""原料物料与数字圆环的目标选择、稳定检测和坐标换算。"""
import time
from dataclasses import dataclass

import cv2
import numpy as np

import config.settings as C
from src.ring_detector import RingCheck1Detector


@dataclass
class Target:
    kind: str
    class_id: int
    confidence: float
    box: tuple
    cx: float
    cy: float
    dx: float
    dy: float
    source: str = "bbox"
    ellipse: tuple = None


class VisionSystem:
    def __init__(self, backend, calibration=None, ring_detector=None):
        self.backend = backend
        self.calibration = calibration
        # 物料由 backend（YOLO TensorRT Engine）识别；圆环单独交给
        # ring_check1，避免把两套识别方法及其参数混在一起。
        self.ring_detector = ring_detector or RingCheck1Detector()

    def center_and_offset(self, raw_x, raw_y, frame_shape):
        """计算已去畸变画面中目标相对光心的像素误差。

        Camera 已经对整帧做过一次去畸变，不能在这里再次修正目标点；否则
        会造成双重校正并直接改变纠偏方向和距离。
        """
        height, width = frame_shape[:2]
        if self.calibration:
            cx, cy = float(raw_x), float(raw_y)
            center_x, center_y = self.calibration.principal_point(
                width, height, C.UNDISTORT_ALPHA
            )
        else:
            cx, cy = float(raw_x), float(raw_y)
            center_x, center_y = width / 2, height / 2
        return cx, cy, cx - center_x, cy - center_y

    @staticmethod
    def _bbox_center(box):
        return (box[0] + box[2]) / 2, (box[1] + box[3]) / 2

    @staticmethod
    def fit_top_center(frame, box, padding=0.10):
        """在检测框附近提取彩色/黑色圆盘剪影，失败时由调用方回退 bbox。"""
        x1, y1, x2, y2 = box
        width, height = x2 - x1, y2 - y1
        frame_height, frame_width = frame.shape[:2]
        left = max(int(x1 - width * padding), 0)
        top = max(int(y1 - height * padding), 0)
        right = min(int(x2 + width * padding), frame_width)
        bottom = min(int(y2 + height * padding), frame_height)
        roi = frame[top:bottom, left:right]
        if roi.size == 0:
            return None
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        body = cv2.inRange(hsv, (0, 60, 40), (180, 255, 255))
        body |= cv2.inRange(hsv, (0, 0, 0), (180, 255, 89))
        body = cv2.morphologyEx(body, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(body, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(contour)
        if area < 150:
            return None
        (cx, cy), radius = cv2.minEnclosingCircle(contour)
        if radius <= 0 or area < 0.5 * np.pi * radius * radius:
            return None
        return float(cx + left), float(cy + top)

    def _target_from_detection(self, detection, frame, refine=None, kind="material"):
        raw_center = self._bbox_center(detection.xyxy)
        source = "bbox"
        ellipse = None
        if refine == "material":
            refined = self.fit_top_center(frame, detection.xyxy)
            if refined is not None:
                raw_center = refined
                source = "disc"
        cx, cy, dx, dy = self.center_and_offset(*raw_center, frame.shape)
        return Target(
            kind,
            detection.cls_id,
            detection.conf,
            detection.xyxy,
            cx,
            cy,
            dx,
            dy,
            source,
            ellipse,
        )

    def select_bottom_material(self, frame):
        """原料区：只选择当前画面中心 Y 最大（最下方）的物料。"""
        detections = [
            item
            for item in self.backend.infer(frame, classes=list(C.MATERIAL_CLASSES))
            if item.conf >= C.DETECTION_CONFIDENCE
        ]
        if not detections:
            return None
        bottom = max(detections, key=lambda item: self._bbox_center(item.xyxy)[1])
        return self._target_from_detection(
            bottom, frame, refine="material", kind="material"
        )

    def select_color_material(self, frame, class_id):
        """原料转盘：选择指定颜色中画面最下方、最接近抓取位的一颗。"""
        if class_id not in C.MATERIAL_CLASSES:
            raise ValueError(f"无效物料类别: {class_id}")
        detections = [
            item
            for item in self.backend.infer(frame, classes=[class_id])
            if item.conf >= C.DETECTION_CONFIDENCE and item.cls_id == class_id
        ]
        if not detections:
            return None
        bottom = max(detections, key=lambda item: self._bbox_center(item.xyxy)[1])
        return self._target_from_detection(
            bottom, frame, refine="material", kind="raw_color_material"
        )

    def select_middle_material(self, frame):
        """第二轮精加工：三颗第一层物料按 X 排序，固定选择中间一颗。

        该观察位已确认只会看到第一层留在圆环上的三颗物料，车载盘不在
        相机视野内。为避免漏检或误检时选错码垛基准，这里要求有效检测数
        必须恰好为3；不满足时返回 None，由无限纠偏循环继续等待新画面。
        """
        detections = [
            item
            for item in self.backend.infer(frame, classes=list(C.MATERIAL_CLASSES))
            if item.conf >= C.DETECTION_CONFIDENCE
        ]
        if len(detections) != 3:
            return None
        middle = sorted(detections, key=lambda item: self._bbox_center(item.xyxy)[0])[1]
        return self._target_from_detection(
            middle, frame, refine="material", kind="stack_material"
        )

    def select_circle2(self, frame):
        """粗/精加工：用 ring_check1 找齐三个圆环，固定纠偏 circle2。"""
        rings = self.ring_detector.detect(frame)
        if set(rings) != {1, 2, 3}:
            return None
        center_1 = rings[1].center[0]
        center_2 = rings[2].center[0]
        center_3 = rings[3].center[0]
        # circle2 必须在 circle1 与 circle3 的 X 位置之间，否则视为误检。
        if not min(center_1, center_3) < center_2 < max(center_1, center_3):
            return None

        ring = rings[2]
        cx, cy, dx, dy = self.center_and_offset(
            ring.center[0], ring.center[1], frame.shape
        )
        major, minor, angle = ring.outer
        box = (
            ring.center[0] - major / 2,
            ring.center[1] - minor / 2,
            ring.center[0] + major / 2,
            ring.center[1] + minor / 2,
        )
        class_id = next(
            class_id
            for class_id, number in C.RING_CLASS_TO_NUMBER.items()
            if number == 2
        )
        return Target(
            kind="circle2",
            class_id=class_id,
            confidence=ring.confidence,
            box=box,
            cx=cx,
            cy=cy,
            dx=dx,
            dy=dy,
            source="ring_check1",
            ellipse=(ring.center, (major, minor), angle),
        )

    @staticmethod
    def material_to_body(target):
        if min(C.STAGE1_MATERIAL_PX_PER_MM_X, C.STAGE1_MATERIAL_PX_PER_MM_Y) <= 0:
            raise ValueError("STAGE1_MATERIAL_PX_PER_MM 必须大于 0")
        right = C.STAGE1_MATERIAL_IMAGE_X_SIGN * target.dx / C.STAGE1_MATERIAL_PX_PER_MM_X
        forward = C.STAGE1_MATERIAL_IMAGE_Y_SIGN * target.dy / C.STAGE1_MATERIAL_PX_PER_MM_Y
        return right, forward

    @staticmethod
    def material_to_arm(target):
        """把原料像素误差转换为机械臂 X/Y 增量，底盘保持不动。"""
        return VisionSystem.material_to_body(target)

    @staticmethod
    def ring_to_body(target):
        if C.RING_PX_PER_MM <= 0:
            raise ValueError("RING_PX_PER_MM 必须大于 0")
        right = C.RING_IMAGE_X_SIGN * target.dx / C.RING_PX_PER_MM
        forward = C.RING_IMAGE_Y_SIGN * target.dy / C.RING_PX_PER_MM
        return right, forward

    @staticmethod
    def stack_material_to_body(target):
        """第二轮精加工第一层物料中心：像素偏差转换为底盘纠偏毫米。"""
        if C.STAGE3_STACK_MATERIAL_PX_PER_MM <= 0:
            raise ValueError("STAGE3_STACK_MATERIAL_PX_PER_MM 必须大于 0")
        right = (
            C.STAGE3_STACK_MATERIAL_IMAGE_X_SIGN
            * target.dx
            / C.STAGE3_STACK_MATERIAL_PX_PER_MM
        )
        forward = (
            C.STAGE3_STACK_MATERIAL_IMAGE_Y_SIGN
            * target.dy
            / C.STAGE3_STACK_MATERIAL_PX_PER_MM
        )
        return right, forward

    @staticmethod
    def wait_for_stable(camera, selector, timeout, tolerance_px=None):
        tolerance_px = C.STABLE_TOLERANCE_PX if tolerance_px is None else tolerance_px
        deadline = time.monotonic() + timeout
        previous = None
        count = 0
        last_frame_id = None
        while time.monotonic() < deadline:
            frame_id, frame = camera.read_latest(
                timeout=0.2, after_id=last_frame_id, with_id=True
            )
            if frame is None:
                continue
            last_frame_id = frame_id
            target = selector(frame)
            if target is None:
                previous = None
                count = 0
                time.sleep(0.03)
                continue
            if previous is not None and (
                abs(target.cx - previous.cx) < tolerance_px
                and abs(target.cy - previous.cy) < tolerance_px
            ):
                count += 1
            else:
                count = 1
            previous = target
            if count >= C.STABLE_FRAMES:
                return target, frame
        return None, None

    @staticmethod
    def wait_for_stationary(camera, selector, timeout, duration=None):
        """要求目标在真正不同的新帧中连续静止指定时长。

        目标消失、换色或中心移动超过阈值都会立即清空计时。因此转盘在等待
        或纠偏间隙重新转动时，不会继续使用旧的稳定结果执行下探。
        """
        duration = (
            C.STAGE1_RAW_STATIONARY_SECONDS if duration is None else float(duration)
        )
        deadline = time.monotonic() + timeout
        anchor = None
        stable_since = None
        last_frame_id = None
        while time.monotonic() < deadline:
            frame_id, frame = camera.read_latest(
                timeout=0.2, after_id=last_frame_id, with_id=True
            )
            if frame is None:
                continue
            last_frame_id = frame_id
            target = selector(frame)
            now = time.monotonic()
            if target is None:
                anchor = None
                stable_since = None
                continue
            stationary = anchor is not None and (
                abs(target.cx - anchor.cx) <= C.STAGE1_RAW_STATIONARY_TOLERANCE_PX
                and abs(target.cy - anchor.cy) <= C.STAGE1_RAW_STATIONARY_TOLERANCE_PX
                and target.class_id == anchor.class_id
            )
            if not stationary:
                # 以本帧作为新的1秒观察锚点。这里不能只与上一帧比较，
                # 否则每帧缓慢移动一点的转盘会被累计误判为静止。
                anchor = target
                stable_since = now
            if stable_since is not None and now - stable_since >= duration:
                return target, frame
        return None, None
