from collections import namedtuple

import cv2
import numpy as np

import config.settings as C
import src.vision as vision_module
from src.vision import VisionSystem
from src.ring_detector import RingDetection

Detection = namedtuple("Detection", "cls_id cls conf xyxy")


class FakeBackend:
    def __init__(self, detections):
        self.detections = detections

    def infer(self, _frame, classes=None):
        if classes is None:
            return list(self.detections)
        return [item for item in self.detections if item.cls_id in classes]


class FakeRingDetector:
    def __init__(self, rings):
        self.rings = rings

    def detect(self, _frame):
        return dict(self.rings)


def ring(number, center_x, center_y, confidence=0.9, size=(100, 70)):
    return RingDetection(
        number=number,
        center=(center_x, center_y),
        outer=(size[0], size[1], 0.0),
        confidence=confidence,
    )


FRAME = np.full((720, 1280, 3), 255, np.uint8)


def det(class_id, confidence, center_x, center_y, size=40):
    half = size / 2
    return Detection(
        class_id,
        C.CLASS_NAMES[class_id],
        confidence,
        (center_x - half, center_y - half, center_x + half, center_y + half),
    )


def test_raw_area_selects_bottom_material_only():
    backend = FakeBackend(
        [
            det(1, 0.9, 640, 200),
            det(2, 0.9, 620, 500),
            det(3, 0.9, 650, 350),
        ]
    )
    target = VisionSystem(backend).select_bottom_material(FRAME)
    assert target.class_id == 2
    assert target.cy == 500
    assert target.source == "bbox"


def test_corrected_frame_point_is_not_undistorted_twice():
    class CorrectedFrameCalibration:
        def undistort_point(self, *_args):
            raise AssertionError("整帧已经去畸变，不能再次修正检测点")

        def principal_point(self, width, height, alpha):
            assert (width, height) == (1280, 720)
            assert alpha == C.UNDISTORT_ALPHA
            return 650.0, 380.0

    vision = VisionSystem(FakeBackend([]), CorrectedFrameCalibration())
    cx, cy, dx, dy = vision.center_and_offset(660, 370, FRAME.shape)
    assert (cx, cy, dx, dy) == (660.0, 370.0, 10.0, -10.0)


def test_raw_color_selection_uses_task_class_and_bottom_candidate():
    vision = VisionSystem(
        FakeBackend(
            [
                det(1, 0.9, 500, 500),
                det(4, 0.9, 620, 260),
                det(4, 0.95, 650, 480),
            ]
        )
    )
    target = vision.select_color_material(FRAME, 4)
    assert target.class_id == 4
    assert (target.cx, target.cy) == (650, 480)
    assert target.kind == "raw_color_material"


def test_second_finish_selects_spatially_middle_of_exactly_three_materials():
    vision = VisionSystem(
        FakeBackend(
            [
                det(1, 0.9, 300, 360),
                det(6, 0.9, 900, 360),
                det(4, 0.9, 620, 350),
            ]
        )
    )
    target = vision.select_middle_material(FRAME)
    assert target.class_id == 4
    assert (target.cx, target.cy) == (620, 350)
    assert target.kind == "stack_material"


def test_second_finish_middle_material_requires_exactly_three_detections():
    two = VisionSystem(
        FakeBackend([det(1, 0.9, 300, 360), det(4, 0.9, 620, 350)])
    )
    four = VisionSystem(
        FakeBackend(
            [
                det(1, 0.9, 200, 360),
                det(2, 0.9, 450, 360),
                det(3, 0.9, 700, 360),
                det(4, 0.9, 950, 360),
            ]
        )
    )
    assert two.select_middle_material(FRAME) is None
    assert four.select_middle_material(FRAME) is None


def test_second_finish_stack_material_uses_separate_temporary_ratio(monkeypatch):
    monkeypatch.setattr(C, "STAGE3_STACK_MATERIAL_PX_PER_MM", 2.076)
    target = type("Target", (), {"dx": 20.0, "dy": -10.0})()
    right, forward = VisionSystem.stack_material_to_body(target)
    assert right == 20 / 2.076
    assert forward == 10 / 2.076


def test_circle2_requires_all_three_rings():
    vision = VisionSystem(
        FakeBackend([]),
        ring_detector=FakeRingDetector(
            {1: ring(1, 300, 360), 2: ring(2, 640, 360)}
        ),
    )
    assert vision.select_circle2(FRAME) is None


def test_circle2_is_fixed_target_and_uses_ring_ratio(monkeypatch):
    monkeypatch.setattr(C, "RING_PX_PER_MM", 2.076)
    vision = VisionSystem(
        FakeBackend([]),
        ring_detector=FakeRingDetector(
            {
                1: ring(1, 300, 360),
                2: ring(2, 660, 350, confidence=0.95),
                3: ring(3, 1000, 360),
            }
        ),
    )
    target = vision.select_circle2(FRAME)
    assert target.class_id == 8
    assert (target.dx, target.dy) == (20, -10)
    right, forward = vision.ring_to_body(target)
    assert right == 20 / 2.076
    assert forward == 10 / 2.076


def test_circle2_must_be_spatially_between_ring1_and_ring3():
    vision = VisionSystem(
        FakeBackend([]),
        ring_detector=FakeRingDetector(
            {
                1: ring(1, 300, 360),
                2: ring(2, 1100, 360),
                3: ring(3, 900, 360),
            }
        ),
    )
    assert vision.select_circle2(FRAME) is None


def test_circle2_uses_ring_check1_ellipse_center():
    vision = VisionSystem(
        FakeBackend([]),
        ring_detector=FakeRingDetector(
            {
                1: ring(1, 300, 350),
                2: ring(2, 660, 350, confidence=0.95, size=(110, 70)),
                3: ring(3, 1000, 350),
            }
        ),
    )
    target = vision.select_circle2(FRAME)
    assert target.source == "ring_check1"
    assert target.cx == 660
    assert target.cy == 350
    assert target.ellipse == ((660, 350), (110.0, 70.0), 0.0)


def test_stationary_timer_rejects_slow_continuous_motion(monkeypatch):
    """每帧只移动1px也必须按整个观察区间的累计位移判断为转动。"""
    clock = iter(index / 10 for index in range(30))
    monkeypatch.setattr(vision_module.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(C, "STAGE1_RAW_STATIONARY_TOLERANCE_PX", 1.5)

    class MovingCamera:
        frame_id = 0

        def read_latest(self, **_kwargs):
            self.frame_id += 1
            return self.frame_id, self.frame_id

    def selector(frame_id):
        return type(
            "MovingTarget",
            (),
            {"cx": float(frame_id), "cy": 100.0, "class_id": 1},
        )()

    target, frame = VisionSystem.wait_for_stationary(
        MovingCamera(), selector, timeout=1.0, duration=0.4
    )
    assert target is None
    assert frame is None
