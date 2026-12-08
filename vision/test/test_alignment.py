from types import SimpleNamespace

import config.settings as C
from src.workflows import AlignmentController, ChassisAlignment


class RecordingMotion:
    def __init__(self):
        self.moves = []

    def drive(self, x, y, z, label=""):
        self.moves.append((x, y, z, label))

    def arm(self, xyz, label=""):
        self.moves.append((*xyz, label))


class EventuallyStableVision:
    """前六个观察窗口无目标，第七次才给出已经对中的目标。"""

    select_bottom_material = object()

    def __init__(self):
        self.calls = 0

    def wait_for_stationary(self, _camera, selector, timeout, duration):
        assert selector is self.select_bottom_material
        assert timeout == C.ALIGN_OBSERVE_WINDOW_S
        assert duration == C.STAGE1_RAW_STATIONARY_SECONDS
        self.calls += 1
        if self.calls <= 6:
            return None, None
        target = SimpleNamespace(source="bbox", dx=0.0, dy=0.0)
        return target, object()

    @staticmethod
    def material_to_body(_target):
        return 0.0, 0.0


def test_alignment_has_no_round_limit_and_only_returns_after_aligned():
    motion = RecordingMotion()
    vision = EventuallyStableVision()
    controller = AlignmentController(motion, object(), vision)

    assert controller.align_raw_material() == ChassisAlignment(0, 0)
    assert vision.calls == 7  # 超过旧的四轮限制后仍然继续观察
    assert motion.moves == []  # 第七轮已经进入容差，不需要再发送微调


class TwoStepChassisVision:
    select_bottom_material = object()

    def __init__(self):
        self.calls = 0

    def wait_for_stationary(self, *_args):
        self.calls += 1
        return SimpleNamespace(source="disc", dx=0.0, dy=0.0), object()

    def material_to_body(self, _target):
        corrections = ((10.4, -5.6), (-3.2, 2.1), (0.0, 0.0))
        return corrections[self.calls - 1]


def test_chassis_alignment_returns_only_acknowledged_integer_commands():
    motion = RecordingMotion()
    controller = AlignmentController(
        motion, object(), TwoStepChassisVision()
    )

    correction = controller.align_raw_material()

    assert correction == ChassisAlignment(7, -4)
    assert [move[:3] for move in motion.moves] == [(10, -6, 0), (-3, 2, 0)]


class ColorArmVision:
    def __init__(self):
        self.calls = 0

    def select_color_material(self, _frame, _class_id):
        raise AssertionError("selector should be passed, not called in fake")

    def wait_for_stationary(self, _camera, selector, timeout, duration):
        assert callable(selector)
        assert timeout == C.ALIGN_OBSERVE_WINDOW_S
        assert duration == 1.0
        self.calls += 1
        dx = 23.04 if self.calls == 1 else 0.0
        return SimpleNamespace(
            source="disc", dx=dx, dy=0.0, class_id=1
        ), object()

    @staticmethod
    def material_to_arm(target):
        return target.dx / 2.304, 0.0


def test_color_alignment_moves_arm_not_chassis_and_returns_absolute_pose():
    motion = RecordingMotion()
    vision = ColorArmVision()
    controller = AlignmentController(motion, object(), vision)
    pose = controller.align_raw_color_arm(1, "红色")
    assert pose == (10, 370, 290)
    assert motion.moves == [(10, 370, 290, "红色机械臂纠偏第1轮")]
