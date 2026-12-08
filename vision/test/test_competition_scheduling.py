"""验证实车比赛编排只在区域转移时并行收臂。"""
import config.settings as C
from src.competition import Competition, ServiceMotion
from src.navigation import Heading


class RecordingMotion:
    def __init__(self):
        self.events = []

    def drive(self, x, y, z, label=""):
        self.events.append(("drive", x, y, z, label))

    def arm(self, xyz, label=""):
        self.events.append(("arm", xyz, label))

    def run_parallel(self, chassis_action, manipulator_action, label=""):
        self.events.append(("parallel", label))
        chassis_action()
        manipulator_action()


def test_transit_starts_chassis_before_travel_arm():
    motion = RecordingMotion()
    competition = object.__new__(Competition)
    competition.motion = motion
    competition.service = ServiceMotion(motion)
    competition.node = 5
    competition.heading = Heading.SOUTH
    competition.docked = False
    competition.arm_started = True

    competition.transit([2, 1], Heading.NORTH)

    assert motion.events[0][0] == "parallel"
    assert motion.events[1][0] == "drive"
    arm_index = next(
        index for index, event in enumerate(motion.events) if event[0] == "arm"
    )
    assert arm_index > 1
    assert competition.node == 1
    assert competition.docked is True


def test_vision_camera_is_warmed_before_area_actions():
    class ReadyCamera:
        def __init__(self):
            self.calls = []

        def wait_ready(self, timeout, min_new_frames):
            self.calls.append((timeout, min_new_frames))

    competition = object.__new__(Competition)
    competition.camera = ReadyCamera()

    competition.prepare_vision_camera("粗加工区")

    assert competition.camera.calls == [
        (C.CAMERA_WARMUP_TIMEOUT_S, C.CAMERA_WARMUP_FRAMES)
    ]
