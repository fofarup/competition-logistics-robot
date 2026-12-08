import config.settings as C
from src.motion import MotionController
from src.task import parse_task_code
from src.workflows import Workflows


class RecordingLink:
    def __init__(self):
        self.calls = []

    def send_and_wait(self, send, _ack, _timeout, _label, **_kwargs):
        send()

    def move_v(self, x, y, z):
        self.calls.append(("drive", x, y, z))

    def move_a(self, x, y, z):
        self.calls.append(("arm", x, y, z))

    def gripper(self, x, y, z):
        self.calls.append(("gripper", x, y, z))


def expected_place(x, carrier_safe, carrier_work, work_z):
    return [
        ("arm", *carrier_safe),
        ("arm", *carrier_work),
        ("gripper", *C.GRIPPER_CLOSE),
        ("arm", *carrier_safe),
        ("arm", x, C.PROCESS_Y, C.PROCESS_PLACE_UP_Z),
        ("arm", x, C.PROCESS_Y, work_z),
        ("gripper", *C.GRIPPER_OPEN),
        ("arm", x, C.PROCESS_Y, C.PROCESS_PLACE_UP_Z),
    ]


def expected_retrieve(x, carrier_safe, carrier_work, work_z):
    return [
        ("arm", x, C.PROCESS_Y, C.PROCESS_RETRIEVE_UP_Z),
        ("arm", x, C.PROCESS_Y, work_z),
        ("gripper", *C.GRIPPER_CLOSE),
        ("arm", x, C.PROCESS_Y, C.PROCESS_RETRIEVE_UP_Z),
        ("arm", *carrier_safe),
        ("arm", *carrier_work),
        ("gripper", *C.GRIPPER_OPEN),
        ("arm", *carrier_safe),
    ]


def make_workflows():
    link = RecordingLink()
    return link, Workflows(MotionController(link))


def test_raw_grab_three_uses_same_task_point_and_three_carrier_slots():
    link, workflows = make_workflows()
    workflows.raw_grab_three()
    expected = []
    for carrier_safe, carrier_work in zip(
        C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS
    ):
        expected.extend(
            [
                ("arm", *C.STAGE1_TASK_TRAY_ABOVE),
                ("arm", *C.STAGE1_TASK_TRAY_PICK),
                ("gripper", *C.GRIPPER_CLOSE),
                ("arm", *C.STAGE1_TASK_TRAY_ABOVE),
                ("arm", *carrier_safe),
                ("arm", *carrier_work),
                ("gripper", *C.GRIPPER_OPEN),
                ("arm", *carrier_safe),
                ("arm", *C.STAGE1_ARM_OBSERVE),
            ]
        )
    assert link.calls == expected


def test_rough_places_all_before_retrieving_all():
    link, workflows = make_workflows()
    workflows.rough_process()
    slots = zip(C.PROCESS_X, C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS)
    placements = sum(
        (expected_place(*slot, C.STAGE2_ROUGH_RING_WORK_Z) for slot in slots), []
    )
    slots = zip(C.PROCESS_X, C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS)
    retrievals = sum(
        (expected_retrieve(*slot, C.STAGE2_ROUGH_RING_WORK_Z) for slot in slots), []
    )
    assert link.calls == placements + retrievals


def test_finish_first_layer_uses_z130_and_does_not_retrieve():
    link, workflows = make_workflows()
    workflows.finish_process(1)
    slots = zip(C.PROCESS_X, C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS)
    placements = sum((expected_place(*slot, 130) for slot in slots), [])
    assert link.calls == placements


def test_finish_second_layer_stacks_at_z180_and_does_not_retrieve():
    link, workflows = make_workflows()
    workflows.finish_process(2)
    slots = zip(C.PROCESS_X, C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS)
    placements = sum((expected_place(*slot, 180) for slot in slots), [])
    assert link.calls == placements


def test_all_chassis_routes_match_confirmed_values():
    assert C.START_TO_SCAN == (
        (190, 190, 0),
        (850, 0, 90),
    )
    assert C.SCAN_TO_RAW == (
        (850, 0, 180),
        (0, 950, 0),
    )
    assert C.RAW_TO_ROUGH == ((0, -1800, 180),)
    assert C.ROUGH_TO_FINISH == ((0, -850, 0), (850, 0, -90))
    assert C.FINISH_TO_RAW == ((0, -850, 0), (950, 0, -90))
    assert C.FINISH_TO_START == (
        (0, -1700, 0),
        (-850, 0, 0),
        (-150, -150, 0),
    )


def test_flat_chassis_route_exactly_matches_lower_controller_sequence():
    """展开两轮状态机后，15 条底盘命令必须与下位机实测表逐条一致。"""
    actual = (
        C.START_TO_SCAN
        + C.SCAN_TO_RAW
        + C.RAW_TO_ROUGH
        + C.ROUGH_TO_FINISH
        + C.FINISH_TO_RAW
        + C.RAW_TO_ROUGH
        + C.ROUGH_TO_FINISH
        + C.FINISH_TO_START
    )
    assert actual == (
        (190, 190, 0),
        (850, 0, 90),
        (850, 0, 180),
        (0, 950, 0),
        (0, -1800, 180),
        (0, -850, 0),
        (850, 0, -90),
        (0, -850, 0),
        (950, 0, -90),
        (0, -1800, 180),
        (0, -850, 0),
        (850, 0, -90),
        (0, -1700, 0),
        (-850, 0, 0),
        (-150, -150, 0),
    )


def test_confirmed_working_points_and_ratios_are_not_mixed():
    """锁定用户最后确认的任务盘、车载盘、圆环坐标和两套比例。"""
    assert C.STAGE1_TASK_TRAY_ABOVE == (0, 300, 290)
    assert C.STAGE1_TASK_TRAY_PICK == (0, 300, 220)
    assert C.STAGE1_RAW_COLOR_OBSERVE == (0, 370, 290)
    assert C.STAGE1_RAW_COLOR_PICK_Z == 205
    assert C.ARM_SAFE_Z == 330
    assert C.ARM_TRAVEL == (0, 300, 330)
    assert C.STAGE1_CARRIER_WORK_POSITIONS == (
        (130, 130, 280),
        (-130, 130, 280),
        (-130, -130, 280),
    )
    assert C.STAGE1_CARRIER_SAFE_POSITIONS == (
        (130, 130, 330),
        (-130, 130, 330),
        (-130, -130, 330),
    )
    assert C.PROCESS_X == (-150, 0, 150)
    assert C.PROCESS_Y == 300
    assert C.PROCESS_PLACE_UP_Z == 330
    assert C.PROCESS_RETRIEVE_UP_Z == 330
    assert C.STAGE2_ROUGH_RING_WORK_Z == 130
    assert C.STAGE3_FINISH_RING_WORK_Z_BY_CYCLE == (130, 180)
    assert C.STAGE1_MATERIAL_PX_PER_MM == 2.304
    assert C.RING_PX_PER_MM == 2.076
    assert C.GRIPPER_CLOSE == (-100, 0, 0)
    assert C.GRIPPER_OPEN == (0, 0, 0)


def test_task_ring_order_controls_rough_place_and_retrieve():
    link, workflows = make_workflows()
    batch = parse_task_code("156+231+516+312").first
    workflows.rough_process(batch, 1)
    ordered_x = (C.PROCESS_X[1], C.PROCESS_X[2], C.PROCESS_X[0])
    slots = zip(ordered_x, C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS)
    placements = sum(
        (expected_place(*slot, C.STAGE2_ROUGH_RING_WORK_Z) for slot in slots), []
    )
    slots = zip(ordered_x, C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS)
    retrievals = sum(
        (expected_retrieve(*slot, C.STAGE2_ROUGH_RING_WORK_Z) for slot in slots), []
    )
    assert link.calls == placements + retrievals


def test_task_ring_order_controls_second_layer_stack():
    link, workflows = make_workflows()
    batch = parse_task_code("156+231+516+312").second
    workflows.finish_process(2, batch)
    ordered_x = (C.PROCESS_X[2], C.PROCESS_X[0], C.PROCESS_X[1])
    slots = zip(ordered_x, C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS)
    placements = sum((expected_place(*slot, 180) for slot in slots), [])
    assert link.calls == placements


def test_aligned_color_pick_uses_z205_then_safe_z330():
    link, workflows = make_workflows()
    workflows.pick_aligned_raw_to_carrier((12, 356, 290), 1, 1, 1)
    assert link.calls == [
        ("arm", 12, 356, 205),
        ("gripper", *C.GRIPPER_CLOSE),
        ("arm", 12, 356, 290),
        ("arm", 12, 356, 330),
        ("arm", *C.STAGE1_CARRIER_SAFE_POSITIONS[0]),
        ("arm", *C.STAGE1_CARRIER_WORK_POSITIONS[0]),
        ("gripper", *C.GRIPPER_OPEN),
        ("arm", *C.STAGE1_CARRIER_SAFE_POSITIONS[0]),
        ("arm", *C.STAGE1_RAW_COLOR_OBSERVE),
    ]
