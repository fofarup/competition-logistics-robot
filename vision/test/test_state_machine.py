import pytest

from src.state_machine import State, StateMachine
from src.task import parse_task_code
from src.workflows import AlignmentError, ChassisAlignment


class FakeLink:
    def __init__(self):
        self.start_waited = False

    def wait_for_start(self):
        self.start_waited = True


class FakeMotion:
    def __init__(self):
        self.paths = []
        self.drives = []
        self.parallel_labels = []

    def drive(self, x, y, z, label=""):
        self.drives.append((x, y, z, label))

    def drive_path(self, path, label):
        self.paths.append((tuple(path), label))

    def run_parallel(self, chassis_action, manipulator_action, label=""):
        self.parallel_labels.append(label)
        # 单元测试按顺序执行，真实并发与回执隔离由 test_motion_lanes 验证。
        chassis_action()
        manipulator_action()


class FakeAlignment:
    def __init__(self):
        self.calls = []

    def align_raw_material(self):
        self.calls.append("raw")
        return ChassisAlignment()

    def align_raw_color_arm(self, class_id, color_name):
        self.calls.append(("raw_color", class_id, color_name))
        return (0, 370, 290)

    def align_circle2(self, area):
        self.calls.append(area)
        return ChassisAlignment()

    def align_stack_material(self, area):
        self.calls.append(("stack", area))
        return ChassisAlignment()


class FakeWorkflows:
    def __init__(self):
        self.calls = []

    def move_to_observe(self, label):
        self.calls.append(("observe", label))

    def move_to_travel(self, label):
        self.calls.append(("travel", label))

    def move_to_raw_color_observe(self, label):
        self.calls.append(("raw_color_observe", label))

    def pick_aligned_raw_to_carrier(
        self, pose, cycle_number, item_index, color_code
    ):
        self.calls.append(
            ("raw_pick", pose, cycle_number, item_index, color_code)
        )

    def rough_process(self, batch, cycle_number):
        self.calls.append(("rough", cycle_number, batch.ring_positions))

    def finish_process(self, cycle_number, batch):
        self.calls.append(("finish", cycle_number, batch.ring_positions))


def test_full_state_order_and_one_button_wait():
    link = FakeLink()
    motion = FakeMotion()
    alignment = FakeAlignment()
    workflows = FakeWorkflows()
    machine = StateMachine(link, motion, alignment, workflows)
    assert machine.run() is True
    assert link.start_waited is True
    cycle_states = [
        State.TO_RAW,
        State.RAW_ALIGN,
        State.RAW_GRAB,
        State.TO_ROUGH,
        State.ROUGH_ALIGN,
        State.ROUGH_PROCESS,
        State.TO_FINISH,
        State.FINISH_ALIGN,
        State.FINISH_PROCESS,
    ]
    assert machine.history == (
        [
            State.WAIT_START,
            State.PREPARE_ARM,
            State.TO_SCAN,
            State.SCAN_TASK,
            State.SHOW_TASK,
        ]
        + cycle_states * 2
        + [State.RETURN_START, State.DONE]
    )
    assert alignment.calls == [
        "raw",
        ("raw_color", 1, "红色"),
        ("raw_color", 4, "黄色"),
        ("raw_color", 3, "蓝色"),
        "第1轮粗加工区",
        "第1轮精加工区",
        "raw",
        ("raw_color", 1, "红色"),
        ("raw_color", 4, "黄色"),
        ("raw_color", 3, "蓝色"),
        "第2轮粗加工区",
        ("stack", "第2轮精加工区"),
    ]
    assert len([call for call in workflows.calls if call[0] == "raw_pick"]) == 6
    assert ("rough", 1, (1, 2, 3)) in workflows.calls
    assert ("rough", 2, (1, 2, 3)) in workflows.calls
    assert ("finish", 1, (1, 2, 3)) in workflows.calls
    assert ("finish", 2, (1, 2, 3)) in workflows.calls
    # 启动到扫码及首次物料盘只动底盘；之后5段区域切换和最终返回并行。
    assert len(motion.parallel_labels) == 6
    assert len([call for call in workflows.calls if call[0] == "travel"]) == 6
    assert workflows.calls[0] == ("observe", "启动后机械臂纠偏观察位")
    assert ("observe", "第1轮原料区视觉观察位") not in workflows.calls



class FakeScanner:
    def scan(self):
        return parse_task_code("156+123+516+231")


class FakeDisplay:
    def __init__(self, result=True):
        self.result = result
        self.calls = 0

    def show(self):
        self.calls += 1
        return self.result


def test_scanned_task_controls_color_and_ring_order_in_both_cycles():
    alignment = FakeAlignment()
    workflows = FakeWorkflows()
    display = FakeDisplay()
    machine = StateMachine(
        FakeLink(),
        FakeMotion(),
        alignment,
        workflows,
        scanner=FakeScanner(),
        display=display,
        skip_start=True,
    )
    machine.run()
    raw_colors = [
        call[1]
        for call in alignment.calls
        if isinstance(call, tuple) and call[0] == "raw_color"
    ]
    # 任务颜色156/516分别映射为YOLO类别1,6,5 / 6,1,5。
    assert raw_colors == [1, 6, 5, 6, 1, 5]
    assert ("rough", 1, (1, 2, 3)) in workflows.calls
    assert ("finish", 1, (1, 2, 3)) in workflows.calls
    assert ("rough", 2, (2, 3, 1)) in workflows.calls
    assert ("finish", 2, (2, 3, 1)) in workflows.calls
    assert display.calls == 1


def test_display_failure_is_skipped_and_full_motion_flow_continues():
    display = FakeDisplay(result=False)
    machine = StateMachine(
        FakeLink(),
        FakeMotion(),
        FakeAlignment(),
        FakeWorkflows(),
        scanner=FakeScanner(),
        display=display,
        skip_start=True,
    )
    assert machine.run() is True
    assert display.calls == 1
    assert machine.state is State.DONE


class FailingAlignment(FakeAlignment):
    def align_raw_material(self):
        raise AlignmentError("模拟视觉纠偏失败")


def test_alignment_failure_stops_before_grab():
    link = FakeLink()
    motion = FakeMotion()
    alignment = FailingAlignment()
    workflows = FakeWorkflows()
    machine = StateMachine(link, motion, alignment, workflows, skip_start=True)
    with pytest.raises(AlignmentError, match="模拟视觉纠偏失败"):
        machine.run()
    assert not any(call[0] == "raw_pick" for call in workflows.calls)
    assert machine.state is State.RAW_ALIGN


class FailingRoughAlignment(FakeAlignment):
    def align_circle2(self, area):
        self.calls.append(area)
        if area.endswith("粗加工区"):
            raise AlignmentError("模拟粗加工纠偏失败")


def test_rough_alignment_failure_stops_before_rough_actions():
    link = FakeLink()
    motion = FakeMotion()
    alignment = FailingRoughAlignment()
    workflows = FakeWorkflows()
    machine = StateMachine(link, motion, alignment, workflows, skip_start=True)
    with pytest.raises(AlignmentError, match="模拟粗加工纠偏失败"):
        machine.run()
    assert not any(call[0] == "rough" for call in workflows.calls)
    assert not any(
        call[0] == "finish" for call in workflows.calls
    )
    assert machine.state is State.ROUGH_ALIGN


class FailingFinishAlignment(FakeAlignment):
    def align_circle2(self, area):
        self.calls.append(area)
        if area.endswith("精加工区"):
            raise AlignmentError("模拟精加工纠偏失败")


def test_finish_alignment_failure_stops_before_finish_actions():
    link = FakeLink()
    motion = FakeMotion()
    alignment = FailingFinishAlignment()
    workflows = FakeWorkflows()
    machine = StateMachine(link, motion, alignment, workflows, skip_start=True)
    with pytest.raises(AlignmentError, match="模拟精加工纠偏失败"):
        machine.run()
    assert any(call[0] == "rough" for call in workflows.calls)
    assert not any(
        call[0] == "finish" for call in workflows.calls
    )
    assert machine.state is State.FINISH_ALIGN


class FailingSecondFinishAlignment(FakeAlignment):
    def align_stack_material(self, area):
        self.calls.append(("stack", area))
        raise AlignmentError("模拟第二轮物料纠偏失败")


def test_second_finish_material_alignment_failure_stops_before_second_stack():
    link = FakeLink()
    motion = FakeMotion()
    alignment = FailingSecondFinishAlignment()
    workflows = FakeWorkflows()
    machine = StateMachine(link, motion, alignment, workflows, skip_start=True)
    with pytest.raises(AlignmentError, match="模拟第二轮物料纠偏失败"):
        machine.run()
    assert ("finish", 1, (1, 2, 3)) in workflows.calls
    assert ("finish", 2, (1, 2, 3)) not in workflows.calls
    assert machine.state is State.FINISH_ALIGN


@pytest.mark.parametrize("fail_route", [False, True])
def test_start_arm_finishes_before_first_chassis_route(fail_route):
    events = []
    class Motion(FakeMotion):
        def drive_path(self, path, label):
            events.append(label)
            if label == "第1轮前往原料区" and fail_route:
                raise RuntimeError("route failed")
            super().drive_path(path, label)
    class Workflows(FakeWorkflows):
        def move_to_observe(self, label):
            events.append("arm")
            super().move_to_observe(label)
    machine = StateMachine(FakeLink(), Motion(), FakeAlignment(), Workflows())
    if fail_route:
        with pytest.raises(RuntimeError, match="route failed"):
            machine.run()
        assert events[:3] == ["arm", "前往扫码区", "第1轮前往原料区"]
    else:
        machine.run()
        assert events[:3] == ["arm", "前往扫码区", "第1轮前往原料区"]


class FakeAvoidance:
    """记录调用即可；节点/朝向用不透明记号验证透传。"""

    def __init__(self):
        self.calls = []

    def activate_after_entry(self, start_area):
        self.calls.append(("activate", start_area))

    def target(self, key):
        return (f"node:{key}", f"heading:{key}")

    def drive_to(self, node, heading, label):
        self.calls.append(("drive", label, node, heading))

    def record_alignment(self, alignment):
        self.calls.append(
            ("alignment", alignment.right_mm, alignment.forward_mm)
        )

    def return_to_parking(self):
        self.calls.append(("parking",))


def test_avoidance_mode_replaces_fixed_routes_but_keeps_flow():
    link = FakeLink()
    motion = FakeMotion()
    avoidance = FakeAvoidance()
    machine = StateMachine(
        link,
        motion,
        FakeAlignment(),
        FakeWorkflows(),
        scanner=FakeScanner(),
        skip_start=True,
        avoidance=avoidance,
    )
    assert machine.run() is True
    # 启停区1从C侧进场；8段区域行驶走避障导航，最后严格反向停车。
    assert motion.paths == []
    assert motion.drives == [
        (-190, 190, 0, "一键启动后从启停区1进场")
    ]
    drives = [call for call in avoidance.calls if call[0] == "drive"]
    assert [call[1] for call in drives] == [
        "前往扫码区",
        "第1轮前往原料区",
        "第1轮前往粗加工区",
        "第1轮前往精加工区",
        "第2轮前往原料区",
        "第2轮前往粗加工区",
        "第2轮前往精加工区",
        "返回启停区",
    ]
    assert drives[0] == ("drive", "前往扫码区", "node:TO_SCAN", "heading:TO_SCAN")
    assert drives[-1] == (
        "drive",
        "返回启停区",
        "node:RETURN_START",
        "heading:RETURN_START",
    )
    # --skip-start时启停区取配置兜底值；固定进场完成后才激活避障。
    assert avoidance.calls[0] == ("activate", 1)
    assert avoidance.calls[-1] == ("parking",)
    assert len(motion.parallel_labels) == 6
    # 状态顺序与固定路线完全一致，业务动作不受行驶方式影响。
    assert machine.history[-1] is State.DONE
    assert machine.history.index(State.TO_SCAN) < machine.history.index(
        State.ENABLE_AVOIDANCE
    )
    assert len([call for call in machine.workflows.calls if call[0] == "rough"]) == 2


class AreaLink(FakeLink):
    def wait_for_start(self):
        self.start_waited = True

        class StartFrame:
            x = 2

        return StartFrame()


def test_avoidance_uses_start_area_from_button_frame():
    avoidance = FakeAvoidance()
    machine = StateMachine(
        AreaLink(),
        FakeMotion(),
        FakeAlignment(),
        FakeWorkflows(),
        scanner=FakeScanner(),
        avoidance=avoidance,
    )
    machine.run()
    assert avoidance.calls[0] == ("activate", 2)


def test_entry_ack_precedes_v2_avoidance_activation():
    """动态时序：机械臂0x0012、进场0x0011完成后才能激活V2避障。"""
    events = []

    class OrderedMotion(FakeMotion):
        def drive(self, x, y, z, label=""):
            events.append(("entry_ack", x, y, z))
            super().drive(x, y, z, label)

    class OrderedAvoidance(FakeAvoidance):
        def activate_after_entry(self, start_area):
            events.append(("activate_v2", start_area))
            super().activate_after_entry(start_area)

        def drive_to(self, node, heading, label):
            events.append(("avoidance_drive", label))
            super().drive_to(node, heading, label)

    class OrderedWorkflows(FakeWorkflows):
        def move_to_observe(self, label):
            if label == "启动后机械臂纠偏观察位":
                events.append(("arm_ack", 0, 300, 290))
            super().move_to_observe(label)

    machine = StateMachine(
        AreaLink(),
        OrderedMotion(),
        FakeAlignment(),
        OrderedWorkflows(),
        scanner=FakeScanner(),
        avoidance=OrderedAvoidance(),
    )
    machine.run()

    assert events[:4] == [
        ("arm_ack", 0, 300, 290),
        ("entry_ack", 190, 190, 0),
        ("activate_v2", 2),
        ("avoidance_drive", "前往扫码区"),
    ]


def test_avoidance_drive_failure_stops_machine():
    class FailingAvoidance(FakeAvoidance):
        def drive_to(self, node, heading, label):
            super().drive_to(node, heading, label)
            if label == "第1轮前往粗加工区":
                raise LinkError("模拟避障扫描超时")

    from src.protocol import LinkError

    machine = StateMachine(
        FakeLink(),
        FakeMotion(),
        FakeAlignment(),
        FakeWorkflows(),
        skip_start=True,
        avoidance=FailingAvoidance(),
    )
    with pytest.raises(LinkError, match="扫描超时"):
        machine.run()
    assert machine.state is State.TO_ROUGH
