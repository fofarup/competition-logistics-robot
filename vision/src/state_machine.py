"""从一键启动到返回启停区的完整状态机。

赛道包含两轮相同的业务流程，只有“进入物料区”的底盘路径不同：

1. 第一次物料盘 -> 粗加工 -> 精加工；
2. 第二次物料盘 -> 粗加工 -> 精加工；
3. 第二轮完成后返回启停区。

每个业务动作仍由对应模块负责；本模块只编排状态和区域间路径，避免把
视觉、机械臂动作与底盘路线混在同一个函数中。
"""
from enum import Enum, auto

import config.settings as C
from src.task import default_task_plan


class State(Enum):
    WAIT_START = auto()
    PREPARE_ARM = auto()
    TO_SCAN = auto()
    ENABLE_AVOIDANCE = auto()
    SCAN_TASK = auto()
    SHOW_TASK = auto()
    TO_RAW = auto()
    RAW_ALIGN = auto()
    RAW_GRAB = auto()
    TO_ROUGH = auto()
    ROUGH_ALIGN = auto()
    ROUGH_PROCESS = auto()
    TO_FINISH = auto()
    FINISH_ALIGN = auto()
    FINISH_PROCESS = auto()
    RETURN_START = auto()
    DONE = auto()


class StateMachine:
    def __init__(
        self,
        link,
        motion,
        alignment,
        workflows,
        scanner=None,
        display=None,
        status=None,
        skip_start=False,
        avoidance=None,
    ):
        self.link = link
        self.motion = motion
        self.alignment = alignment
        self.workflows = workflows
        self.scanner = scanner
        self.display = display
        self.status = status
        self.skip_start = skip_start
        # avoidance为None时所有区域间行驶沿用固定路线；传入AvoidanceDriver
        # 时改为九节点避障导航，扫码/抓取等业务动作不受影响。
        self.avoidance = avoidance
        self.state = State.WAIT_START
        self.history = []

    def _enter(self, state, cycle_number=None):
        self.state = state
        self.history.append(state)
        cycle = "" if cycle_number is None else f" [第{cycle_number}轮]"
        print(f"\n========== {state.name}{cycle} ==========")
        if self.status is not None:
            self.status.set_phase(f"{state.name}{cycle}")

    def _drive_with_safe_arm(self, path, route_label, observe_label=None):
        """底盘走区域路线时，并行把机械臂收至Z=330运输安全位。

        两组各自严格等待本组回执；只有底盘整条路线和机械臂安全位动作都
        完成，本函数才返回。需要视觉时，再单独下降到观察位，避免底盘尚
        未停止时机械臂提前下降。
        """
        self.motion.run_parallel(
            lambda: self.motion.drive_path(path, route_label),
            lambda: self.workflows.move_to_travel(f"{route_label}机械臂收安全位"),
            f"{route_label}：底盘/机械臂双组并行",
        )
        if observe_label is not None:
            self.workflows.move_to_observe(observe_label)

    def _transit(self, key, fixed_path, route_label, observe_label=None):
        """区域间行驶统一入口：避障开启走九节点导航，否则走固定路线。

        key是config.map_config.TRANSIT_TARGETS的区域键；避障行驶同样与
        机械臂收安全位双组并行，语义与_drive_with_safe_arm一致。
        """
        if self.avoidance is None:
            self._drive_with_safe_arm(fixed_path, route_label, observe_label)
            return
        node, heading = self.avoidance.target(key)
        self.motion.run_parallel(
            lambda: self.avoidance.drive_to(node, heading, route_label),
            lambda: self.workflows.move_to_travel(f"{route_label}机械臂收安全位"),
            f"{route_label}：底盘避障/机械臂双组并行",
        )
        if observe_label is not None:
            self.workflows.move_to_observe(observe_label)

    def _resolve_start_area(self, start_area):
        """解析0x0020中的启停区；无效值只在此处统一回退并告警。"""
        if start_area not in (1, 2):
            print(
                f"!! 一键启动未携带有效启停区({start_area})，"
                f"按配置启停区{C.AVOIDANCE_START_AREA}进场"
            )
            start_area = C.AVOIDANCE_START_AREA
        return start_area

    def _activate_avoidance(self, start_area):
        """进场动作收到0x0011后启用V2避障。"""
        self.avoidance.activate_after_entry(start_area)

    def _remember_alignment(self, alignment):
        """把底盘视觉纠偏累计量交给避障器；固定路线模式无需登记。"""
        if self.avoidance is not None:
            self.avoidance.record_alignment(alignment)

    def _run_process_cycle(self, cycle_number, raw_entry_path, task):
        """执行一轮“物料区 -> 粗加工区 -> 精加工区”。

        raw_entry_path 由配置传入：第一轮从启停区进入，第二轮从上一轮
        精加工区进入。视觉纠偏抛出的 AlignmentError 不在这里吞掉，必须
        直接向上传播，使 main.py 关闭资源并停止发送后续命令。
        """
        prefix = f"第{cycle_number}轮"
        batch = task.batch(cycle_number)

        self._enter(State.TO_RAW, cycle_number)
        if cycle_number == 1:
            # 机械臂已在一键启动后到达(0,300,290)，因此这里只走底盘。
            # 到达物料盘后直接用当前下置相机画面纠偏，禁止重复move_a。
            if self.avoidance is None:
                self.motion.drive_path(raw_entry_path, f"{prefix}前往原料区")
            else:
                node, heading = self.avoidance.target("TO_RAW")
                self.avoidance.drive_to(node, heading, f"{prefix}前往原料区")
        else:
            self._transit(
                "TO_RAW",
                raw_entry_path,
                f"{prefix}前往原料区",
                f"{prefix}原料区视觉观察位",
            )

        self._enter(State.RAW_ALIGN, cycle_number)
        raw_alignment = self.alignment.align_raw_material()
        self._remember_alignment(raw_alignment)

        self._enter(State.RAW_GRAB, cycle_number)
        self.workflows.move_to_raw_color_observe(f"{prefix}颜色抓取观察位")
        for item_index, (color_code, class_id, color_name) in enumerate(
            zip(batch.colors, batch.class_ids, batch.color_names), 1
        ):
            if self.status is not None:
                self.status.set_phase(
                    f"{prefix}等待第{item_index}颗{color_name}静止并纠偏"
                )
            aligned_pose = self.alignment.align_raw_color_arm(
                class_id, color_name
            )
            self.workflows.pick_aligned_raw_to_carrier(
                aligned_pose, cycle_number, item_index, color_code
            )

        self._enter(State.TO_ROUGH, cycle_number)
        self._transit(
            "TO_ROUGH",
            C.RAW_TO_ROUGH,
            f"{prefix}前往粗加工区",
            f"{prefix}粗加工圆环观察位",
        )

        self._enter(State.ROUGH_ALIGN, cycle_number)
        rough_alignment = self.alignment.align_circle2(f"{prefix}粗加工区")
        self._remember_alignment(rough_alignment)

        self._enter(State.ROUGH_PROCESS, cycle_number)
        self.workflows.rough_process(batch, cycle_number)

        self._enter(State.TO_FINISH, cycle_number)
        self._transit(
            "TO_FINISH",
            C.ROUGH_TO_FINISH,
            f"{prefix}前往精加工区",
            f"{prefix}精加工圆环观察位",
        )

        self._enter(State.FINISH_ALIGN, cycle_number)
        if cycle_number == 1:
            # 第一轮没有物料遮挡，以三个圆环中的 circle2 作为纠偏基准。
            finish_alignment = self.alignment.align_circle2(
                f"{prefix}精加工区"
            )
        else:
            # 第二轮圆环上已有第一层物料，改用三颗物料中空间居中的一颗。
            finish_alignment = self.alignment.align_stack_material(
                f"{prefix}精加工区"
            )
        self._remember_alignment(finish_alignment)

        self._enter(State.FINISH_PROCESS, cycle_number)
        self.workflows.finish_process(cycle_number, batch)

    def run(self):
        self._enter(State.WAIT_START)
        if self.skip_start:
            print("调试参数 --skip-start：跳过一键启动等待")
            start_area = C.AVOIDANCE_START_AREA if self.avoidance else None
        else:
            print("等待一键启动帧 0x0020 ...")
            frame = self.link.wait_for_start()
            print("收到一键启动")
            # 一键启动X值即启停区编号：1=启停区C，2=启停区I。
            start_area = getattr(frame, "x", None) if self.avoidance else None

        self._enter(State.PREPARE_ARM)
        # 用户确认的启动顺序：先让机械臂到纠偏观察位并收到0x0012，
        # 再允许发送对应启停区的进场动作。这里故意不与底盘并行。
        self.workflows.move_to_observe("启动后机械臂纠偏观察位")

        self._enter(State.TO_SCAN)
        if self.avoidance is None:
            # 起步到第一物料区仅走底盘，保持机械臂当前姿态。
            self.motion.drive_path(C.START_TO_SCAN, "前往扫码区")
        else:
            start_area = self._resolve_start_area(start_area)
            # 第一段是对应启停区的安全进场，不进行V2扫描或规划。MotionController
            # 只有收到0x0011才返回，因此下一状态必然发生在动作完成之后。
            self.motion.drive(
                *C.AVOIDANCE_ENTRY_MOVES[start_area],
                f"一键启动后从启停区{start_area}进场",
            )
            self._enter(State.ENABLE_AVOIDANCE)
            self._activate_avoidance(start_area)
            # 从此处开始，后续每条未知道路都由V2扫描和九节点规划决定。
            node, heading = self.avoidance.target("TO_SCAN")
            self.avoidance.drive_to(node, heading, "前往扫码区")

        self._enter(State.SCAN_TASK)
        task = self.scanner.scan() if self.scanner else default_task_plan()
        print(f"本次任务码: {task.code}")
        if self.status is not None:
            self.status.set_task(task)

        self._enter(State.SHOW_TASK)
        if self.display is None:
            print("任务显示功能未启用，跳过并继续后续流程")
        else:
            try:
                shown = self.display.show()
            except Exception as exc:  # 显示不是运动安全链路，任何异常都只能跳过。
                shown = False
                print(f"!! 显示步骤异常: {exc}，跳过并继续后续流程")
            if not shown:
                print("任务页面未成功显示，状态机继续进入原料区")

        for cycle_number, raw_entry_path in enumerate(C.RAW_ENTRY_PATHS, 1):
            self._run_process_cycle(cycle_number, raw_entry_path, task)

        self._enter(State.RETURN_START)
        self._transit("RETURN_START", C.FINISH_TO_START, "返回启停区")
        if self.avoidance is not None:
            # drive_to只到达C/I道路中心；再执行进场动作的反向量，才真正回到
            # 抽签确定的停车区。此时导航已保证车头朝WEST。
            self.avoidance.return_to_parking()

        self._enter(State.DONE)
        if self.status is not None:
            self.status.mark_complete()
        print("全流程完成，状态机停止")
        return True
