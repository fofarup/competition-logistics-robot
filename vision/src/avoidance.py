"""九节点动态避障行驶器：把导航提案变成底盘动作和V2扫描请求。

NavigationController只输出"转向/扫描/移动/到达"四种提案，不接触串口；
本模块负责执行：TurnForScan用move_v原地转向，ScanAction通过V2
SCAN_REQ向下位机取超声波样本、过滤围栏回波后交给ObstacleLedger分类
登记（分类结果直接更新地图，下一次propose自动改路），MoveAction用
move_v行驶一至两条同向边。任何扫描超时或分类异常都按下位机规则封闭
本轮候选边并改路；没有可达路线或通信失败才向上抛错，使状态机停止，
绝不带着未知路况继续盲走。
"""
import time

import config.settings as C
import config.map_config as M
from src.navigation import (
    Arrived,
    Heading,
    MoveAction,
    NavigationController,
    Node,
    RouteGraph,
    ScanAction,
    TurnForScan,
)
from src.obstacle import (
    ObstacleLedger,
    SampleStatus,
    ScanClass,
    ScanReport,
    SensorSample,
    adjust_b_dock_distance,
    classify_samples,
    is_boundary_echo,
)
from src.protocol import LinkError
from src.protocol_v2 import ResultStatus


class AvoidanceDriver:
    """一次上电对应一个实例；激活后可反复调用drive_to()。"""

    def __init__(self, link, motion, graph=None, ledger=None, max_steps=None):
        self.link = link
        self.motion = motion
        self.graph = graph if graph is not None else RouteGraph()
        self.ledger = ledger if ledger is not None else ObstacleLedger(
            self.graph, C.EXPECTED_OBSTACLES
        )
        self.max_steps = (
            M.MAX_NAVIGATION_DECISIONS if max_steps is None else max_steps
        )
        self.navigator = None
        self.start_area = None
        self.capabilities = None

    def prepare(self):
        """持续协商V2能力，成功前不允许发送后续避障运动指令。

        Nano和STM32可能同时上电：STM32完成底盘、机械臂初始化前会丢弃
        HELLO，所以上位机按固定间隔重新握手。能力未就绪、版本不匹配或单次
        超时都留在安全等待状态；调用本方法前的启停区进场动作已经完成。
        串口接收线程已经损坏时继续重试没有恢复
        可能，因此仍立即上抛，由main.py安全停止并关闭资源。

        重复调用在成功后不会再次发送HELLO。
        """
        attempt = 0
        while self.capabilities is None:
            attempt += 1
            try:
                self.capabilities = self.link.negotiate_v2(
                    timeout=C.V2_HANDSHAKE_TIMEOUT_S
                )
            except LinkError as exc:
                if "串口接收线程异常" in str(exc):
                    raise
                print(
                    f"  .. V2避障握手第{attempt}次未就绪: {exc}；"
                    f"{C.V2_HANDSHAKE_RETRY_S:g}s后重试",
                    flush=True,
                )
                time.sleep(C.V2_HANDSHAKE_RETRY_S)
        return self.capabilities

    def activate_after_entry(self, start_area):
        """固定进场动作完成后握手，并建立九节点导航的初始位姿。

        本方法绝不发送进场运动。调用方必须已经发送
        ``move_v(*C.AVOIDANCE_ENTRY_MOVES[start_area])`` 并收到0x0011；
        随后本方法才做V2 HELLO能力协商。这样能保证避障严格在进场完成后启用，
        同时避免进场动作被状态机和避障器各发送一次。
        """
        if self.capabilities is None:
            self.prepare()
        try:
            start_area = int(start_area)
            node = M.START_AREA_NODES[start_area]
        except (KeyError, TypeError, ValueError):
            raise ValueError(
                f"一键启动X={start_area}不是有效启停区(必须是1或2)"
            ) from None
        self.start_area = start_area
        self.navigator = NavigationController(
            self.graph, node, Heading.WEST, self.ledger
        )
        print(
            f"避障已启用: 进场move_v{C.AVOIDANCE_ENTRY_MOVES[start_area]}已完成，"
            f"初始位姿=启停区{self.start_area}({Node(node).name})/WEST"
        )

    def return_to_parking(self):
        """从C/I道路中心退回实际启停区；动作与本轮进场严格互逆。"""
        if self.start_area not in C.AVOIDANCE_ENTRY_MOVES:
            raise RuntimeError("避障尚未激活，无法计算返回启停区动作")
        entry = C.AVOIDANCE_ENTRY_MOVES[self.start_area]
        reverse = tuple(-value for value in entry)
        print(f"避障: 从道路中心退回启停区{self.start_area} move_v{reverse}")
        self.motion.drive(*reverse, f"退回启停区{self.start_area}停车位")

    def target(self, key):
        """把状态机的区域键解析成(节点, 朝向)；RETURN_START按启停区动态解析。"""
        node, heading = M.TRANSIT_TARGETS[key]
        if node is None:
            if self.start_area is None:
                raise RuntimeError("避障尚未激活，无法解析返回启停区目标")
            node = M.START_AREA_NODES[self.start_area]
        return Node(node), Heading(heading)

    def record_alignment(self, alignment):
        """登记服务区视觉纠偏造成的底盘位移。

        纠偏命令已经逐条获得0x0011；这里只记录，不再发送运动。下一次
        drive_to生成首条离场move_v时会自动反向补偿，收到该动作回执后清零。
        """
        if self.navigator is None:
            raise RuntimeError("避障尚未激活，不能登记视觉纠偏位移")
        right = int(alignment.right_mm)
        forward = int(alignment.forward_mm)
        self.navigator.record_local_alignment(right, forward)
        print(
            f"避障已记录视觉偏移: 右{right:+d}mm 前{forward:+d}mm；"
            "首条离场路线将自动补偿"
        )

    def drive_to(self, node, heading, label):
        """避障行驶到目标节点及朝向；发现障碍自动改路，无路可达则报错。"""
        if self.navigator is None:
            raise RuntimeError("避障尚未在固定进场动作后激活，没有初始位姿")
        with self.motion.chassis_route(f"避障行驶 {label}"):
            print(
                f"避障行驶 {label}: {self.navigator.current_node.name} -> "
                f"{Node(node).name}(朝{Heading(heading).name})"
            )
            for _ in range(self.max_steps):
                action = self.navigator.propose(node, heading)
                if isinstance(action, Arrived):
                    print(
                        f"避障到达 {Node(node).name}；已确认障碍"
                        f"{self.ledger.confirmed_count}/"
                        f"{self.ledger.expected_obstacles}"
                    )
                    return
                if isinstance(action, TurnForScan):
                    print(
                        f"  避障转向扫描位: {self.navigator.heading.name} -> "
                        f"{action.new_heading.name}(yaw {action.yaw_deg})"
                    )
                    self.motion.drive(
                        0, 0, action.yaw_deg, f"避障转向{action.new_heading.name}"
                    )
                    self.navigator.complete_turn(action)
                    continue
                if isinstance(action, ScanAction):
                    self._scan(action)
                    continue
                if isinstance(action, MoveAction):
                    edge_note = (
                        ""
                        if len(action.edge_indices) == 1
                        else f"，合并{len(action.edge_indices)}段直路"
                    )
                    print(
                        f"  避障行驶 {action.start.name}->{action.end.name}: "
                        f"move_v({action.dx_mm}, {action.dy_mm}, "
                        f"{action.dyaw_deg}){edge_note}"
                    )
                    self.motion.drive(
                        action.dx_mm,
                        action.dy_mm,
                        action.dyaw_deg,
                        f"避障{action.start.name}->{action.end.name}",
                    )
                    self.navigator.complete_move(action, node)
                    continue
                raise RuntimeError(f"未知导航提案: {action!r}")
            raise RuntimeError(
                f"避障步数超过{self.max_steps}，疑似无路可走或提案循环"
            )

    def _scan(self, action):
        """执行一次停稳扫描：取样、滤围栏、分类、登记并返回邻居节点。"""
        b_docked = self.navigator.b_docked
        samples, result = self.link.scan_ultrasonic(
            action.node,
            action.map_direction,
            self.navigator.heading,
            action.channel,
            M.SCAN_MAX_SAMPLES,
            M.SCAN_TIMEOUT_MS,
            action.map_revision,
        )
        classified_samples = []
        for item in samples:
            sample = SensorSample(
                SampleStatus(item.status),
                item.distance_mm,
                item.sensor_sequence,
                item.timestamp_ms,
            )
            if (
                sample.status == SampleStatus.VALID
                and is_boundary_echo(
                    action.node,
                    action.map_direction,
                    action.channel,
                    sample.distance_mm,
                    b_docked,
                )
            ):
                # 下位机Route_ClassifyAtNode把每个围栏回波视为CLEAR样本；
                # NO_ECHO在同一分类规则中同样代表未发现近障碍。
                sample = SensorSample(
                    SampleStatus.NO_ECHO,
                    0,
                    sample.sequence,
                    sample.timestamp_ms,
                )
            elif sample.status == SampleStatus.VALID:
                sample = SensorSample(
                    sample.status,
                    adjust_b_dock_distance(
                        action.node,
                        action.map_direction,
                        sample.distance_mm,
                        b_docked,
                    ),
                    sample.sequence,
                    sample.timestamp_ms,
                )
            classified_samples.append(sample)
        classification, distance = classify_samples(classified_samples)
        report = ScanReport(
            node=action.node,
            map_direction=action.map_direction,
            channel=action.channel,
            classification=classification,
            representative_distance_mm=distance,
            valid_count=sum(
                1
                for item in classified_samples
                if item.status == SampleStatus.VALID
            ),
            total_count=len(samples),
            map_revision=action.map_revision,
        )
        neighbor = self.ledger.apply(report)
        status_note = (
            "" if result.status == ResultStatus.DONE
            else f"，下位机RESULT状态={int(result.status)}"
        )
        print(
            f"  避障扫描 {Node(action.node).name}向"
            f"{Heading(action.map_direction).name} 通道{int(action.channel)}: "
            f"{ScanClass(classification).name}@{distance}mm -> "
            f"邻居{Node(neighbor).name}{status_note}"
        )
        return neighbor
