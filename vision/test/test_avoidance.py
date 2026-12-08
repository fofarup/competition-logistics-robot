import contextlib

import pytest

import config.map_config as M
import config.settings as C
import src.avoidance as avoidance_module
from src.avoidance import AvoidanceDriver
from src.navigation import Heading, Node, Occupancy, RouteGraph
from src.obstacle import ObstacleLedger
from src.protocol import LinkError
from src.protocol_v2 import ResultPayload, ResultStatus, SensorSamplePayload


def sample(status=0, distance=400, sequence=1, timestamp=100):
    return SensorSamplePayload(
        channel=0,
        sample_index=0,
        status=status,
        distance_mm=distance,
        sensor_sequence=sequence,
        timestamp_ms=timestamp,
    )


class FakeMotion:
    def __init__(self):
        self.moves = []

    def drive(self, x, y, z, label=""):
        self.moves.append((x, y, z))

    @contextlib.contextmanager
    def chassis_route(self, label):
        yield


class FakeScanLink:
    """按调用顺序弹出预置的扫描结果，模拟下位机V2应答。"""

    def __init__(self, script):
        self.script = list(script)
        self.calls = []

    def negotiate_v2(self, timeout=2.0):
        del timeout

        class Capabilities:
            capability_version = 2
            feature_mask = 1

        return Capabilities()

    def scan_ultrasonic(
        self,
        node,
        map_direction,
        expected_heading,
        channel,
        max_samples,
        timeout_ms,
        map_revision,
    ):
        self.calls.append((int(node), int(map_direction), int(channel)))
        samples, status = self.script.pop(0)
        return samples, ResultPayload(0x11, status, len(samples))


def make_driver(script, expected_obstacles=2):
    link = FakeScanLink(script)
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles)
    driver = AvoidanceDriver(link, FakeMotion(), graph=graph, ledger=ledger)
    return driver, link, graph, ledger


def test_prepare_retries_until_lower_controller_is_ready(monkeypatch):
    class RetryLink:
        def __init__(self):
            self.calls = 0

        def negotiate_v2(self, timeout):
            assert timeout == C.V2_HANDSHAKE_TIMEOUT_S
            self.calls += 1
            if self.calls < 3:
                raise LinkError("V2 HELLO能力协商等待0x80超时")

            class Capabilities:
                capability_version = 2
                feature_mask = 1

            return Capabilities()

    sleeps = []
    monkeypatch.setattr(avoidance_module.time, "sleep", sleeps.append)
    link = RetryLink()
    driver = AvoidanceDriver(link, FakeMotion())

    capabilities = driver.prepare()

    assert capabilities.feature_mask == 1
    assert link.calls == 3
    assert sleeps == [C.V2_HANDSHAKE_RETRY_S, C.V2_HANDSHAKE_RETRY_S]
    assert driver.prepare() is capabilities
    assert link.calls == 3


def test_prepare_does_not_loop_after_serial_reader_failure(monkeypatch):
    class BrokenLink:
        def negotiate_v2(self, timeout):
            del timeout
            raise LinkError("串口接收线程异常: device disconnected")

    monkeypatch.setattr(
        avoidance_module.time,
        "sleep",
        lambda _seconds: pytest.fail("fatal串口错误不应继续重试"),
    )
    driver = AvoidanceDriver(BrokenLink(), FakeMotion())

    with pytest.raises(LinkError, match="串口接收线程异常"):
        driver.prepare()


def test_activate_after_entry_sets_pose_without_repeating_entry_move():
    driver, link, graph, ledger = make_driver([])
    assert driver.max_steps == M.MAX_NAVIGATION_DECISIONS == 48
    driver.activate_after_entry(1)
    assert driver.navigator.current_node is Node.C
    assert driver.navigator.heading is Heading.WEST
    assert driver.motion.moves == []
    with pytest.raises(ValueError, match="启停区"):
        driver.activate_after_entry(3)


def test_clear_field_drive_from_i_to_scan_node_f():
    # I向北位于车体右侧且没有右探头：先朝北用前探头扫描；随后在向前
    # 850mm的同一条move_v中同时转到F服务朝向SOUTH。
    driver, link, graph, ledger = make_driver(
        [([sample(0, 900, 1), sample(0, 910, 2)], ResultStatus.DONE)]
    )
    driver.activate_after_entry(2)
    driver.drive_to(Node.F, Heading.SOUTH, "前往扫码区")
    assert driver.navigator.current_node is Node.F
    assert driver.navigator.heading is Heading.SOUTH
    assert driver.motion.moves == [(0, 0, -90), (0, 850, 180)]
    assert ledger.confirmed_count == 0
    assert graph.edge_state(Node.I, Node.F) is Occupancy.CLEAR


def test_blocked_edge_triggers_replan_and_reaches_target():
    # I->F被挡且已找齐唯一障碍：后续未知道路不再扫描，改道I->H->E->F。
    driver, link, graph, ledger = make_driver(
        [
            ([sample(0, 420, 1), sample(0, 430, 2)], ResultStatus.DONE),
        ],
        expected_obstacles=1,
    )
    driver.activate_after_entry(2)
    driver.drive_to(Node.F, Heading.SOUTH, "前往扫码区")
    assert driver.navigator.current_node is Node.F
    assert driver.navigator.heading is Heading.SOUTH
    assert graph.edge_state(Node.I, Node.F) is Occupancy.BLOCKED
    assert ledger.confirmed_count == 1
    assert len(link.calls) == 1  # 找齐后抑制扫描。
    # 扫描时车头已朝北，向西去H是车体左移dx=-850。
    assert driver.motion.moves[1][:2] == (-850, 0)


def test_recorded_visual_alignment_is_compensated_on_first_departure():
    driver, _link, graph, ledger = make_driver([], expected_obstacles=0)
    driver.activate_after_entry(1)
    driver.navigator.current_node = Node.B
    driver.navigator.heading = Heading.NORTH
    driver.navigator.b_docked = True

    class Alignment:
        right_mm = 20
        forward_mm = -10

    driver.record_alignment(Alignment())
    driver.drive_to(Node.H, Heading.SOUTH, "B到H")

    # 两个障碍已视为找齐，B-E-H合并为1700mm。B服务位在中心北100mm；
    # 又视觉右移20、后移10，所以实际命令左20、后1790，而不是后1800。
    assert driver.motion.moves[0][:2] == (-20, -1790)
    assert driver.navigator.local_east_mm == 0
    assert driver.navigator.local_north_mm == 0


def test_node_blocked_marks_neighbor_and_fails_safe():
    driver, link, graph, ledger = make_driver(
        [([sample(0, 600, 1), sample(0, 610, 2)], ResultStatus.DONE)]
    )
    driver.activate_after_entry(2)
    # 550~750mm判目标节点F本身受阻：节点与相邻边置BLOCKED后无可行路，
    # 必须立即报错停止，不能在障碍节点上继续执行扫码任务。
    with pytest.raises(RuntimeError, match="不可达|没有可通行路线"):
        driver.drive_to(Node.F, Heading.SOUTH, "前往扫码区")
    assert graph.nodes[int(Node.F)] is Occupancy.BLOCKED


def reroute_clears():
    """绕行I->H->E->F所需的三次畅通扫描。"""
    return [
        ([sample(0, 900, 1), sample(0, 905, 2)], ResultStatus.DONE),
    ] * 3


def test_uncertain_scan_closes_edge_and_reroutes():
    # 首扫不明确：本轮封闭该边但不计入障碍数，然后改道到达目标。
    driver, link, graph, ledger = make_driver(
        [([sample(0, 520, 1)], ResultStatus.DONE)] + reroute_clears()
    )
    driver.activate_after_entry(2)
    driver.drive_to(Node.F, Heading.SOUTH, "前往扫码区")
    assert driver.navigator.current_node is Node.F
    assert graph.edge_state(Node.I, Node.F) is Occupancy.BLOCKED
    assert ledger.confirmed_count == 0


def test_fence_echo_only_samples_register_as_clear():
    # 全部样本都被围栏过滤（指向围栏的远回波）时按畅通登记，不封路。
    driver, link, graph, ledger = make_driver(
        [([sample(0, 1800, 1), sample(0, 1810, 2)], ResultStatus.DONE)]
    )
    driver.activate_after_entry(2)
    driver.drive_to(Node.F, Heading.SOUTH, "前往扫码区")
    assert graph.edge_state(Node.I, Node.F) is Occupancy.CLEAR
    assert driver.navigator.current_node is Node.F


def test_scan_timeout_is_treated_as_uncertain_not_clear():
    driver, link, graph, ledger = make_driver(
        [([], ResultStatus.TIMEOUT)] + reroute_clears()
    )
    driver.activate_after_entry(2)
    driver.drive_to(Node.F, Heading.SOUTH, "前往扫码区")
    assert driver.navigator.current_node is Node.F
    # 超时按不安全处理：该边封闭，但不计为已确认障碍。
    assert graph.edge_state(Node.I, Node.F) is Occupancy.BLOCKED
    assert ledger.confirmed_count == 0


def test_step_limit_raises_instead_of_looping_forever():
    driver, link, graph, ledger = make_driver([])
    driver._scan = lambda action: None  # 不更新地图，propose永远给同一步。
    driver.activate_after_entry(2)
    driver.max_steps = 2
    with pytest.raises(RuntimeError, match="步数超过"):
        driver.drive_to(Node.F, Heading.SOUTH, "前往扫码区")


def test_drive_to_before_activation_raises():
    driver, *_ = make_driver([])
    with pytest.raises(RuntimeError, match="激活"):
        driver.drive_to(Node.F, Heading.SOUTH, "x")


def test_target_resolves_return_start_from_start_area():
    driver, *_ = make_driver([])
    driver.activate_after_entry(2)
    node, heading = driver.target("RETURN_START")
    assert node is Node.I
    assert heading is Heading.WEST
    with pytest.raises(RuntimeError, match="激活"):
        fresh, *_ = make_driver([])
        fresh.target("RETURN_START")


@pytest.mark.parametrize(
    ("start_area", "expected_move"),
    [
        (1, (190, -190, 0)),
        (2, (-190, -190, 0)),
    ],
)
def test_return_to_parking_is_exact_inverse_of_entry(start_area, expected_move):
    driver, *_ = make_driver([])
    driver.activate_after_entry(start_area)
    driver.return_to_parking()
    assert driver.motion.moves == [expected_move]
