"""超声波结果分类、地图归属和障碍物数量去重。"""
from dataclasses import dataclass
from enum import IntEnum
from statistics import median

import config.map_config as M
from src.navigation import Heading, Node, Occupancy, RouteGraph, SensorChannel


class SampleStatus(IntEnum):
    VALID = 0
    NO_ECHO = 1
    STUCK_HIGH = 2
    NOT_READY = 3
    TIMEOUT = 4
    DISCARDED = 5


class ScanClass(IntEnum):
    CLEAR = 0
    EDGE_BLOCKED = 1
    NODE_BLOCKED = 2
    AMBIGUOUS = 3


@dataclass(frozen=True)
class SensorSample:
    status: SampleStatus
    distance_mm: int
    sequence: int
    timestamp_ms: int


@dataclass(frozen=True)
class ScanReport:
    node: Node
    map_direction: Heading
    channel: SensorChannel
    classification: ScanClass
    representative_distance_mm: int
    valid_count: int
    total_count: int
    map_revision: int


def node_xy(node):
    row, column = divmod(int(node), 3)
    return (
        M.GRID_MARGIN_MM + column * M.EDGE_LENGTH_MM,
        M.FIELD_MM - M.GRID_MARGIN_MM - row * M.EDGE_LENGTH_MM,
    )


def is_boundary_echo(node, direction, channel, distance_mm, b_docked=False):
    """移植Route_IsBoundaryEcho；只用于停车节点的围栏回波排除。"""
    x, y = node_xy(node)
    if Node(node) == Node.B and b_docked:
        y += M.B_DOCK_MM
    direction = Heading(direction)
    if direction == Heading.NORTH:
        remaining = M.FIELD_MM - M.BOUNDARY_INSET_MM - y
    elif direction == Heading.EAST:
        remaining = M.FIELD_MM - M.BOUNDARY_INSET_MM - x
    elif direction == Heading.SOUTH:
        remaining = y - M.BOUNDARY_INSET_MM
    else:
        remaining = x - M.BOUNDARY_INSET_MM
    offset = M.SENSOR_OFFSETS_MM[int(channel)]
    remaining -= offset
    nearest_real_wall = M.GRID_MARGIN_MM - offset
    if distance_mm < nearest_real_wall - M.BOUNDARY_TOLERANCE_MM:
        return False
    return (
        remaining <= M.BOUNDARY_TOLERANCE_MM
        or distance_mm >= remaining - M.BOUNDARY_TOLERANCE_MM
    )


def classify_sample(sample):
    """按下位机Route_Classify分类；NO_ECHO表示未发现近障碍。"""
    if sample.status == SampleStatus.NO_ECHO:
        return ScanClass.CLEAR
    if sample.status != SampleStatus.VALID:
        return ScanClass.AMBIGUOUS
    if sample.distance_mm <= 500:
        return ScanClass.EDGE_BLOCKED
    if sample.distance_mm < 550:
        return ScanClass.AMBIGUOUS
    if sample.distance_mm <= 750:
        return ScanClass.NODE_BLOCKED
    return ScanClass.CLEAR


def classify_samples(samples):
    """最多三次新样本、同类达到两次即形成结果。"""
    samples = list(samples)[: M.SCAN_MAX_SAMPLES]
    counts = {item: 0 for item in ScanClass}
    valid_distances = []
    seen_sequences = set()
    for sample in samples:
        if sample.sequence in seen_sequences:
            continue
        seen_sequences.add(sample.sequence)
        category = classify_sample(sample)
        counts[category] += 1
        if sample.status == SampleStatus.VALID:
            valid_distances.append(sample.distance_mm)
        if category != ScanClass.AMBIGUOUS and counts[category] >= 2:
            return category, round(median(valid_distances)) if valid_distances else 0
    for category, count in counts.items():
        if count >= 2:
            return category, round(median(valid_distances)) if valid_distances else 0
    return ScanClass.AMBIGUOUS, round(median(valid_distances)) if valid_distances else 0


class ObstacleLedger:
    """按节点和边去重；节点障碍会合并相邻边的旧计数。"""

    def __init__(self, graph, expected_obstacles):
        if expected_obstacles not in (0, 1, 2):
            raise ValueError("expected_obstacles只能是0、1或2")
        self.graph = graph
        self.expected_obstacles = expected_obstacles
        self.confirmed_nodes = set()
        self.confirmed_edges = set()

    @property
    def confirmed_count(self):
        return len(self.confirmed_nodes) + len(self.confirmed_edges)

    @property
    def scan_suppressed(self):
        return self.confirmed_count >= self.expected_obstacles

    def _record_edge(self, start, end):
        index = RouteGraph.edge_index(start, end)
        if index is None:
            raise ValueError("障碍物所在边不属于九节点地图")
        if int(start) not in self.confirmed_nodes and int(end) not in self.confirmed_nodes:
            self.confirmed_edges.add(index)

    def _record_node(self, node):
        node = int(node)
        self.confirmed_nodes.add(node)
        for index, edge in enumerate(M.EDGES):
            if node in edge:
                self.confirmed_edges.discard(index)

    def apply(self, report):
        """应用与当前地图版本匹配的扫描结果，返回相邻节点。"""
        if report.map_revision != self.graph.revision:
            raise RuntimeError(
                f"过期扫描结果: result={report.map_revision}, map={self.graph.revision}"
            )
        neighbor = self.graph.neighbor(report.node, report.map_direction)
        if neighbor is None:
            raise ValueError("扫描方向朝向地图外，没有相邻节点")
        if report.classification == ScanClass.NODE_BLOCKED:
            self.graph.set_node(neighbor, Occupancy.BLOCKED)
            self.graph.set_edge(report.node, neighbor, Occupancy.BLOCKED)
            self._record_node(neighbor)
        elif report.classification == ScanClass.EDGE_BLOCKED:
            self.graph.set_edge(report.node, neighbor, Occupancy.BLOCKED)
            self._record_edge(report.node, neighbor)
        elif report.classification == ScanClass.CLEAR:
            if self.graph.nodes[int(neighbor)] == Occupancy.UNKNOWN:
                self.graph.set_node(neighbor, Occupancy.CLEAR)
            if (
                self.graph.nodes[int(neighbor)] != Occupancy.BLOCKED
                and self.graph.edge_state(report.node, neighbor) != Occupancy.BLOCKED
            ):
                self.graph.set_edge(report.node, neighbor, Occupancy.CLEAR)
        else:
            # 与下位机Route_ApplyScan一致：模糊/故障结果本轮直接封闭候选边，
            # 但不计入已确认障碍数量。
            self.graph.set_edge(report.node, neighbor, Occupancy.BLOCKED)
        return neighbor


def adjust_b_dock_distance(node, direction, distance_mm, b_docked=False):
    """把B点北移100mm后的南北读数换算回九节点中心距离。

    下位机Route_ClassifyAtNode先按实车位置过滤围栏，再做这一步门限补偿；
    东西方向不受靠站偏移影响。
    """
    if not b_docked or Node(node) != Node.B:
        return int(distance_mm)
    direction = Heading(direction)
    if direction == Heading.SOUTH:
        return max(0, int(distance_mm) - round(M.B_DOCK_MM))
    if direction == Heading.NORTH:
        return min(65535, int(distance_mm) + round(M.B_DOCK_MM))
    return int(distance_mm)
