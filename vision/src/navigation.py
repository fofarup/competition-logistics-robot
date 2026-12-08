"""九节点全向底盘路径规划与单步导航决策。

选路只比较道路长度、未知边数量和地图上的转弯次数，不把车头朝向作为
“能不能走”的条件。底盘可在一条 ``move_v(x, y, yaw)`` 中同时完成
横移、纵移和旋转；车头朝向只用于：

1. 把地图位移换算成当前车体坐标；
2. 选择前/左/后超声波通道；
3. 到达服务区时满足规定观察朝向。

NavigationController只生成转向、扫描、移动、到达四种提案，不直接发送
串口。移动收到0x0011后，外层才可调用 ``complete_move`` 更新位置。
"""
from dataclasses import dataclass
from enum import IntEnum
import heapq
import math

import config.map_config as M


class Node(IntEnum):
    A = 0
    B = 1
    C = 2
    D = 3
    E = 4
    F = 5
    G = 6
    H = 7
    I = 8


class Heading(IntEnum):
    NORTH = 0
    EAST = 1
    SOUTH = 2
    WEST = 3


class Occupancy(IntEnum):
    UNKNOWN = 0
    CLEAR = 1
    BLOCKED = 2


class SensorChannel(IntEnum):
    FRONT = 0
    LEFT = 1
    REAR = 2


def turn_yaw_deg(start, end):
    """地图朝向转换为底盘相对角：逆时针为正。"""
    clockwise = (int(end) - int(start)) % 4
    return {0: 0, 1: -90, 2: 180, 3: 90}[clockwise]


def map_to_body(east_mm, north_mm, body_heading):
    """把地图坐标(东、北)位移转换成底盘(右、前)位移。"""
    body_heading = Heading(body_heading)
    if body_heading == Heading.NORTH:
        return east_mm, north_mm
    if body_heading == Heading.EAST:
        return -north_mm, east_mm
    if body_heading == Heading.SOUTH:
        return -east_mm, -north_mm
    return north_mm, -east_mm


def body_to_map(right_mm, forward_mm, body_heading):
    """把底盘(右、前)位移转换成地图坐标(东、北)位移。"""
    body_heading = Heading(body_heading)
    if body_heading == Heading.NORTH:
        return right_mm, forward_mm
    if body_heading == Heading.EAST:
        return forward_mm, -right_mm
    if body_heading == Heading.SOUTH:
        return -right_mm, -forward_mm
    return -forward_mm, right_mm


class RouteGraph:
    """9个节点和12条无向边；每次真实变化都会增加revision。"""

    def __init__(self):
        self.nodes = [Occupancy.UNKNOWN] * 9
        self.edges = [Occupancy.UNKNOWN] * len(M.EDGES)
        self.revision = 0

    @staticmethod
    def edge_index(a, b):
        a, b = int(a), int(b)
        for index, (left, right) in enumerate(M.EDGES):
            if (left, right) in ((a, b), (b, a)):
                return index
        return None

    @staticmethod
    def neighbor(node, direction):
        node, direction = int(node), int(direction)
        row, column = divmod(node, 3)
        if direction == Heading.NORTH and row > 0:
            return Node(node - 3)
        if direction == Heading.EAST and column < 2:
            return Node(node + 1)
        if direction == Heading.SOUTH and row < 2:
            return Node(node + 3)
        if direction == Heading.WEST and column > 0:
            return Node(node - 1)
        return None

    @staticmethod
    def direction(start, end):
        for direction in Heading:
            if RouteGraph.neighbor(start, direction) == end:
                return direction
        return None

    def edge_state(self, a, b):
        index = self.edge_index(a, b)
        return Occupancy.BLOCKED if index is None else self.edges[index]

    def set_edge(self, a, b, state):
        index = self.edge_index(a, b)
        if index is None:
            raise ValueError(f"节点{a}与{b}不是相邻道路")
        state = Occupancy(state)
        if self.edges[index] != state:
            self.edges[index] = state
            self.revision += 1

    def set_node(self, node, state):
        index, state = int(node), Occupancy(state)
        if self.nodes[index] != state:
            self.nodes[index] = state
            self.revision += 1


@dataclass(frozen=True)
class PlanStep:
    """兼容单边查询的结果；路径选择本身与车头朝向无关。"""

    next_node: Node
    travel_heading: Heading
    scan_heading: Heading
    end_heading: Heading
    edge_index: int
    edge_state: Occupancy
    distance_mm: int


class RoutePlanner:
    """基于地图节点和行进方向的Dijkstra；不使用车头朝向选路。"""

    CENTRAL_EDGES = {2, 3, 8, 9}

    def __init__(self, graph):
        self.graph = graph

    @staticmethod
    def _step_distance(search_start, node, other, goal, b_docked):
        """B服务位在B节点北侧100mm；只计入真正进出B服务位的代价。"""
        if (other == Node.B and goal == Node.B) or (
            node == Node.B and node == search_start and b_docked
        ):
            if Node.E in (node, other):
                return M.EDGE_LENGTH_MM + round(M.B_DOCK_MM)
            return round(math.hypot(M.EDGE_LENGTH_MM, M.B_DOCK_MM))
        index = RouteGraph.edge_index(node, other)
        return M.EDGE_LENGTHS_MM[index]

    def plan(self, start_node, goal, b_docked=False):
        """返回包含起终点的最优节点路径。

        代价依次比较总距离、未知边数、地图折线次数、非中心道路数和跳数。
        ``last_direction``只用于偏好更少折线、便于合并成长路段，并不是车头
        朝向，因此全向移动能力不会被错误限制。
        """
        start_node, goal = Node(start_node), Node(goal)
        if start_node == goal:
            return (start_node,)
        if self.graph.nodes[int(goal)] == Occupancy.BLOCKED:
            raise RuntimeError(f"目标节点{goal.name}不可达")

        start_state = (start_node, -1)
        start_cost = (0, 0, 0, 0, 0)
        best = {start_state: (start_cost, (int(start_node),))}
        queue = [(start_cost, (int(start_node),), int(start_node), -1)]
        goal_item = None

        while queue:
            cost, raw_path, raw_node, raw_last = heapq.heappop(queue)
            state = (Node(raw_node), raw_last)
            if best.get(state) != (cost, raw_path):
                continue
            node = Node(raw_node)
            if node == goal:
                goal_item = (cost, raw_path)
                break
            for edge_index, (left, right) in enumerate(M.EDGES):
                edge_state = self.graph.edges[edge_index]
                if edge_state == Occupancy.BLOCKED or int(node) not in (left, right):
                    continue
                other = Node(right if int(node) == left else left)
                if self.graph.nodes[int(other)] == Occupancy.BLOCKED:
                    continue
                travel = RouteGraph.direction(node, other)
                candidate = (
                    cost[0]
                    + self._step_distance(
                        start_node, node, other, goal, b_docked
                    ),
                    cost[1] + int(edge_state == Occupancy.UNKNOWN),
                    cost[2] + int(raw_last >= 0 and raw_last != int(travel)),
                    cost[3] + int(edge_index not in self.CENTRAL_EDGES),
                    cost[4] + 1,
                )
                path = raw_path + (int(other),)
                next_state = (other, int(travel))
                previous = best.get(next_state)
                if previous is not None and (candidate, path) >= previous:
                    continue
                best[next_state] = (candidate, path)
                heapq.heappush(
                    queue, (candidate, path, int(other), int(travel))
                )

        if goal_item is None:
            raise RuntimeError(
                f"从{start_node.name}到{goal.name}没有可通行路线"
            )
        return tuple(Node(value) for value in goal_item[1])

    def next_step(
        self,
        start_node,
        start_heading,
        goal,
        goal_heading,
        scan_suppressed=False,
        b_docked=False,
    ):
        """返回最优路径第一边；保留旧接口供诊断脚本和测试使用。"""
        del scan_suppressed
        start_node, start_heading = Node(start_node), Heading(start_heading)
        goal, goal_heading = Node(goal), Heading(goal_heading)
        path = self.plan(start_node, goal, b_docked=b_docked)
        if len(path) == 1:
            return None
        other = path[1]
        travel = RouteGraph.direction(start_node, other)
        relative = (int(travel) - int(start_heading)) % 4
        scan_heading = travel if relative == 1 else start_heading
        edge_index = RouteGraph.edge_index(start_node, other)
        return PlanStep(
            next_node=other,
            travel_heading=travel,
            scan_heading=scan_heading,
            end_heading=goal_heading if other == goal else start_heading,
            edge_index=edge_index,
            edge_state=self.graph.edges[edge_index],
            distance_mm=self._step_distance(
                start_node, start_node, other, goal, b_docked
            ),
        )


@dataclass(frozen=True)
class TurnForScan:
    new_heading: Heading
    yaw_deg: int


@dataclass(frozen=True)
class ScanAction:
    node: Node
    map_direction: Heading
    body_heading: Heading
    channel: SensorChannel
    map_revision: int


@dataclass(frozen=True)
class MoveAction:
    start: Node
    end: Node
    dx_mm: int
    dy_mm: int
    dyaw_deg: int
    end_heading: Heading
    edge_index: int
    traversed_nodes: tuple
    edge_indices: tuple


@dataclass(frozen=True)
class Arrived:
    node: Node
    heading: Heading


class NavigationController:
    """全向底盘单步决策器；串口发送和等待由AvoidanceDriver负责。"""

    def __init__(self, graph, start_node, start_heading, obstacle_ledger):
        self.graph = graph
        self.planner = RoutePlanner(graph)
        self.current_node = Node(start_node)
        self.heading = Heading(start_heading)
        self.b_docked = False
        self.obstacles = obstacle_ledger
        self.local_east_mm = 0.0
        self.local_north_mm = 0.0

    def record_local_alignment(self, right_mm, forward_mm):
        """登记已收到ACK的视觉纠偏位移，供下一段路线一次性补偿。"""
        east, north = body_to_map(right_mm, forward_mm, self.heading)
        self.local_east_mm += east
        self.local_north_mm += north

    def _scan_action(self, travel):
        relative = (int(travel) - int(self.heading)) % 4
        channel = {
            0: SensorChannel.FRONT,
            2: SensorChannel.REAR,
            3: SensorChannel.LEFT,
        }.get(relative)
        if channel is None:
            return TurnForScan(travel, turn_yaw_deg(self.heading, travel))
        return ScanAction(
            node=self.current_node,
            map_direction=travel,
            body_heading=self.heading,
            channel=channel,
            map_revision=self.graph.revision,
        )

    def _straight_run(self, path):
        """从规划路径首边开始，最多合并两条同方向道路。"""
        first_direction = RouteGraph.direction(path[0], path[1])
        nodes = [path[1]]
        edge_indices = [RouteGraph.edge_index(path[0], path[1])]
        for index in range(1, min(len(path) - 1, M.MAX_MERGED_EDGES)):
            left, right = path[index], path[index + 1]
            edge_index = RouteGraph.edge_index(left, right)
            if RouteGraph.direction(left, right) != first_direction:
                break
            if self.graph.nodes[int(right)] == Occupancy.BLOCKED:
                break
            edge_state = self.graph.edges[edge_index]
            if edge_state == Occupancy.BLOCKED:
                break
            if not self.obstacles.scan_suppressed and edge_state != Occupancy.CLEAR:
                break
            nodes.append(right)
            edge_indices.append(edge_index)
        return first_direction, tuple(nodes), tuple(edge_indices)

    def propose(self, target, required_heading):
        target, required_heading = Node(target), Heading(required_heading)
        if self.current_node == target and self.heading == required_heading:
            return Arrived(self.current_node, self.heading)
        if self.current_node == target:
            return TurnForScan(
                required_heading,
                turn_yaw_deg(self.heading, required_heading),
            )

        path = self.planner.plan(
            self.current_node, target, b_docked=self.b_docked
        )
        first_direction = RouteGraph.direction(path[0], path[1])
        first_edge = RouteGraph.edge_index(path[0], path[1])
        if (
            self.graph.edges[first_edge] == Occupancy.UNKNOWN
            and not self.obstacles.scan_suppressed
        ):
            return self._scan_action(first_direction)

        _travel, run_nodes, edge_indices = self._straight_run(path)
        run_end = run_nodes[-1]

        east = north = 0.0
        passed = self.current_node
        for following, edge_index in zip(run_nodes, edge_indices):
            direction = RouteGraph.direction(passed, following)
            length = M.EDGE_LENGTHS_MM[edge_index]
            if direction == Heading.NORTH:
                north += length
            elif direction == Heading.EAST:
                east += length
            elif direction == Heading.SOUTH:
                north -= length
            else:
                east -= length
            passed = following

        # B_DOCK_MM只描述B服务点相对B道路中心向北100mm。经过B继续长直线
        # 时不加偏移；只有真正进B服务位或从该服务位离开时才应用。
        if self.current_node == Node.B and self.b_docked:
            north -= M.B_DOCK_MM
        if run_end == Node.B and target == Node.B:
            north += M.B_DOCK_MM

        # 从视觉纠偏后的实际位置出发，首个离场动作反向抵消累计底盘偏移。
        east -= self.local_east_mm
        north -= self.local_north_mm
        dx, dy = map_to_body(east, north, self.heading)

        if run_end == target:
            end_heading = required_heading
        else:
            # 若下一条边仍需扫描，移动过程中同时把前探头转向下一道路。
            next_index = len(run_nodes)
            next_edge = RouteGraph.edge_index(path[next_index], path[next_index + 1])
            if (
                not self.obstacles.scan_suppressed
                and self.graph.edges[next_edge] == Occupancy.UNKNOWN
            ):
                end_heading = RouteGraph.direction(
                    path[next_index], path[next_index + 1]
                )
            else:
                end_heading = self.heading

        return MoveAction(
            start=self.current_node,
            end=run_end,
            dx_mm=round(dx),
            dy_mm=round(dy),
            dyaw_deg=turn_yaw_deg(self.heading, end_heading),
            end_heading=end_heading,
            edge_index=edge_indices[0],
            traversed_nodes=run_nodes,
            edge_indices=edge_indices,
        )

    def complete_turn(self, action):
        self.heading = Heading(action.new_heading)

    def complete_move(self, action, final_target):
        if action.start != self.current_node:
            raise RuntimeError("移动完成事件与当前节点不一致")
        passed = action.start
        for following in action.traversed_nodes:
            if RouteGraph.direction(passed, following) is None:
                raise RuntimeError("移动完成事件包含不相邻的经过节点")
            self.graph.set_edge(passed, following, Occupancy.CLEAR)
            self.graph.set_node(following, Occupancy.CLEAR)
            passed = following
        if passed != action.end:
            raise RuntimeError("移动完成事件的终点与经过节点不一致")
        self.current_node = Node(action.end)
        self.heading = Heading(action.end_heading)
        self.b_docked = self.current_node == Node.B and Node(final_target) == Node.B
        # 只有收到本条move_v的0x0011后才清零，失败/超时不会丢掉补偿量。
        self.local_east_mm = 0.0
        self.local_north_mm = 0.0
