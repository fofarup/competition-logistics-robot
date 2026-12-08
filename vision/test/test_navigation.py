import math

import pytest

import config.map_config as M

from src.navigation import (
    Arrived,
    Heading,
    MoveAction,
    NavigationController,
    Node,
    Occupancy,
    RouteGraph,
    RoutePlanner,
    ScanAction,
    TurnForScan,
)
from src.obstacle import ObstacleLedger, ScanClass, ScanReport


def test_graph_edges_match_stm32_order_and_neighbors():
    graph = RouteGraph()
    assert graph.edge_index(Node.A, Node.B) == 0
    assert graph.edge_index(Node.F, Node.I) == 11
    assert graph.neighbor(Node.E, Heading.NORTH) == Node.B
    assert graph.neighbor(Node.C, Heading.EAST) is None


def test_planner_reroutes_when_direct_c_f_edge_is_blocked():
    graph = RouteGraph()
    graph.set_edge(Node.C, Node.F, Occupancy.BLOCKED)
    step = RoutePlanner(graph).next_step(
        Node.C, Heading.WEST, Node.F, Heading.SOUTH
    )
    assert step.next_node == Node.B


def test_node_obstacle_blocks_all_paths_through_that_node():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=2)
    revision = graph.revision
    ledger.apply(
        ScanReport(
            Node.B,
            Heading.SOUTH,
            0,
            ScanClass.NODE_BLOCKED,
            650,
            2,
            2,
            revision,
        )
    )
    assert graph.nodes[Node.E] == Occupancy.BLOCKED
    assert ledger.confirmed_count == 1
    step = RoutePlanner(graph).next_step(
        Node.B, Heading.NORTH, Node.H, Heading.SOUTH
    )
    assert step.next_node in {Node.A, Node.C}


def test_edge_then_node_obstacle_is_deduplicated():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=2)
    ledger.apply(
        ScanReport(Node.B, Heading.SOUTH, 0, ScanClass.EDGE_BLOCKED, 420, 2, 2, 0)
    )
    assert ledger.confirmed_count == 1
    graph.set_edge(Node.B, Node.E, Occupancy.UNKNOWN)
    revision = graph.revision
    ledger.apply(
        ScanReport(Node.B, Heading.SOUTH, 0, ScanClass.NODE_BLOCKED, 650, 2, 2, revision)
    )
    assert ledger.confirmed_count == 1
    assert int(Node.E) in ledger.confirmed_nodes


def test_navigation_proposes_scan_before_unknown_edge_then_move_after_clear():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=2)
    nav = NavigationController(graph, Node.C, Heading.WEST, ledger)
    action = nav.propose(Node.F, Heading.SOUTH)
    # C->F位于车头朝西时的左侧，可直接使用左探头。
    assert isinstance(action, ScanAction)
    revision = graph.revision
    ledger.apply(
        ScanReport(Node.C, Heading.SOUTH, action.channel, ScanClass.CLEAR, 900, 2, 2, revision)
    )
    action = nav.propose(Node.F, Heading.SOUTH)
    assert isinstance(action, MoveAction)
    assert (action.dx_mm, action.dy_mm, action.dyaw_deg) == (-850, 0, 90)


def test_right_side_unknown_edge_requires_turn_before_scan():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=2)
    nav = NavigationController(graph, Node.B, Heading.NORTH, ledger)
    action = nav.propose(Node.C, Heading.WEST)
    assert isinstance(action, TurnForScan)
    assert abs(action.yaw_deg) == 90


def test_scan_suppressed_merges_at_most_two_straight_edges():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=0)
    nav = NavigationController(graph, Node.C, Heading.WEST, ledger)

    action = nav.propose(Node.A, Heading.WEST)

    assert isinstance(action, MoveAction)
    assert (action.start, action.end) == (Node.C, Node.A)
    assert action.traversed_nodes == (Node.B, Node.A)
    assert action.edge_indices == (1, 0)
    assert (action.dx_mm, action.dy_mm, action.dyaw_deg) == (0, 1700, 0)
    nav.complete_move(action, Node.A)
    assert graph.edge_state(Node.C, Node.B) is Occupancy.CLEAR
    assert graph.edge_state(Node.B, Node.A) is Occupancy.CLEAR
    assert nav.current_node is Node.A


def test_fc_and_eb_obstacles_choose_and_merge_long_outer_route():
    """F-C与E-B受阻时，C-B-A和D-E-F分别合成长路段。"""
    graph = RouteGraph()
    graph.set_edge(Node.C, Node.F, Occupancy.BLOCKED)
    graph.set_edge(Node.E, Node.B, Occupancy.BLOCKED)
    assert RoutePlanner(graph).plan(Node.C, Node.F) == (
        Node.C,
        Node.B,
        Node.A,
        Node.D,
        Node.E,
        Node.F,
    )
    nav = NavigationController(
        graph, Node.C, Heading.WEST, ObstacleLedger(graph, expected_obstacles=0)
    )

    first = nav.propose(Node.F, Heading.SOUTH)
    assert first.traversed_nodes == (Node.B, Node.A)
    assert (first.dx_mm, first.dy_mm) == (0, 1700)
    nav.complete_move(first, Node.F)

    middle = nav.propose(Node.F, Heading.SOUTH)
    assert middle.traversed_nodes == (Node.D,)
    nav.complete_move(middle, Node.F)

    last = nav.propose(Node.F, Heading.SOUTH)
    assert last.traversed_nodes == (Node.E, Node.F)
    assert (last.dx_mm, last.dy_mm, last.dyaw_deg) == (0, -1700, 90)


def test_b_dock_offset_applies_only_when_b_is_service_target():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=0)

    from_a = NavigationController(graph, Node.A, Heading.NORTH, ledger)
    enter_from_a = from_a.propose(Node.B, Heading.NORTH)
    assert (enter_from_a.dx_mm, enter_from_a.dy_mm) == (850, 100)

    from_e = NavigationController(graph, Node.E, Heading.NORTH, ledger)
    enter_from_e = from_e.propose(Node.B, Heading.NORTH)
    assert (enter_from_e.dx_mm, enter_from_e.dy_mm) == (0, 950)

    # C->B->A只是经过B道路中心，不进入北侧100mm的物料服务位。
    pass_b = NavigationController(graph, Node.C, Heading.WEST, ledger)
    through = pass_b.propose(Node.A, Heading.WEST)
    assert through.traversed_nodes == (Node.B, Node.A)
    assert (through.dx_mm, through.dy_mm) == (0, 1700)


def test_second_straight_edge_must_be_clear_while_scanning_is_active():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=2)
    graph.set_edge(Node.C, Node.B, Occupancy.CLEAR)
    nav = NavigationController(graph, Node.C, Heading.WEST, ledger)

    first_only = nav.propose(Node.A, Heading.WEST)
    assert isinstance(first_only, MoveAction)
    assert first_only.end is Node.B
    assert first_only.traversed_nodes == (Node.B,)

    graph.set_edge(Node.B, Node.A, Occupancy.CLEAR)
    merged = nav.propose(Node.A, Heading.WEST)
    assert isinstance(merged, MoveAction)
    assert merged.end is Node.A
    assert merged.traversed_nodes == (Node.B, Node.A)


def test_stale_scan_result_is_rejected():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=2)
    graph.set_node(Node.B, Occupancy.CLEAR)
    with pytest.raises(RuntimeError, match="过期扫描结果"):
        ledger.apply(
            ScanReport(Node.A, Heading.EAST, 0, ScanClass.CLEAR, 900, 2, 2, 0)
        )


def test_no_obstacle_full_mission_matches_stm32_distance_baseline():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, expected_obstacles=0)
    nav = NavigationController(graph, Node.C, Heading.WEST, ledger)
    mission = [Node.F, Node.B, Node.H, Node.D, Node.B, Node.H, Node.D, Node.C]
    distance = 0.0
    for target in mission:
        required_heading = Heading(M.SERVICE_HEADINGS[int(target)])
        for _ in range(30):
            action = nav.propose(target, required_heading)
            if isinstance(action, Arrived):
                break
            if isinstance(action, TurnForScan):
                nav.complete_turn(action)
            elif isinstance(action, MoveAction):
                distance += math.hypot(action.dx_mm, action.dy_mm)
                nav.complete_move(action, target)
            else:
                raise AssertionError(action)
        else:
            raise AssertionError(f"未能到达{target.name}")
    assert distance == pytest.approx(13811.7, abs=1.0)
    assert (nav.current_node, nav.heading) == (Node.C, Heading.WEST)
