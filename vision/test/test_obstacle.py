from src.navigation import Heading, Node, RouteGraph, SensorChannel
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


def sample(status, distance, sequence):
    return SensorSample(status, distance, sequence, sequence * 100)


def test_two_matching_new_samples_form_edge_blocked_majority():
    category, distance = classify_samples(
        [
            sample(SampleStatus.VALID, 420, 1),
            sample(SampleStatus.VALID, 430, 2),
            sample(SampleStatus.VALID, 900, 3),
        ]
    )
    assert category == ScanClass.EDGE_BLOCKED
    assert distance == 425


def test_duplicate_sensor_sequence_does_not_count_twice():
    category, _ = classify_samples(
        [
            sample(SampleStatus.VALID, 420, 1),
            sample(SampleStatus.VALID, 420, 1),
        ]
    )
    assert category == ScanClass.AMBIGUOUS


def test_no_echo_is_clear_like_lower_controller_route_classifier():
    category, _ = classify_samples(
        [
            sample(SampleStatus.NO_ECHO, 0, 1),
            sample(SampleStatus.NO_ECHO, 0, 2),
        ]
    )
    assert category == ScanClass.CLEAR


def test_invalid_sensor_status_is_ambiguous_like_lower_controller():
    category, _ = classify_samples(
        [
            sample(SampleStatus.TIMEOUT, 0, 1),
            sample(SampleStatus.STUCK_HIGH, 0, 2),
            sample(SampleStatus.NOT_READY, 0, 3),
        ]
    )
    assert category == ScanClass.AMBIGUOUS


def test_outer_wall_echo_is_detected_by_map_geometry():
    assert is_boundary_echo(
        Node.A, Heading.NORTH, SensorChannel.FRONT, 200
    )


def test_uncertain_scan_closes_edge_without_confirming_obstacle():
    graph = RouteGraph()
    ledger = ObstacleLedger(graph, 2)
    ledger.apply(
        ScanReport(
            Node.A,
            Heading.EAST,
            SensorChannel.FRONT,
            ScanClass.AMBIGUOUS,
            525,
            1,
            3,
            0,
        )
    )
    assert ledger.confirmed_count == 0
    assert not ledger.scan_suppressed
    assert graph.edge_state(Node.A, Node.B).name == "BLOCKED"


def test_b_dock_distance_compensation_matches_lower_controller():
    assert adjust_b_dock_distance(Node.B, Heading.SOUTH, 650, True) == 550
    assert adjust_b_dock_distance(Node.B, Heading.NORTH, 650, True) == 750
    assert adjust_b_dock_distance(Node.B, Heading.EAST, 650, True) == 650
    assert adjust_b_dock_distance(Node.E, Heading.SOUTH, 650, True) == 650
    assert adjust_b_dock_distance(Node.B, Heading.SOUTH, 650, False) == 650
