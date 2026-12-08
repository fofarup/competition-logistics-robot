from pathlib import Path
from types import SimpleNamespace

import config.map_config as M
import main1
from src.navigation import Heading, Node, RouteGraph


def test_full_route_matches_two_complete_chassis_cycles():
    assert main1.TEST_ROUTES["full"] == (
        "TO_SCAN",
        "TO_RAW",
        "TO_ROUGH",
        "TO_FINISH",
        "TO_RAW",
        "TO_ROUGH",
        "TO_FINISH",
    )


def test_short_avoidance_test_only_runs_entry_navigation_and_return(monkeypatch):
    events = []

    class FakeLink:
        def __init__(self, port, baudrate, trace=False):
            events.append(("open", port, baudrate, trace))

        def negotiate_v2(self, timeout):
            events.append(("hello", timeout))
            return SimpleNamespace(
                protocol_version=2,
                capability_version=2,
                feature_mask=1,
            )

        def close(self):
            events.append(("close",))

    class FakeMotion:
        def __init__(self, link):
            self.link = link

        def drive(self, x, y, z, label):
            events.append(("entry", x, y, z, label))

    class FakeDriver:
        def __init__(self, link, motion):
            self.graph = RouteGraph()
            self.ledger = SimpleNamespace(
                confirmed_nodes=set(), confirmed_edges={0}, confirmed_count=1
            )
            self.navigator = None
            self.capabilities = None

        def activate_after_entry(self, start_area):
            events.append(("activate", start_area))
            self.navigator = SimpleNamespace(
                current_node=Node.C, heading=Heading.WEST
            )

        def target(self, key):
            raw_node, raw_heading = M.TRANSIT_TARGETS[key]
            if raw_node is None:
                raw_node = Node.C
            return Node(raw_node), Heading(raw_heading)

        def drive_to(self, node, heading, label):
            events.append(("drive", node.name, heading.name, label))
            self.navigator.current_node = node
            self.navigator.heading = heading

        def return_to_parking(self):
            events.append(("parking",))

    args = SimpleNamespace(
        port="fake",
        route="short",
        skip_start=True,
        start_area=1,
        min_obstacles=1,
        handshake_attempts=1,
        trace=False,
        report=Path("unused.json"),
    )
    reports = []
    monkeypatch.setattr(main1, "parse_args", lambda: args)
    monkeypatch.setattr(main1, "Link", FakeLink)
    monkeypatch.setattr(main1, "MotionController", FakeMotion)
    monkeypatch.setattr(main1, "AvoidanceDriver", FakeDriver)
    monkeypatch.setattr(main1, "write_report", lambda _path, data: reports.append(data))

    assert main1.main() == 0
    assert [event[0] for event in events] == [
        "open",
        "entry",
        "hello",
        "activate",
        "drive",
        "drive",
        "parking",
        "close",
    ]
    assert reports[0]["result"] == "PASS"
    assert reports[0]["visited_targets"] == ["TO_SCAN", "RETURN_START"]


def test_skip_start_requires_explicit_start_area(monkeypatch):
    monkeypatch.setattr(
        "sys.argv", ["main1.py", "--skip-start"]
    )
    try:
        main1.parse_args()
    except SystemExit as exc:
        assert exc.code == 2
    else:
        raise AssertionError("缺少start-area时必须拒绝运行")
