import numpy as np

from src.ring_detector import RingCheck1Detector
import src.ring_detector as ring_detector_module


def test_ring_detector_calls_ring_check1_analyze_and_maps_results(monkeypatch):
    frame = np.zeros((720, 1280, 3), dtype=np.uint8)
    called = {}

    def fake_analyze(received_frame, config):
        called["frame"] = received_frame
        called["config"] = config
        return (
            [
                ((300, 360), (100, 70, 2), None, 3, 500, "1", None, 0.91),
                ((640, 350), (110, 72, 1), None, 3, 510, "2", None, 0.00),
                ((980, 360), (105, 71, 0), None, 3, 505, "3", None, 0.88),
            ],
            [],
            received_frame,
        )

    monkeypatch.setattr(ring_detector_module.ring_check1, "analyze", fake_analyze)
    rings = RingCheck1Detector().detect(frame)

    assert called["frame"] is frame
    assert called["config"].no_order_recovery is False
    assert set(rings) == {1, 2, 3}
    assert rings[2].center == (640.0, 350.0)
    assert rings[2].outer == (110.0, 72.0, 1.0)
    assert rings[2].confidence == 0.0
