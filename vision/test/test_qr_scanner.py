import numpy as np

import config.settings as C
from src.qr_scanner import QRScanner


class FakeCamera:
    def __init__(self, _device, _width, _height):
        self.frame_id = 0
        self.closed = False
        self.ready_calls = []

    def open(self):
        pass

    def wait_ready(self, timeout, min_new_frames):
        self.ready_calls.append((timeout, min_new_frames))

    def read_latest(self, **_kwargs):
        self.frame_id += 1
        return self.frame_id, np.zeros((10, 10, 3), np.uint8)

    def close(self):
        self.closed = True


class SequenceDetector:
    def __init__(self, values):
        self.values = iter(values)

    def detectAndDecode(self, _frame):
        try:
            text = next(self.values)
        except StopIteration:
            text = "156+123+516+231"
        return text, None, None


def test_scanner_ignores_invalid_qr_then_returns_valid_task(monkeypatch):
    monkeypatch.setattr(C, "QR_PREVIEW_MIN_VISIBLE_S", 0.0)
    preview_events = []
    scanner = QRScanner(
        "/dev/fake",
        camera_factory=FakeCamera,
        detector=SequenceDetector(["hello", "156+123+516+231"]),
        on_camera_open=lambda camera: preview_events.append(("open", camera)),
        on_camera_close=lambda camera: preview_events.append(("close", camera)),
    )
    task = scanner.scan(timeout=0.2)
    assert task.code == "156+123+516+231"
    assert task.fallback is False
    assert [event for event, _camera in preview_events] == ["open", "close"]
    assert preview_events[0][1] is preview_events[1][1]
    assert preview_events[0][1].ready_calls == [
        (C.CAMERA_WARMUP_TIMEOUT_S, C.CAMERA_WARMUP_FRAMES)
    ]


class BrokenCamera(FakeCamera):
    def open(self):
        raise RuntimeError("camera missing")


def test_scanner_camera_failure_uses_default_without_raising():
    scanner = QRScanner(
        "/dev/missing",
        camera_factory=BrokenCamera,
        detector=SequenceDetector([]),
    )
    task = scanner.scan(timeout=20)
    assert task.code == "123+123+123+123"
    assert task.fallback is True
