import threading
import time

import numpy as np

import src.camera as camera_module
from src.camera import Camera


def test_read_latest_waits_for_strictly_new_frame():
    camera = Camera(0)
    with camera._lock:
        camera._frame = np.zeros((2, 2, 3), np.uint8)
        camera._frame_id = 1

    def publish_new_frame():
        time.sleep(0.03)
        with camera._lock:
            camera._frame = np.ones((2, 2, 3), np.uint8)
            camera._frame_id = 2

    worker = threading.Thread(target=publish_new_frame)
    worker.start()
    frame_id, frame = camera.read_latest(
        timeout=0.2, after_id=1, with_id=True
    )
    worker.join()
    assert frame_id == 2
    assert frame.min() == 1


def test_wait_ready_requires_multiple_new_frames():
    camera = Camera(0)
    with camera._lock:
        camera._frame = np.zeros((2, 2, 3), np.uint8)
        camera._frame_id = 1

    def publish_new_frames():
        for frame_id in (2, 3):
            time.sleep(0.02)
            with camera._lock:
                camera._frame = np.full((2, 2, 3), frame_id, np.uint8)
                camera._frame_id = frame_id

    worker = threading.Thread(target=publish_new_frames)
    worker.start()
    assert camera.wait_ready(timeout=0.2, min_new_frames=3) == 3
    worker.join()


def test_down_camera_corrects_frame_before_publishing(monkeypatch):
    calls = []

    class FakeUndistorter:
        def __init__(self, calibration, width, height, alpha):
            self.width = width
            self.height = height
            calls.append((calibration, width, height, alpha))

        def apply(self, frame):
            return frame + 7

    calibration = object()
    monkeypatch.setattr(camera_module, "FrameUndistorter", FakeUndistorter)
    camera = Camera(0, 4, 3, calibration=calibration, undistort_alpha=0.25)
    corrected = camera._prepare_frame(np.zeros((3, 4, 3), np.uint8))

    assert corrected.min() == 7
    assert calls == [(calibration, 4, 3, 0.25)]


def test_side_camera_without_calibration_keeps_raw_frame():
    camera = Camera(0)
    raw = np.zeros((2, 2, 3), np.uint8)
    assert camera._prepare_frame(raw) is raw
