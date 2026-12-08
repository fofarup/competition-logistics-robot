import numpy as np

from src.calibration import Calibration, FrameUndistorter


def calibration(dist=None):
    return Calibration(
        {
            "image_width": 8,
            "image_height": 6,
            "fx": 5.0,
            "fy": 5.0,
            "cx": 4.0,
            "cy": 3.0,
            "dist": dist or [0.0, 0.0, 0.0, 0.0, 0.0],
        }
    )


def test_scaled_camera_matrix_tracks_actual_resolution():
    matrix = calibration().scaled_camera_matrix(16, 12)
    assert matrix[0, 0] == 10.0
    assert matrix[1, 1] == 10.0
    assert matrix[0, 2] == 8.0
    assert matrix[1, 2] == 6.0


def test_frame_undistorter_keeps_frame_dimensions():
    frame = np.full((6, 8, 3), 127, np.uint8)
    corrected = FrameUndistorter(calibration(), 8, 6).apply(frame)
    assert corrected.shape == frame.shape

