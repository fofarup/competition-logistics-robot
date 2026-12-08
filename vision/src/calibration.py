"""下置相机内参和整帧去畸变。

下置相机的所有业务消费者必须先使用 :class:`FrameUndistorter` 处理整幅
画面，再做 YOLO、圆环检测、中心精化或网页预览。这样各模块看到的是同一
坐标系，也不会出现“只修正中心点、检测算法仍处理畸变原图”的混合状态。
"""
from pathlib import Path

import cv2
import numpy as np
import yaml


class Calibration:
    def __init__(self, data):
        self.fx = float(data["fx"])
        self.fy = float(data["fy"])
        self.cx = float(data["cx"])
        self.cy = float(data["cy"])
        self.dist = tuple(float(v) for v in data["dist"])
        # 标定文件对应的原始图像尺寸。旧标定文件没有这两个字段时仍兼容
        # 项目既有的 1280x720 标定，但新文件应明确写出尺寸。
        self.image_width = int(data.get("image_width", 1280))
        self.image_height = int(data.get("image_height", 720))

    @classmethod
    def load(cls, path):
        path = Path(path)
        if not path.is_file():
            raise FileNotFoundError(f"相机标定文件不存在: {path}")
        return cls(yaml.safe_load(path.read_text(encoding="utf-8")))

    def scaled_camera_matrix(self, width, height):
        """按实际采集分辨率缩放标定内参矩阵。"""
        scale_x = float(width) / float(self.image_width)
        scale_y = float(height) / float(self.image_height)
        return np.array(
            [
                [self.fx * scale_x, 0.0, self.cx * scale_x],
                [0.0, self.fy * scale_y, self.cy * scale_y],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )

    def corrected_camera_matrix(self, width, height, alpha=None):
        """返回整帧去畸变后使用的新相机矩阵。

        alpha=None 时保留标定矩阵的焦距和光心，因此不会额外改变现有的
        像素/mm 比例；显式传入0~1仅供录像工具调整黑边和视野。
        """
        size = (int(width), int(height))
        matrix = self.scaled_camera_matrix(*size)
        if alpha is None:
            return matrix
        corrected, _ = cv2.getOptimalNewCameraMatrix(
            matrix,
            np.asarray(self.dist, dtype=np.float64),
            size,
            float(alpha),
            size,
        )
        return corrected

    def principal_point(self, width=0, height=0, alpha=None):
        """返回去畸变画面中的光心，而不是简单使用画面几何中心。"""
        if width <= 0 or height <= 0:
            return self.cx, self.cy
        matrix = self.corrected_camera_matrix(width, height, alpha)
        return float(matrix[0, 2]), float(matrix[1, 2])

class FrameUndistorter:
    """缓存 OpenCV 映射表，对同一分辨率的下置相机帧做整帧去畸变。"""

    def __init__(self, calibration, width, height, alpha=None):
        self.calibration = calibration
        self.width = int(width)
        self.height = int(height)
        self.alpha = None if alpha is None else float(alpha)
        if self.width <= 0 or self.height <= 0:
            raise ValueError("去畸变图像宽高必须大于0")
        if self.alpha is not None and not 0.0 <= self.alpha <= 1.0:
            raise ValueError("去畸变 alpha 必须在0到1之间")

        size = (self.width, self.height)
        camera_matrix = calibration.scaled_camera_matrix(*size)
        self.new_camera_matrix = calibration.corrected_camera_matrix(
            *size, self.alpha
        )
        self.map_x, self.map_y = cv2.initUndistortRectifyMap(
            camera_matrix,
            np.asarray(calibration.dist, dtype=np.float64),
            None,
            self.new_camera_matrix,
            size,
            cv2.CV_32FC1,
        )

    @property
    def principal_point(self):
        return (
            float(self.new_camera_matrix[0, 2]),
            float(self.new_camera_matrix[1, 2]),
        )

    def apply(self, frame):
        """返回与输入同尺寸的去畸变画面。"""
        if frame is None or frame.shape[:2] != (self.height, self.width):
            raise ValueError(
                f"去畸变帧尺寸应为{self.width}x{self.height}，"
                f"实际为{None if frame is None else frame.shape[1::-1]}"
            )
        return cv2.remap(
            frame,
            self.map_x,
            self.map_y,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
        )
