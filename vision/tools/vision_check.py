#!/usr/bin/env python3
"""只看相机和识别结果，不打开串口、不发送任何运动命令。"""
import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config.settings as C
from src.calibration import Calibration
from src.camera import Camera
from src.detector import YOLOBackend
from src.vision import VisionSystem


def main():
    parser = argparse.ArgumentParser(description="new_gc 视觉只读检查")
    parser.add_argument("--frames", type=int, default=50)
    parser.add_argument("--camera", default=C.CAMERA_DEVICE)
    parser.add_argument("--model", default=str(C.MODEL_PATH))
    args = parser.parse_args()

    calibration = Calibration.load(C.CALIBRATION_PATH)
    backend = YOLOBackend(args.model)
    camera = Camera(
        args.camera,
        C.CAMERA_WIDTH,
        C.CAMERA_HEIGHT,
        calibration=calibration,
        undistort_alpha=C.UNDISTORT_ALPHA,
    )
    camera.open()
    vision = VisionSystem(backend, calibration)
    try:
        for _ in range(args.frames):
            frame = camera.read_latest()
            if frame is None:
                print("未取得画面")
                continue
            material = vision.select_bottom_material(frame)
            circle2 = vision.select_circle2(frame)
            stack_material = vision.select_middle_material(frame)
            print(
                "bottom_material=",
                None if material is None else (material.class_id, material.cx, material.cy),
                " circle2=",
                None if circle2 is None else (circle2.cx, circle2.cy),
                " stack_middle=",
                None
                if stack_material is None
                else (stack_material.class_id, stack_material.cx, stack_material.cy),
            )
            time.sleep(0.05)
    finally:
        camera.close()
        backend.close()


if __name__ == "__main__":
    main()
