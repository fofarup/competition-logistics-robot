#!/usr/bin/env python3
"""用下置相机和 ``models/best.engine`` 实时显示物料检测结果。

该工具复用项目 TensorRT 后端，不依赖 PyTorch、Ultralytics 或 Conda；不会
打开串口，也不会发送底盘、机械臂和夹爪命令。按 Q 或 Esc 退出窗口。
"""
import argparse
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import cv2

import config.settings as C
from src.calibration import Calibration
from src.camera import Camera
from src.detector import YOLOBackend


DEFAULT_MODEL = C.MODEL_PATH
WINDOW_NAME = "models/best.engine - down camera (Q/ESC to quit)"

BOX_COLORS = (
    (0, 0, 0), (0, 0, 255), (0, 255, 0), (255, 0, 0), (0, 255, 255),
    (255, 255, 0), (80, 80, 80), (255, 0, 255), (180, 0, 255), (255, 120, 0),
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="下置相机 models/best.engine 实时检测"
    )
    parser.add_argument(
        "--model", default=str(DEFAULT_MODEL), help="TensorRT .engine模型"
    )
    parser.add_argument("--camera", default=C.ARM_CAMERA_DEVICE, help="下置相机")
    parser.add_argument("--width", type=int, default=C.CAMERA_WIDTH)
    parser.add_argument("--height", type=int, default=C.CAMERA_HEIGHT)
    return parser.parse_args()


def draw_detection(frame, detection):
    """在原图上绘制一个检测框、类别名和置信度。"""
    height, width = frame.shape[:2]
    x1, y1, x2, y2 = (round(value) for value in detection.xyxy)
    x1, x2 = sorted((max(0, min(width - 1, x1)), max(0, min(width - 1, x2))))
    y1, y2 = sorted((max(0, min(height - 1, y1)), max(0, min(height - 1, y2))))
    color = BOX_COLORS[detection.cls_id % len(BOX_COLORS)]
    label = f"{detection.cls} {detection.conf:.2f}"
    cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
    (text_width, text_height), baseline = cv2.getTextSize(
        label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2
    )
    label_top = max(0, y1 - text_height - baseline - 6)
    cv2.rectangle(
        frame,
        (x1, label_top),
        (min(width - 1, x1 + text_width + 8), y1),
        color,
        -1,
    )
    cv2.putText(
        frame,
        label,
        (x1 + 4, max(text_height + 1, y1 - baseline - 3)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )


def detection_summary(detections):
    if not detections:
        return "未检测到目标"
    return "，".join(f"{item.cls}:{item.conf:.2f}" for item in detections)


def main():
    args = parse_args()
    backend = None
    camera = None
    try:
        print(f"加载TensorRT模型: {args.model}")
        backend = YOLOBackend(args.model)
        calibration = Calibration.load(C.CALIBRATION_PATH)
        camera = Camera(
            args.camera,
            args.width,
            args.height,
            calibration=calibration,
            undistort_alpha=C.UNDISTORT_ALPHA,
        )
        camera.open()
        print(f"下置相机已打开: {args.camera}")
        print(f"整帧去畸变已启用: {C.CALIBRATION_PATH}")
        print("实时检测已开始；按 Q 或 Esc 退出")

        last_frame_id = None
        last_log_at = 0.0
        fps = 0.0
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
        while True:
            frame_id, frame = camera.read_latest(
                timeout=2.0, after_id=last_frame_id, with_id=True
            )
            if frame is None:
                print("等待下置相机新画面……")
                continue
            last_frame_id = frame_id

            started = time.perf_counter()
            detections = backend.infer(frame)
            elapsed = max(time.perf_counter() - started, 1e-6)
            instant_fps = 1.0 / elapsed
            fps = instant_fps if fps == 0 else 0.85 * fps + 0.15 * instant_fps

            annotated = frame.copy()
            for detection in detections:
                draw_detection(annotated, detection)
            cv2.putText(
                annotated,
                f"FPS {fps:.1f} | detections {len(detections)}",
                (16, 32),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )
            cv2.imshow(WINDOW_NAME, annotated)

            now = time.monotonic()
            if now - last_log_at >= 0.5:
                print(f"frame={frame_id}: {detection_summary(detections)}")
                last_log_at = now

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                break
        return 0
    finally:
        if camera is not None:
            camera.close()
        if backend is not None:
            backend.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        print(f"实时物料检测启动失败: {exc}", file=sys.stderr)
        raise SystemExit(1)
