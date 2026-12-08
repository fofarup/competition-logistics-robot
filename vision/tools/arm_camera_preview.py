#!/usr/bin/env python3
"""机械臂相机纯预览；不连接串口，不执行机器人动作，不录像。"""
import sys
from pathlib import Path
import cv2
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import config.settings as C


def main():
    capture = cv2.VideoCapture(C.ARM_CAMERA_DEVICE, cv2.CAP_V4L2)
    title = "Arm Camera - Preview Only (Q to close)"
    try:
        if not capture.isOpened():
            raise RuntimeError("无法打开机械臂相机，检查是否被其他程序占用")
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, C.CAMERA_WIDTH)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, C.CAMERA_HEIGHT)
        cv2.namedWindow(title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(title, 800, 450)
        first = True
        while True:
            ok, frame = capture.read()
            if not ok:
                raise RuntimeError("相机读取失败")
            if first:
                print(f"Preview active: {frame.shape[1]}x{frame.shape[0]}", flush=True)
                first = False
            cv2.imshow(title, frame)
            if cv2.waitKey(1) & 0xff in (27, ord('q')):
                break
            if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        capture.release()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
