#!/usr/bin/env python3
"""只打开侧边相机扫码并显示解析结果，不连接串口、不执行动作。"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config.settings as C
from src.qr_scanner import QRScanner


def main():
    parser = argparse.ArgumentParser(description="侧边相机二维码只读检查")
    parser.add_argument("--camera", default=C.SCAN_CAMERA_DEVICE)
    parser.add_argument("--timeout", type=float, default=C.QR_SCAN_TIMEOUT_S)
    args = parser.parse_args()
    task = QRScanner(args.camera).scan(args.timeout)
    print(f"任务码: {task.code}")
    print(f"来源: {'超时默认任务' if task.fallback else '二维码'}")
    for cycle_number in (1, 2):
        batch = task.batch(cycle_number)
        colors = "、".join(batch.color_names)
        rings = "、".join(str(item) for item in batch.ring_positions)
        print(f"第{cycle_number}批颜色顺序: {colors}")
        print(f"第{cycle_number}批圆环位置: {rings}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
