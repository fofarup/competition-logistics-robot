#!/usr/bin/env python3
"""不连接硬件，按给定任务码打印全部底盘和机械臂动作。"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config.settings as C
from src.motion import MotionController
from src.task import parse_task_code
from src.workflows import Workflows


class PrintLink:
    def send_and_wait(self, send, ack, timeout, label, **_kwargs):
        send()
        print(f"     [模拟完成回执 0x{ack:04X}] {label}")

    @staticmethod
    def move_v(x, y, z):
        pass

    @staticmethod
    def move_a(x, y, z):
        pass

    @staticmethod
    def gripper(x, y, z):
        pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task", default=C.DEFAULT_TASK_CODE)
    args = parser.parse_args()
    task = parse_task_code(args.task)
    motion = MotionController(PrintLink())
    workflows = Workflows(motion)
    motion.drive_path(C.START_TO_SCAN, "前往扫码区")
    print(f"== 模拟扫码结果: {task.code} ==")
    for cycle_number, raw_entry_path in enumerate(C.RAW_ENTRY_PATHS, 1):
        prefix = f"第{cycle_number}轮"
        batch = task.batch(cycle_number)
        motion.drive_path(raw_entry_path, f"{prefix}前往原料区")
        workflows.move_to_observe(f"{prefix}原料区观察位")
        workflows.move_to_raw_color_observe(f"{prefix}颜色抓取观察位")
        for item_index, color_code in enumerate(batch.colors, 1):
            workflows.pick_aligned_raw_to_carrier(
                C.STAGE1_RAW_COLOR_OBSERVE,
                cycle_number,
                item_index,
                color_code,
            )
        motion.drive_path(C.RAW_TO_ROUGH, f"{prefix}前往粗加工区")
        workflows.move_to_observe(f"{prefix}粗加工观察位")
        workflows.rough_process(batch, cycle_number)
        motion.drive_path(C.ROUGH_TO_FINISH, f"{prefix}前往精加工区")
        workflows.move_to_observe(f"{prefix}精加工观察位")
        workflows.finish_process(cycle_number, batch)
    motion.drive_path(C.FINISH_TO_START, "返回启停区")


if __name__ == "__main__":
    main()
