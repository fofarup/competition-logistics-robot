#!/usr/bin/env python3
"""交互输入三种颜色，立即执行原料盘纠偏和逐颗抓放专项测试。

颜色编号：1红、2黄、3蓝、4绿、5黑、6浅蓝。三个编号必须互不重复。
例如输入123后，严格执行“红色抓到车载盘1并放好，再抓黄色到车载盘2，
最后抓蓝色到车载盘3”。本入口不等待0x0020；共同视觉、动作坐标和回执
控制全部复用main_objects.py及src中的正式封装。
"""
import argparse
import re
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import config.settings as C
from main_objects import run


COLOR_HELP = "1红色、2黄色、3蓝色、4绿色、5黑色、6浅蓝色"


def validate_colors(value):
    """返回规范化的三位颜色码；格式或重复颜色均拒绝。"""
    colors = re.sub(r"\s+", "", str(value))
    if not re.fullmatch(r"[1-6]{3}", colors):
        raise ValueError("必须输入恰好三位1~6，例如123或156")
    if len(set(colors)) != 3:
        raise ValueError("三个物料编号不能重复")
    return colors


def prompt_colors():
    """交互输入直到得到三个合法且不重复的颜色编号。"""
    print(f"物料编号规则：{COLOR_HELP}")
    while True:
        try:
            return validate_colors(input("请输入三颗物料的抓取顺序："))
        except ValueError as exc:
            print(f"输入无效：{exc}，请重新输入。")


def parse_args():
    parser = argparse.ArgumentParser(
        description="输入三种颜色，立即纠偏并逐颗抓到车载物料盘1/2/3"
    )
    parser.add_argument(
        "--colors",
        help="可选：直接提供三位不重复颜色码；省略时在终端交互输入",
    )
    parser.add_argument("--port", default=C.SERIAL_PORT)
    parser.add_argument("--camera", default=C.CAMERA_DEVICE)
    parser.add_argument("--model", default=str(C.MODEL_PATH))
    parser.add_argument("--web-port", type=int, default=C.WEB_PORT)
    parser.add_argument("--no-web", action="store_true", help="禁用实时网页画面")
    parser.add_argument(
        "--no-display", action="store_true", help="不自动打开本机相机预览窗口"
    )
    args = parser.parse_args()
    if args.colors is None:
        args.colors = prompt_colors()
    else:
        try:
            args.colors = validate_colors(args.colors)
        except ValueError as exc:
            parser.error(str(exc))
    # run()只读取这些公共字段；本入口固定为不等待一键启动。
    args.skip_start = True
    return args

def main():
    args = parse_args()
    print(f"确认抓取顺序：{args.colors}；输入完成后立即执行，不等待0x0020。")
    return run(args, wait_for_start=False)


if __name__ == "__main__":
    raise SystemExit(main())
