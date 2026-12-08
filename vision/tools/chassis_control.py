#!/usr/bin/env python3
"""交互/命令行控制 Nano 底盘的相对位移。

协议方向：+X=右，-X=左，+Y=前，-Y=后，Z=旋转角度。
项目资料没有确认 Z 正负分别对应左转或右转，因此菜单明确称为
“正角旋转”和“负角旋转”，实车确认后再修改显示名称即可。
"""

import argparse
import math
import sys
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import config.settings as C
from src.motion import MotionController
from src.protocol import Link


DIRECTION_ALIASES = {
    "1": "forward", "f": "forward", "w": "forward",
    "forward": "forward", "前": "forward", "前进": "forward",
    "2": "backward", "b": "backward", "s": "backward",
    "backward": "backward", "后": "backward", "后退": "backward",
    "3": "left", "l": "left", "a": "left",
    "left": "left", "左": "left", "左移": "left",
    "4": "right", "r": "right", "d": "right",
    "right": "right", "右": "right", "右移": "right",
    "5": "rotate_positive", "rp": "rotate_positive",
    "rotate_positive": "rotate_positive", "正转": "rotate_positive",
    "正角": "rotate_positive", "正角旋转": "rotate_positive",
    "6": "rotate_negative", "rn": "rotate_negative",
    "rotate_negative": "rotate_negative", "负转": "rotate_negative",
    "负角": "rotate_negative", "负角旋转": "rotate_negative",
    "7": "custom", "c": "custom", "custom": "custom",
    "自定义": "custom",
}

DIRECTION_LABELS = {
    "forward": "前进 (+Y)",
    "backward": "后退 (-Y)",
    "left": "左移 (-X)",
    "right": "右移 (+X)",
    "rotate_positive": "正角旋转 (+Z)",
    "rotate_negative": "负角旋转 (-Z)",
    "custom": "自定义 X/Y/Z",
}


def parse_args():
    parser = argparse.ArgumentParser(
        description="交互控制底盘相对移动",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
        epilog=(
            "示例:\n"
            "  python3 tools/chassis_control.py\n"
            "  python3 tools/chassis_control.py --direction forward --value 100\n"
            "  python3 tools/chassis_control.py --x 100 --y 200 --z 0\n"
            "  python3 tools/chassis_control.py --dry-run --direction left --value 50"
        ),
    )
    parser.add_argument("--port", default=C.SERIAL_PORT, help="底盘串口")
    parser.add_argument("--baudrate", type=int, default=C.SERIAL_BAUDRATE)
    parser.add_argument(
        "--direction",
        help=("方向：forward/backward/left/right/rotate_positive/"
              "rotate_negative/custom，也支持中文和数字1-7"),
    )
    parser.add_argument(
        "--value", type=float,
        help="平移方向时为距离(mm)，旋转方向时为角度",
    )
    parser.add_argument("--x", type=float, help="自定义右(+)/左(-)位移，mm")
    parser.add_argument("--y", type=float, help="自定义前(+)/后(-)位移，mm")
    parser.add_argument("--z", type=float, help="自定义旋转角度")
    parser.add_argument(
        "--max-distance", type=float, default=2000.0,
        help="单条命令允许的最大平移距离(mm)",
    )
    parser.add_argument(
        "--max-angle", type=float, default=360.0,
        help="单条命令允许的最大旋转角绝对值",
    )
    parser.add_argument(
        "--dry-run", action="store_true",
        help="只打印命令，不打开串口、不驱动底盘",
    )
    parser.add_argument(
        "--yes", action="store_true",
        help="单次命令不再询问确认；交互模式仍逐条确认",
    )
    parser.add_argument(
        "--trace", action="store_true",
        help="打印串口收发十六进制数据",
    )
    return parser.parse_args()


def normalize_direction(raw):
    if raw is None:
        return None
    key = str(raw).strip().lower()
    direction = DIRECTION_ALIASES.get(key)
    if direction is None:
        allowed = ", ".join(DIRECTION_LABELS)
        raise ValueError(f"未知方向 {raw!r}，可用方向: {allowed}")
    return direction


def direction_to_xyz(direction, value):
    """把方向和值转换为协议 X/Y/Z，不交换轴、不改变协议定义。"""
    value = abs(float(value))
    if value == 0:
        raise ValueError("距离/角度必须大于 0")
    mapping = {
        "forward": (0, value, 0),
        "backward": (0, -value, 0),
        "left": (-value, 0, 0),
        "right": (value, 0, 0),
        "rotate_positive": (0, 0, value),
        "rotate_negative": (0, 0, -value),
    }
    if direction not in mapping:
        raise ValueError("自定义方向必须直接提供 X/Y/Z")
    return mapping[direction]


def validate_command(x, y, z, max_distance, max_angle):
    values = (float(x), float(y), float(z))
    if not all(math.isfinite(value) for value in values):
        raise ValueError("X/Y/Z 必须是有限数字")
    if max_distance <= 0 or max_angle <= 0:
        raise ValueError("安全上限必须大于 0")
    distance = math.hypot(values[0], values[1])
    if distance > max_distance:
        raise ValueError(
            f"平移距离 {distance:.1f}mm 超过安全上限 {max_distance:g}mm"
        )
    if abs(values[2]) > max_angle:
        raise ValueError(
            f"旋转角 {values[2]:g} 超过安全上限 ±{max_angle:g}"
        )
    rounded = tuple(round(value) for value in values)
    if rounded == (0, 0, 0):
        raise ValueError("取整后 X/Y/Z 全为0，不发送无效动作")
    if any(not -32768 <= value <= 32767 for value in rounded):
        raise ValueError(f"协议字段超出 i16 范围: {rounded}")
    return rounded


def ask_number(prompt):
    while True:
        raw = input(prompt).strip()
        try:
            value = float(raw)
        except ValueError:
            print("输入无效，请输入数字。")
            continue
        if not math.isfinite(value):
            print("输入无效，请输入有限数字。")
            continue
        return value


def confirm_command(x, y, z, label):
    print(f"准备执行: {label} -> move_v(X={x}, Y={y}, Z={z})")
    print("确认底盘周围无人、无障碍物，并且急停开关可触及。")
    answer = input("输入 y 执行，其他键取消: ").strip().lower()
    return answer in {"y", "yes", "是"}


def execute(motion, dry_run, x, y, z, label):
    if dry_run:
        print(f"[DRY-RUN] move_v({x}, {y}, {z}) {label}")
        return
    motion.drive(x, y, z, label)
    print("动作完成，已收到下位机底盘回执 0x0011。")


def print_menu():
    print("\n===== Nano 底盘控制 =====")
    print("1. 前进 (+Y)       2. 后退 (-Y)")
    print("3. 左移 (-X)       4. 右移 (+X)")
    print("5. 正角旋转 (+Z)   6. 负角旋转 (-Z)")
    print("7. 自定义 X/Y/Z    0. 退出")
    print("提示：W/S/A/D 也对应前/后/左/右。")


def interactive_loop(motion, args):
    while True:
        print_menu()
        raw = input("请选择方向: ").strip().lower()
        if raw in {"0", "q", "quit", "exit", "退出"}:
            print("已退出底盘控制。")
            return
        try:
            direction = normalize_direction(raw)
            if direction == "custom":
                x = ask_number("X (右+ / 左-，mm): ")
                y = ask_number("Y (前+ / 后-，mm): ")
                z = ask_number("Z (旋转角度): ")
            else:
                unit = "角度" if direction.startswith("rotate_") else "距离(mm)"
                value = ask_number(f"请输入{unit}: ")
                x, y, z = direction_to_xyz(direction, value)
            x, y, z = validate_command(
                x, y, z, args.max_distance, args.max_angle
            )
            label = DIRECTION_LABELS[direction]
            if not confirm_command(x, y, z, label):
                print("已取消，本次没有发送命令。")
                continue
            execute(motion, args.dry_run, x, y, z, label)
        except ValueError as exc:
            print(f"输入错误: {exc}")


def one_shot_command(args):
    direction = normalize_direction(args.direction)
    custom_given = any(value is not None for value in (args.x, args.y, args.z))
    if direction is None and custom_given:
        direction = "custom"
    if direction is None:
        return None
    if direction == "custom":
        x = args.x if args.x is not None else 0.0
        y = args.y if args.y is not None else 0.0
        z = args.z if args.z is not None else 0.0
    else:
        if custom_given:
            raise ValueError("方向模式不能同时使用 --x/--y/--z")
        if args.value is None:
            raise ValueError("方向模式必须提供 --value")
        x, y, z = direction_to_xyz(direction, args.value)
    x, y, z = validate_command(
        x, y, z, args.max_distance, args.max_angle
    )
    return x, y, z, DIRECTION_LABELS[direction]


def main():
    args = parse_args()
    link = None
    try:
        command = one_shot_command(args)
        if not args.dry_run:
            link = Link(args.port, args.baudrate, trace=args.trace)
            motion = MotionController(link)
            print(f"串口已打开: {args.port} @ {args.baudrate}")
        else:
            motion = None
            print("DRY-RUN 模式：不会打开串口，不会驱动底盘。")

        if command is None:
            interactive_loop(motion, args)
            return 0

        x, y, z, label = command
        if not args.yes and not confirm_command(x, y, z, label):
            print("已取消，本次没有发送命令。")
            return 0
        execute(motion, args.dry_run, x, y, z, label)
        return 0
    except KeyboardInterrupt:
        print("\n用户中止。注意：关闭串口不能取消下位机已经开始的动作。")
        return 130
    except Exception as exc:
        print(f"!! 底盘控制失败: {exc}", file=sys.stderr)
        return 1
    finally:
        if link is not None:
            link.close()


if __name__ == "__main__":
    raise SystemExit(main())
