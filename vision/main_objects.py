#!/usr/bin/env python3
"""直接运行：粗加工中心圆纠偏、中右左逐圆观察并取放专项测试。

原料区原流程保留，main-place1.py 调用 run() 时仍执行原料抓取。
以下为保留的原料流程说明：

本脚本从正式 ``main.py`` 的原料区流程中提取同一组封装，不维护第二套
坐标或视觉算法。执行范围严格限定为：

1. 初始化完成后直接启动，不等待0x0020；
2. 机械臂到原料区下置相机观察位；
3. 选择画面最下方物料并用底盘闭环纠偏；
4. 按三位颜色顺序逐颗等待静止1秒、用机械臂X/Y闭环纠偏并抓取；
5. 依次放入车载物料盘1、2、3，最后收回运输安全位。

不会扫码、跑九节点路线、识别圆环、进入粗/精加工区。下置相机画面先用
标定内参整帧去畸变，再同时提供给YOLO、纠偏和网页实时预览。
"""
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import config.settings as C
from src.calibration import Calibration
from src.camera import Camera
from src.dashboard import DashboardServer, TaskStatus
from src.detector import YOLOBackend
from src.display import CameraPreviewDisplay
from src.motion import MotionController
from src.protocol import Link, LinkError
from src.task import parse_task_code
from src.vision import VisionSystem
from src.workflows import AlignmentController, AlignmentError, Workflows


def parse_args():
    parser = argparse.ArgumentParser(
        description="原料区三物料纠偏、抓取并放入三个车载物料盘"
    )
    parser.add_argument("--port", default=C.SERIAL_PORT)
    parser.add_argument("--camera", default=C.CAMERA_DEVICE)
    parser.add_argument("--model", default=str(C.MODEL_PATH))
    parser.add_argument(
        "--colors",
        default=C.DEFAULT_TASK_CODE.split("+")[0],
        help="三颗物料颜色顺序，1红2黄3蓝4绿5黑6浅蓝；默认123",
    )
    parser.add_argument("--web-port", type=int, default=C.WEB_PORT)
    parser.add_argument("--no-web", action="store_true", help="禁用实时网页画面")
    parser.add_argument(
        "--no-display", action="store_true", help="不自动打开本机相机预览窗口"
    )
    parser.add_argument(
        "--skip-start",
        action="store_true",
        help="兼容旧命令；默认已跳过0x0020等待",
    )
    args = parser.parse_args()
    if not re.fullmatch(r"[1-6]{3}", args.colors):
        parser.error("--colors必须恰好是三位1~6，例如156")
    return args


def build_test_task(colors):
    """把专项测试的三位颜色转换成正式TaskBatch，复用统一颜色映射。"""
    return parse_task_code(f"{colors}+123+{colors}+123")


def ensure_serial_is_free(port):
    """防止本脚本与main.py/new-gc.service同时向下位机发送动作。"""
    target = Path(port).expanduser().resolve()
    holders = []
    for process_dir in Path("/proc").glob("[0-9]*"):
        try:
            pid = int(process_dir.name)
        except ValueError:
            continue
        if pid == os.getpid():
            continue
        try:
            descriptors = list((process_dir / "fd").iterdir())
        except (FileNotFoundError, PermissionError):
            continue
        for descriptor in descriptors:
            try:
                if descriptor.resolve() == target:
                    holders.append(pid)
                    break
            except (FileNotFoundError, PermissionError, OSError):
                continue
    if holders:
        raise RuntimeError(
            f"串口{port}正被进程{sorted(set(holders))}占用；"
            "请先停止main.py和new-gc.service，禁止两套程序同时控制机器人"
        )


def ensure_auto_service_is_stopped():
    """专项测试必须显式停止自动主流程，消除串口打开前的启动竞争。"""
    try:
        result = subprocess.run(
            ("systemctl", "is-active", "new-gc.service"),
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
    except (FileNotFoundError, subprocess.SubprocessError):
        return
    state = result.stdout.strip()
    if state in {"active", "activating", "reloading"}:
        raise RuntimeError(
            f"new-gc.service当前状态为{state}；请先执行 "
            "sudo systemctl stop new-gc.service，再运行抓取专项测试"
        )


def grab_three(batch, alignment, workflows, status=None):
    """执行三颗物料的颜色等待、机械臂纠偏、抓取和分盘放置。"""
    workflows.move_to_raw_color_observe("三物料颜色抓取观察位")
    for item_index, (color_code, class_id, color_name) in enumerate(
        zip(batch.colors, batch.class_ids, batch.color_names), 1
    ):
        if status is not None:
            status.set_phase(
                f"等待第{item_index}颗{color_name}静止1秒并进行机械臂纠偏"
            )
        print(
            f"\n-- 第{item_index}颗：{color_name}，"
            f"放入车载物料盘{item_index} --"
        )
        aligned_pose = alignment.align_raw_color_arm(class_id, color_name)
        workflows.pick_aligned_raw_to_carrier(
            aligned_pose,
            cycle_number=1,
            item_index=item_index,
            color_code=color_code,
            lift_after_place=False,
            approach_height_mm=C.STAGE1_CARRIER_APPROACH_HEIGHT_MM,
            observe_after_place=(item_index < len(batch.colors)),
        )


def run(args, wait_for_start=False, rough_test=False):
    """运行原料抓取专项流程；入口脚本决定是否等待0x0020。"""
    link = None
    camera = None
    backend = None
    dashboard = None
    preview = None
    status = TaskStatus()
    try:
        ensure_auto_service_is_stopped()
        ensure_serial_is_free(args.port)
        task = build_test_task(args.colors)
        batch = task.first
        status.set_task(task)

        if not args.no_web:
            try:
                dashboard = DashboardServer(status, port=args.web_port).start()
                print(f"抓取测试状态网页: {dashboard.url}")
            except OSError as exc:
                print(f"!! 实时网页启动失败: {exc}；跳过显示，抓取测试继续")

        calibration = (
            Calibration.load(C.CALIBRATION_PATH) if C.USE_INTRINSICS else None
        )
        print(f"加载物料模型: {args.model}")
        backend = YOLOBackend(args.model)
        camera = Camera(
            args.camera,
            C.CAMERA_WIDTH,
            C.CAMERA_HEIGHT,
            calibration=calibration,
            undistort_alpha=C.UNDISTORT_ALPHA,
        )
        camera.open()
        backend.preview_camera = camera  # 主流程识别结果复用到预览，不另开相机
        print(f"下置相机已打开并启用整帧去畸变: {args.camera}")
        if dashboard is not None:
            dashboard.set_camera(camera, "机械臂下置相机（原料抓取测试）")
            print(f"实时相机画面: {dashboard.camera_url}")
            if not args.no_display:
                preview = CameraPreviewDisplay(dashboard.camera_url)
                preview.show()

        link = Link(args.port, C.SERIAL_BAUDRATE, trace=C.SERIAL_TRACE)
        motion = MotionController(link)
        vision = VisionSystem(backend, calibration)
        alignment = AlignmentController(motion, camera, vision)
        workflows = Workflows(motion, status)

        if wait_for_start:
            print("等待一键启动帧0x0020 ...")
            link.wait_for_start()
            print("收到一键启动，开始原料区抓取专项测试")
        else:
            print("颜色顺序已确认：不等待0x0020，立即开始原料区抓取专项测试")

        if rough_test:
            from src.rough_carrier_test import execute
            execute(motion, camera, vision, status)
            return 0

        status.set_phase("原料区最下方物料底盘纠偏")
        workflows.move_to_observe("原料区下置相机观察位")
        alignment.align_raw_material()

        grab_three(batch, alignment, workflows, status)
        workflows.move_to_travel("三颗物料抓取完成，机械臂收运输安全位")
        status.mark_complete()
        print("\n✓ 三颗物料均已抓取并依次放入车载物料盘1、2、3")
        return 0
    except (AlignmentError, LinkError, OSError, RuntimeError, ValueError) as exc:
        status.mark_failed(exc)
        print(f"\n!! 原料抓取专项测试立即停止: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        status.mark_failed("用户中止")
        print("\n用户中止，抓取测试停止", file=sys.stderr)
        return 130
    finally:
        if link is not None:
            link.close()
        if preview is not None:
            preview.close()
        if camera is not None:
            camera.close()
        if backend is not None:
            backend.close()
        if dashboard is not None:
            dashboard.close()


def main():
    args = parse_args()
    while True:
        order = input("请输入第1/2/3车载盘对应的圆环编号，例如321：").strip()
        if len(order)==3 and set(order)==set('123'):
            C.STAGE2_ROUGH_TEST_PLACE_ORDER = tuple(map(int,order))
            print('车载盘1(+X,+Y)、2(-X,+Y)、3(-X,-Y) → 圆环', order)
            break
        print('请输入1、2、3各一次，例如123或321')
    return run(args, wait_for_start=False, rough_test=True)


if __name__ == "__main__":
    raise SystemExit(main())
