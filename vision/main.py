#!/usr/bin/env python3
"""new_gc 实车入口。"""
import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import config.settings as C
import config.map_config as M
from src.calibration import Calibration
from src.camera import Camera
from src.detector import YOLOBackend
from src.dashboard import DashboardServer, TaskStatus
from src.display import KioskDisplay
from src.motion import MotionController
from src.protocol import Link, LinkError, DualDecoder, Mode
from src.qr_scanner import QRScanner
from src.competition import Competition as StateMachine
from src.vision import VisionSystem
from src.workflows import AlignmentController, AlignmentError, Workflows


class MainDecoder(DualDecoder):
    # 仅main忽略调平19/20；仍需正常0012完成回执。
    def feed(self, data):
        frames, v2_frames = super().feed(data)
        accepted = []
        for frame in frames:
            if frame.mode == Mode.ERROR_ARM and frame.x in (19, 20):
                print(f'  .. 忽略调平回包{frame.x}，继续等待机械臂完成0x0012', flush=True)
                continue
            accepted.append(frame)
        return accepted, v2_frames

class MainLink(Link):
    def _reader_loop(self):
        self._rx = MainDecoder()
        super()._reader_loop()


def parse_args():
    parser = argparse.ArgumentParser(description="new_gc 全流程状态机")
    parser.add_argument("--port", default=C.SERIAL_PORT)
    parser.add_argument("--camera", default=C.CAMERA_DEVICE)
    parser.add_argument("--scan-camera", default=C.SCAN_CAMERA_DEVICE)
    parser.add_argument("--model", default=str(C.MODEL_PATH))
    parser.add_argument("--web-port", type=int, default=C.WEB_PORT)
    parser.add_argument(
        "--no-web", action="store_true", help="调试时禁用任务状态网页"
    )
    parser.add_argument(
        "--no-display", action="store_true", help="调试时不启动本机HDMI全屏显示"
    )
    parser.add_argument(
        "--exit-after-run",
        action="store_true",
        help="完成后立即退出；默认保持网页直到 Ctrl+C",
    )
    parser.add_argument(
        "--skip-start", action="store_true", help="调试时跳过 0x0020 一键启动等待"
    )
    parser.add_argument(
        "--avoidance",
        action="store_true",
        help="兼容参数：完赛入口不允许启用避障",
    )
    parser.add_argument(
        "--no-avoidance",
        action="store_true",
        help="兼容参数：默认已使用固定路线",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if args.avoidance or args.skip_start:
        raise ValueError("完赛入口必须等待一键启动且不启用避障")
    link = None
    camera = None
    backend = None
    dashboard = None
    display = None
    status = TaskStatus()
    completed = False
    scanner = None
    try:
        # 在占用GPU和相机之前检查已有上位机，避免误报摄像头故障。
        from main_objects import ensure_serial_is_free
        ensure_serial_is_free(args.port)
        if not args.no_web:
            try:
                dashboard = DashboardServer(status, port=args.web_port).start()
                print(f"任务状态网页: {dashboard.url}")
                if not args.no_display:
                    display = KioskDisplay(
                        f"http://127.0.0.1:{args.web_port}/"
                    )
                    # 开机即全屏显示比赛页面：扫码前空白，扫码后由页面
                    # 每秒刷新自动显示四组任务数字。
                    display.show()
            except OSError as exc:
                # 显示属于非关键功能，失败不能阻止底盘和机械臂继续比赛。
                print(f"!! 任务网页启动失败: {exc}，跳过显示并继续")
                dashboard = None
                display = None
        calibration = (
            Calibration.load(C.CALIBRATION_PATH) if C.USE_INTRINSICS else None
        )
        print(f"加载模型: {args.model}")
        backend = YOLOBackend(args.model)
        # 下置相机在采集层先整帧去畸变；YOLO、ring_check1、纠偏和网页
        # 预览随后共享同一张校正画面。侧边扫码相机不会传入这组内参。
        camera = Camera(
            args.camera,
            C.CAMERA_WIDTH,
            C.CAMERA_HEIGHT,
            calibration=calibration,
            undistort_alpha=C.UNDISTORT_ALPHA,
        )
        camera.open()
        camera.wait_ready(C.CAMERA_WARMUP_TIMEOUT_S, C.CAMERA_WARMUP_FRAMES)
        print(
            f"下置相机已打开并预热{C.CAMERA_WARMUP_FRAMES}帧: "
            f"{args.camera}"
        )
        if calibration is not None:
            print(f"下置相机整帧去畸变已启用: {C.CALIBRATION_PATH}")
        link = MainLink(args.port, C.SERIAL_BAUDRATE, trace=C.SERIAL_TRACE)
        print(f"串口已打开: {args.port}")

        motion = MotionController(link)
        avoidance = None  # 完赛入口固定路线，无V2握手或超声波扫描
        vision = VisionSystem(backend, calibration)
        alignment = AlignmentController(motion, camera, vision)
        workflows = Workflows(motion, status)
        # 相机只参与识别，不再向网页或桌面输出任何预览图像；本机界面
        # 始终只保留上面启动的比赛主页。
        scanner = QRScanner(args.scan_camera)
        machine = StateMachine(
            link,
            motion,
            alignment,
            workflows,
            scanner=scanner,
            display=display,
            status=status,
            skip_start=args.skip_start,
            avoidance=avoidance,
        )
        machine.run()  # 执行整个流程
        completed = True
        # 已回到启停区后只需保留状态网页。立即释放串口、下置相机和
        # TensorRT/CUDA，避免网页驻留期间长期占用实车硬件资源。
        link.close()
        link = None
        camera.close()
        camera = None
        backend.close()
        backend = None
        if dashboard is not None and not args.exit_after_run:
            print(f"流程已完成，网页继续显示: {dashboard.url}（Ctrl+C 退出）")
            while True:
                time.sleep(1.0)
        return 0
    except (AlignmentError, LinkError, OSError, RuntimeError, ValueError) as exc:
        # 视觉失败或通信失败都立即停止，不继续盲走/盲抓。
        print(f"\n!! 状态机立即停止: {exc}", file=sys.stderr)
        status.mark_failed(exc)
        return 1
    except KeyboardInterrupt:
        if completed:
            print("\n流程已经完成，关闭状态网页")
            return 0
        print("\n用户中止，状态机停止", file=sys.stderr)
        status.mark_failed("用户中止")
        return 130
    finally:
        if scanner is not None:
            scanner.close()
        if link is not None:
            link.close()
        if camera is not None:
            camera.close()
        if backend is not None:
            backend.close()
        if dashboard is not None:
            dashboard.close()
        if display is not None:
            display.close()


if __name__ == "__main__":
    raise SystemExit(main())
