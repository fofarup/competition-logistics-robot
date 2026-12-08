#!/usr/bin/env python3
"""实时显示下置摄像头画面，或录制经过内参去畸变的视频。

默认读取 config/settings.py 中绑定的下置摄像头和
config/calib_end.yaml 中的下置摄像头内参。视频默认保存到 videos/；
使用 --view-only 时只显示、不写视频；按 q、Esc 或 Ctrl+C 停止。
"""

import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import config.settings as C
from src.calibration import Calibration, FrameUndistorter
from src.camera import normalize_device


def parse_args():
    parser = argparse.ArgumentParser(description="下置摄像头实时预览/去畸变录像")
    parser.add_argument(
        "--output",
        type=Path,
        help="输出视频路径；默认保存到 new_gc/videos/",
    )
    parser.add_argument(
        "--device",
        default=C.ARM_CAMERA_DEVICE,
        help="下置摄像头设备路径",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=C.CALIBRATION_PATH,
        help="下置摄像头内参文件",
    )
    parser.add_argument("--width", type=int, default=C.CAMERA_WIDTH)
    parser.add_argument("--height", type=int, default=C.CAMERA_HEIGHT)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="录制时长（秒）；0 表示一直录制到手动停止",
    )
    parser.add_argument(
        "--alpha",
        type=float,
        default=C.UNDISTORT_ALPHA,
        help="可选视野比例0~1；默认保留标定焦距和现有像素/mm比例",
    )
    parser.add_argument("--codec", default="mp4v", help="四字符视频编码")
    parser.add_argument(
        "--preview",
        action="store_true",
        help="录像时同时显示去畸变后的实时画面",
    )
    parser.add_argument(
        "--view-only",
        action="store_true",
        help="只显示实时画面，不创建视频文件",
    )
    return parser.parse_args()


def default_output_path():
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return PROJECT_ROOT / "videos" / f"camera_circle_{timestamp}.mp4"


def validate_args(args):
    if args.width <= 0 or args.height <= 0:
        raise ValueError("录像宽度和高度必须大于 0")
    if args.fps <= 0:
        raise ValueError("录像帧率必须大于 0")
    if args.duration < 0:
        raise ValueError("录像时长不能小于 0")
    if args.alpha is not None and not 0.0 <= args.alpha <= 1.0:
        raise ValueError("--alpha 必须在 0 到 1 之间")
    if len(args.codec) != 4:
        raise ValueError("--codec 必须正好是 4 个字符")


def record(args):
    validate_args(args)
    device = normalize_device(args.device)
    calibration = Calibration.load(args.calibration)
    preview_enabled = args.preview or args.view_only
    output = None
    if not args.view_only:
        output = (args.output or default_output_path()).expanduser().resolve()
        if not output.suffix:
            output = output.with_suffix(".mp4")
        output.parent.mkdir(parents=True, exist_ok=True)

    capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
    writer = None
    frame_count = 0
    started_at = None

    try:
        if not capture.isOpened():
            raise RuntimeError(f"下置摄像头打不开或已被占用: {device}")

        capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        capture.set(cv2.CAP_PROP_FPS, args.fps)

        ok, first_frame = capture.read()
        if not ok or first_frame is None:
            raise RuntimeError("下置摄像头已打开，但没有读到画面")

        actual_height, actual_width = first_frame.shape[:2]
        undistorter = FrameUndistorter(
            calibration,
            actual_width,
            actual_height,
            args.alpha,
        )

        if not args.view_only:
            writer = cv2.VideoWriter(
                str(output),
                cv2.VideoWriter_fourcc(*args.codec),
                args.fps,
                (actual_width, actual_height),
            )
            if not writer.isOpened():
                raise RuntimeError(
                    f"无法创建视频文件: {output}（codec={args.codec}）"
                )

        if preview_enabled:
            cv2.namedWindow("Down camera - undistorted", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("Down camera - undistorted", 960, 540)

        print(f"下置摄像头: {device}")
        print(f"内参文件: {Path(args.calibration).resolve()}")
        print(
            f"录像参数: {actual_width}x{actual_height} "
            f"@ {args.fps:.2f} FPS"
        )
        if args.view_only:
            print("模式: 只预览，不保存视频")
            print("实时画面已打开；在画面窗口按 q 或 Esc 停止。")
        else:
            print(f"保存位置: {output}")
            print("正在录制；按 Ctrl+C 停止。")

        frame = first_frame
        consecutive_failures = 0
        started_at = time.monotonic()

        while True:
            corrected = undistorter.apply(frame)
            if writer is not None:
                writer.write(corrected)
            frame_count += 1

            if preview_enabled:
                display_frame = corrected.copy()
                elapsed = max(time.monotonic() - started_at, 1e-6)
                measured_fps = frame_count / elapsed
                cv2.putText(
                    display_frame,
                    f"LIVE  {actual_width}x{actual_height}  {measured_fps:.1f} FPS",
                    (16, 34),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("Down camera - undistorted", display_frame)
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break

            if args.duration and time.monotonic() - started_at >= args.duration:
                break

            while True:
                ok, next_frame = capture.read()
                if ok and next_frame is not None:
                    frame = next_frame
                    consecutive_failures = 0
                    break

                consecutive_failures += 1
                if consecutive_failures >= 30:
                    raise RuntimeError("连续 30 次无法读取下置摄像头画面")
                time.sleep(0.01)

    finally:
        if writer is not None:
            writer.release()
        capture.release()
        if preview_enabled:
            cv2.destroyAllWindows()

    elapsed = time.monotonic() - started_at if started_at is not None else 0.0
    if args.view_only:
        print(f"实时预览结束: {frame_count} 帧，{elapsed:.1f} 秒")
    else:
        print(f"录像完成: {frame_count} 帧，{elapsed:.1f} 秒，文件={output}")
    return output


def main():
    args = parse_args()
    try:
        record(args)
        return 0
    except KeyboardInterrupt:
        print("\n收到停止操作，视频已安全保存。")
        return 0
    except (OSError, RuntimeError, ValueError, cv2.error) as exc:
        print(f"!! 摄像头运行失败: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
