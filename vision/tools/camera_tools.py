#!/usr/bin/env python3
"""使用机械臂下置相机录制已经完成内参去畸变的视频。

默认读取 config/settings.py 中绑定的下置相机和 config/calib_end.yaml，
录像保存到 new_gc/videos/。不传 --duration 时会一直录制，按 Ctrl+C 停止。
录制期间默认在 8558 端口开 MJPEG 实时画面, 用任意浏览器打开提示的
网址即可查看(SSH 无图形桌面也能看, --no-stream 关闭)。
"""
import argparse
import http.server
import os
import socket
import socketserver
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import config.settings as C
from src.calibration import Calibration, FrameUndistorter
from src.camera import normalize_device


def default_output_path():
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return ROOT / "videos" / f"down_camera_{stamp}.mp4"


def lan_ip():
    """取本机局域网IP(优先按SSH会话对端选路由), 拼实时画面网址用。"""
    client = None
    for name in ("SSH_CONNECTION", "SSH_CLIENT"):
        value = os.environ.get(name, "")
        if value:
            client = value.split()[0]
            break
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.settimeout(0.5)
            probe.connect((client or "8.8.8.8", 1))
            return probe.getsockname()[0]
    except OSError:
        return "127.0.0.1"


class MjpegStreamer:
    """录制时把最新去畸变帧以MJPEG提供给浏览器, SSH无桌面也能实时看画面。

    只起一个后台HTTP线程; 有浏览器连上(/stream)才做JPEG编码, 无人观看时
    不占用Nano的编码算力, 不影响录像帧率。
    """

    def __init__(self, port, quality=70):
        self._lock = threading.Lock()
        self._jpeg = None
        self._clients = 0
        self._quality = int(quality)
        streamer = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path in ("/", "/index.html"):
                    body = (
                        b"<html><head><title>down camera</title></head>"
                        b"<body style='margin:0;background:#111'>"
                        b"<img src='/stream' style='width:100vw'>"
                        b"</body></html>"
                    )
                    self.send_response(200)
                    self.send_header(
                        "Content-Type", "text/html; charset=utf-8"
                    )
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                if self.path != "/stream":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header(
                    "Content-Type",
                    "multipart/x-mixed-replace; boundary=frame",
                )
                self.end_headers()
                with streamer._lock:
                    streamer._clients += 1
                try:
                    while True:
                        with streamer._lock:
                            jpeg = streamer._jpeg
                        if jpeg is None:
                            time.sleep(0.05)
                            continue
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            b"Content-Length: "
                            + str(len(jpeg)).encode()
                            + b"\r\n\r\n"
                            + jpeg
                            + b"\r\n"
                        )
                        self.wfile.flush()
                        time.sleep(1.0 / 30)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    with streamer._lock:
                        streamer._clients -= 1

            def log_message(self, *_args):
                pass  # 每帧都在写HTTP, 不刷屏

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True

        self._server = Server(("0.0.0.0", int(port)), Handler)
        threading.Thread(
            target=self._server.serve_forever, daemon=True
        ).start()

    def update(self, frame):
        """有观看者时编码并缓存最新帧, 在录制主循环逐帧调用。"""
        with self._lock:
            watched = self._clients > 0
        if not watched:
            return
        ok, buffer = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self._quality]
        )
        if ok:
            with self._lock:
                self._jpeg = buffer.tobytes()

    def close(self):
        self._server.shutdown()


def parse_args():
    parser = argparse.ArgumentParser(
        description="下置相机去畸变录像工具（Ctrl+C 或预览窗口按 q 停止）"
    )
    parser.add_argument("--output", type=Path, help="输出视频路径，默认保存到 videos/")
    parser.add_argument("--device", default=C.ARM_CAMERA_DEVICE, help="下置相机设备")
    parser.add_argument("--calibration", type=Path, default=C.CALIBRATION_PATH)
    parser.add_argument("--width", type=int, default=C.CAMERA_WIDTH)
    parser.add_argument("--height", type=int, default=C.CAMERA_HEIGHT)
    parser.add_argument(
        "--fps",
        type=float,
        default=0.0,
        help="输出视频帧率；0表示先测量Nano的去畸变处理速度并自动设置",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="录制秒数；0表示一直录制到手动停止",
    )
    parser.add_argument(
        "--alpha",
        type=float,
        default=C.UNDISTORT_ALPHA,
        help="可选视野比例0~1；默认保留标定焦距和现有像素/mm比例",
    )
    parser.add_argument("--codec", default="mp4v", help="四字符视频编码，默认mp4v")
    preview_group = parser.add_mutually_exclusive_group()
    preview_group.add_argument(
        "--preview",
        dest="preview",
        action="store_true",
        help="显示去畸变实时画面（默认开启）",
    )
    preview_group.add_argument(
        "--no-preview",
        dest="preview",
        action="store_false",
        help="不打开实时窗口，只录制去畸变视频",
    )
    parser.set_defaults(preview=True)

    stream_group = parser.add_mutually_exclusive_group()
    stream_group.add_argument(
        "--stream",
        dest="stream",
        action="store_true",
        help="录制时开浏览器实时画面（默认开启）",
    )
    stream_group.add_argument(
        "--no-stream",
        dest="stream",
        action="store_false",
        help="不开浏览器实时画面服务",
    )
    parser.set_defaults(stream=True)
    parser.add_argument(
        "--stream-port",
        type=int,
        default=8558,
        help="实时画面HTTP端口，默认8558",
    )
    return parser.parse_args()


def validate_args(args):
    if args.width <= 0 or args.height <= 0:
        raise ValueError("录像宽度和高度必须大于0")
    if args.fps < 0:
        raise ValueError("录像帧率不能小于0")
    if args.duration < 0:
        raise ValueError("录像时长不能为负数")
    if args.alpha is not None and not 0.0 <= args.alpha <= 1.0:
        raise ValueError("--alpha 必须在0到1之间")
    if len(args.codec) != 4:
        raise ValueError("--codec 必须正好是4个字符")
    if not 1 <= args.stream_port <= 65535:
        raise ValueError("--stream-port 必须在1~65535之间")


def record(args):
    """打开下置相机，把每一帧去畸变后写入视频文件。"""
    validate_args(args)
    device = normalize_device(args.device)
    calibration = Calibration.load(args.calibration)
    output = (args.output or default_output_path()).expanduser().resolve()
    if output.suffix == "":
        output = output.with_suffix(".mp4")
    output.parent.mkdir(parents=True, exist_ok=True)

    capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
    writer = None
    streamer = None
    stream_url = ""
    frame_count = 0
    started_at = time.monotonic()
    try:
        if not capture.isOpened():
            raise RuntimeError(f"下置相机打不开或已被占用: {device}")
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        # 自动模式仍请求相机以30 FPS采集；最终文件帧率根据Nano实际能够
        # 完成“采集+去畸变”的速度确定，避免低算力时回放明显加速。
        capture.set(cv2.CAP_PROP_FPS, args.fps if args.fps > 0 else 30.0)

        ok, first_frame = capture.read()
        if not ok or first_frame is None:
            raise RuntimeError("下置相机已打开，但没有读到画面")
        actual_height, actual_width = first_frame.shape[:2]
        undistorter = FrameUndistorter(
            calibration, actual_width, actual_height, args.alpha
        )

        corrected_buffer = []
        if args.fps == 0:
            benchmark_started = time.monotonic()
            frame = first_frame
            # 8帧约占30MB内存，足以过滤单帧抖动，又不会长期占用大量内存。
            for index in range(8):
                corrected_buffer.append(undistorter.apply(frame))
                if index < 7:
                    ok, frame = capture.read()
                    if not ok or frame is None:
                        raise RuntimeError("自动测量帧率时无法读取下置相机画面")
            benchmark_elapsed = max(time.monotonic() - benchmark_started, 1e-6)
            # MP4编码也会占用Nano算力。根据实机测试保留20%余量，使文件
            # 标记帧率更接近后续“去畸变+编码”的持续处理速度。
            output_fps = max(1.0, min(60.0, 0.8 * 8 / benchmark_elapsed))
            print(f"自动测得去畸变录像帧率: {output_fps:.2f} FPS")
        else:
            output_fps = args.fps
            corrected_buffer.append(undistorter.apply(first_frame))

        writer = cv2.VideoWriter(
            str(output),
            cv2.VideoWriter_fourcc(*args.codec),
            output_fps,
            (actual_width, actual_height),
        )
        if not writer.isOpened():
            raise RuntimeError(
                f"视频编码器无法创建文件: {output}（codec={args.codec}）"
            )

        if args.stream:
            try:
                streamer = MjpegStreamer(args.stream_port)
                stream_url = f"http://{lan_ip()}:{args.stream_port}"
            except OSError as exc:
                print(f"!! 实时画面服务启动失败({exc}), 继续只录像。")
            else:
                print(f"实时画面: 浏览器打开 {stream_url}")

        print(f"下置相机: {device}")
        print(f"内参文件: {Path(args.calibration).resolve()}")
        print(
            f"录像参数: {actual_width}x{actual_height} "
            f"@ {output_fps:.2f} FPS"
        )
        print(f"保存位置: {output}")
        if args.preview:
            try:
                cv2.namedWindow(
                    "Down camera - undistorted", cv2.WINDOW_NORMAL
                )
                cv2.resizeWindow("Down camera - undistorted", 960, 540)
                # 自动帧率测量期间已经缓存了去畸变画面，先显示最后一张，
                # 避免窗口建立后短时间保持空白。
                cv2.imshow(
                    "Down camera - undistorted", corrected_buffer[-1]
                )
                cv2.waitKey(1)
            except cv2.error:
                # SSH无图形桌面开不出cv2窗口: 不中止录像, 降级为浏览器画面
                args.preview = False
                if stream_url:
                    print(
                        f"!! 本机无图形桌面, 预览窗口不可用;"
                        f"请用浏览器打开 {stream_url} 看实时画面。"
                    )
                else:
                    print(
                        "!! 本机无图形桌面, 预览窗口不可用;"
                        "可加 --stream 用浏览器看实时画面。"
                    )
            if args.preview:
                print("正在录制并显示去畸变画面；按 q、Esc 或 Ctrl+C 停止。")
        else:
            print("正在录制去畸变画面；按 Ctrl+C 停止。")

        consecutive_failures = 0
        for corrected in corrected_buffer:
            writer.write(corrected)
            if streamer is not None:
                streamer.update(corrected)
            frame_count += 1
        while True:
            if args.duration and time.monotonic() - started_at >= args.duration:
                break

            ok, frame = capture.read()
            if ok and frame is not None:
                consecutive_failures = 0
                corrected = undistorter.apply(frame)
                writer.write(corrected)
                if streamer is not None:
                    streamer.update(corrected)
                frame_count += 1
                if args.preview:
                    cv2.imshow("Down camera - undistorted", corrected)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        break
            else:
                consecutive_failures += 1
                if consecutive_failures >= 30:
                    raise RuntimeError("连续30次无法读取下置相机画面，录像中止")
                time.sleep(0.01)
    finally:
        if writer is not None:
            writer.release()
        if streamer is not None:
            streamer.close()
        capture.release()
        if args.preview:
            cv2.destroyAllWindows()

    elapsed = max(time.monotonic() - started_at, 0.0)
    if frame_count == 0:
        raise RuntimeError("没有录制到任何画面")
    actual_fps = frame_count / elapsed if elapsed else 0.0
    print(
        f"录像完成: {frame_count}帧，{elapsed:.1f}秒，"
        f"实际处理{actual_fps:.2f} FPS，文件={output}"
    )
    return output


def main():
    args = parse_args()
    try:
        record(args)
        return 0
    except KeyboardInterrupt:
        # finally 会先安全关闭编码器，已录制内容仍可正常播放。
        print("\n收到停止操作，正在保存视频……")
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"!! 录像失败: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
