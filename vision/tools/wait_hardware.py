#!/usr/bin/env python3
"""开机服务的只读硬件就绪门禁。

本脚本不打开串口/相机，也不发送任何运动命令。它只等待 main.py 的关键
前置条件满足：模型和标定文件存在、串口与下置相机节点可读写、CUDA GPU
可用。侧边扫码相机和显示屏不是关键条件：缺失时主流程会按既定规则使用
默认任务或跳过显示，不能因此阻止比赛程序启动。
"""
import argparse
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config.settings as C


def _device_ready(value):
    """返回设备检查结果；数字相机编号兼容为 /dev/videoN。"""
    text = str(value)
    path = Path(f"/dev/video{text}") if text.isdigit() else Path(text)
    if not path.exists():
        return False, f"{path} 不存在"
    if not os.access(path, os.R_OK | os.W_OK):
        return False, f"{path} 当前用户不可读写"
    return True, f"{path} -> {path.resolve()}"


def _cuda_ready():
    try:
        from cuda.bindings import runtime as cudart

        error, count = cudart.cudaGetDeviceCount()
        ok = error == cudart.cudaError_t.cudaSuccess and count and count >= 1
        return bool(ok), f"cudaGetDeviceCount={error}, count={count}"
    except Exception as exc:
        return False, f"CUDA检查异常: {exc}"


def check_ready():
    """执行一次只读检查，返回 ``(是否全部就绪, 检查明细)``。"""
    checks = []
    for label, path in (
        ("TensorRT模型", Path(C.MODEL_PATH)),
        ("相机标定", Path(C.CALIBRATION_PATH)),
    ):
        checks.append((label, path.is_file(), str(path)))

    serial_ok, serial_detail = _device_ready(C.SERIAL_PORT)
    camera_ok, camera_detail = _device_ready(C.ARM_CAMERA_DEVICE)
    cuda_ok, cuda_detail = _cuda_ready()
    checks.extend(
        (
            ("串口", serial_ok, serial_detail),
            ("下置相机", camera_ok, camera_detail),
            ("CUDA GPU", cuda_ok, cuda_detail),
        )
    )
    return all(ok for _label, ok, _detail in checks), checks


def _format(checks):
    return "；".join(
        f"{'OK' if ok else 'WAIT'} {label}: {detail}"
        for label, ok, detail in checks
    )


def main():
    parser = argparse.ArgumentParser(description="等待 new_gc 关键硬件就绪")
    parser.add_argument(
        "--check-once",
        action="store_true",
        help="只检查一次；就绪返回0，未就绪返回2（供维护/测试使用）",
    )
    parser.add_argument("--interval", type=float, default=3.0)
    args = parser.parse_args()

    last_message = None
    while True:
        ready, checks = check_ready()
        message = _format(checks)
        # 状态变化时才打印，避免 systemd 日志每3秒重复同一大段内容。
        if message != last_message:
            print(message, flush=True)
            last_message = message
        if ready:
            print("new_gc 关键硬件已就绪，允许启动 main.py", flush=True)
            return 0
        if args.check_once:
            return 2
        time.sleep(max(args.interval, 0.2))


if __name__ == "__main__":
    raise SystemExit(main())
