#!/usr/bin/env python3
"""new_gc 独立运行前自检；不打开相机、串口，不发送任何运动命令。"""
import argparse
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def _check_device(label, value):
    text = str(value)
    if text.isdigit():
        candidates = [Path(f"/dev/video{text}")]
    else:
        candidates = [Path(text).expanduser()]
    path = candidates[0]
    if not path.exists():
        print(f"MISSING {label}: {path}")
        return False
    if not os.access(path, os.R_OK | os.W_OK):
        print(f"DENIED {label}: {path}（当前用户无读写权限）")
        return False
    print(f"OK {label}: {path} -> {path.resolve()}")
    return True


def main():
    parser = argparse.ArgumentParser(description="new_gc 独立运行前自检")
    parser.add_argument("--port", default=None, help="覆盖配置中的串口设备")
    parser.add_argument("--camera", default=None, help="覆盖配置中的相机设备")
    parser.add_argument(
        "--scan-camera", default=None, help="覆盖配置中的侧边扫码相机"
    )
    parser.add_argument(
        "--require-hardware",
        action="store_true",
        help="相机或串口设备缺失/无权限时返回失败；仍不会实际打开设备",
    )
    args = parser.parse_args()

    import cv2
    import numpy
    import serial
    import yaml
    import tensorrt
    from cuda.bindings import runtime as _cuda_runtime

    import config.settings as C
    from src.calibration import Calibration
    from src.detector import YOLOBackend

    required = {
        "模型": Path(C.MODEL_PATH).resolve(),
        "相机标定": Path(C.CALIBRATION_PATH).resolve(),
    }
    for label, path in required.items():
        if ROOT not in path.parents:
            raise RuntimeError(f"{label}不在 new_gc 内: {path}")
        if not path.is_file():
            raise FileNotFoundError(f"{label}不存在: {path}")
        print(f"OK {label}: {path.relative_to(ROOT)}")

    Calibration.load(C.CALIBRATION_PATH)
    print("OK 相机标定可读取")
    print(
        "OK Python依赖:",
        f"numpy={numpy.__version__}",
        f"opencv={cv2.__version__}",
        f"pyserial={serial.VERSION}",
        f"PyYAML={yaml.__version__}",
        f"TensorRT={tensorrt.__version__}",
    )

    cuda_error, device_count = _cuda_runtime.cudaGetDeviceCount()
    gpu_ok = (
        cuda_error == _cuda_runtime.cudaError_t.cudaSuccess
        and device_count is not None
        and device_count >= 1
    )
    if gpu_ok:
        print(f"OK CUDA GPU: device_count={device_count}")
    else:
        print(
            "FAILED CUDA GPU:",
            f"cudaGetDeviceCount={cuda_error}, count={device_count}",
        )

    if gpu_ok:
        backend = YOLOBackend(C.MODEL_PATH)
        try:
            print(f"OK TensorRT模型预热: input={backend.runner.image_size}")
        finally:
            backend.close()
    else:
        print("SKIP TensorRT模型预热：CUDA GPU当前不可用")

    port = args.port or C.SERIAL_PORT
    camera = args.camera or C.ARM_CAMERA_DEVICE
    scan_camera = args.scan_camera or C.SCAN_CAMERA_DEVICE
    devices_ok = (
        _check_device("串口", port)
        & _check_device("下置视觉相机", camera)
        & _check_device("侧边扫码相机", scan_camera)
    )
    if not gpu_ok:
        print("软件文件完整，但GPU驱动未就绪，main.py当前不能执行视觉推理")
        return 3
    if args.require_hardware and not devices_ok:
        print("软件环境正常，但实车设备未就绪")
        return 2
    if not devices_ok:
        print("软件环境正常；实车设备当前未就绪（可连接后用 --require-hardware 复查）")
    else:
        print("两只相机和串口节点存在且当前用户具备读写权限")
    print("new_gc 自检完成（未打开设备、未检查占用、未发送实车动作）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
