#!/usr/bin/env python3
"""把 ``wuliao-best.pt`` 导出为当前 Nano 可用的 TensorRT engine。

脚本只做模型转换，不打开相机、串口，也不执行机器人动作。TensorRT engine
与生成它的GPU架构、TensorRT版本相关，因此必须在最终运行模型的 Nano 上
执行。默认导出固定输入、batch=1、640x640、FP16 的检测模型。
"""
import argparse
import shutil
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = ROOT / "wuliao-best.pt"
DEFAULT_OUTPUT = ROOT / "wuliao-best.engine"


def parse_args():
    parser = argparse.ArgumentParser(description="YOLO .pt 转 TensorRT .engine")
    parser.add_argument("--model", default=str(DEFAULT_MODEL), help="输入.pt模型")
    parser.add_argument(
        "--output", default=str(DEFAULT_OUTPUT), help="输出.engine路径"
    )
    parser.add_argument("--imgsz", type=int, default=640, help="固定推理尺寸")
    parser.add_argument("--batch", type=int, default=1, help="固定batch大小")
    parser.add_argument(
        "--workspace",
        type=float,
        default=2.0,
        help="TensorRT workspace上限，单位GiB",
    )
    parser.add_argument(
        "--fp32",
        action="store_true",
        help="导出FP32；默认导出速度更快、占用更小的FP16",
    )
    return parser.parse_args()


def check_arguments(args):
    model = Path(args.model).expanduser().resolve()
    output = Path(args.output).expanduser().resolve()
    if not model.is_file():
        raise FileNotFoundError(f"输入模型不存在: {model}")
    if model.suffix.lower() != ".pt":
        raise ValueError(f"输入模型必须是.pt文件: {model}")
    if output.suffix.lower() != ".engine":
        raise ValueError(f"输出文件必须以.engine结尾: {output}")
    if args.imgsz <= 0 or args.imgsz % 32:
        raise ValueError("imgsz必须是大于0的32倍数")
    if args.batch <= 0:
        raise ValueError("batch必须大于0")
    if args.workspace <= 0:
        raise ValueError("workspace必须大于0")
    output.parent.mkdir(parents=True, exist_ok=True)
    return model, output


def precision_argument(fp32):
    """兼容新旧Ultralytics：新版用quantize=16，旧版用half=True。"""
    if fp32:
        return {}
    try:
        from ultralytics.cfg import DEFAULT_CFG_DICT

        if "quantize" in DEFAULT_CFG_DICT:
            return {"quantize": 16}
    except (ImportError, TypeError):
        pass
    return {"half": True}


def validate_engine(path):
    """用系统TensorRT反序列化一次，确认文件不是空壳或损坏计划。"""
    try:
        import tensorrt as trt
    except ImportError:
        print("提示: Python TensorRT不可导入，跳过反序列化检查")
        return

    logger = trt.Logger(trt.Logger.WARNING)
    with path.open("rb") as stream, trt.Runtime(logger) as runtime:
        engine = runtime.deserialize_cuda_engine(stream.read())
    if engine is None:
        raise RuntimeError(f"TensorRT无法反序列化导出文件: {path}")

    tensors = []
    for index in range(engine.num_io_tensors):
        name = engine.get_tensor_name(index)
        mode = engine.get_tensor_mode(name)
        shape = tuple(engine.get_tensor_shape(name))
        dtype = engine.get_tensor_dtype(name)
        tensors.append(f"{name}: mode={mode}, shape={shape}, dtype={dtype}")
    print("TensorRT反序列化检查通过:")
    for tensor in tensors:
        print(f"  {tensor}")


def main():
    args = parse_args()
    model_path, output_path = check_arguments(args)
    try:
        import torch
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError(
            "缺少转换依赖：需要与JetPack/CUDA匹配的torch和ultralytics"
        ) from exc

    if not torch.cuda.is_available():
        raise RuntimeError("PyTorch没有识别到CUDA，禁止在CPU上生成TensorRT engine")

    print(f"输入模型: {model_path}")
    print(
        f"导出参数: imgsz={args.imgsz}, batch={args.batch}, "
        f"precision={'FP32' if args.fp32 else 'FP16'}, "
        f"workspace={args.workspace:g}GiB, device=0"
    )
    model = YOLO(str(model_path))
    exported = model.export(
        format="engine",
        imgsz=args.imgsz,
        batch=args.batch,
        dynamic=False,
        device=0,
        workspace=args.workspace,
        simplify=False,
        verbose=True,
        **precision_argument(args.fp32),
    )
    generated_path = Path(str(exported)).expanduser().resolve()
    if not generated_path.is_file():
        raise RuntimeError(f"Ultralytics报告导出完成，但文件不存在: {generated_path}")
    if generated_path != output_path:
        shutil.copy2(generated_path, output_path)
    if not output_path.is_file() or output_path.stat().st_size == 0:
        raise RuntimeError(f"导出的engine不存在或为空: {output_path}")

    validate_engine(output_path)
    print(
        f"转换完成: {output_path} "
        f"({output_path.stat().st_size / 1024 / 1024:.1f} MiB)"
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        print(f"模型转换失败: {exc}", file=sys.stderr)
        raise SystemExit(1)
