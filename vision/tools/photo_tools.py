#!/usr/bin/env python3
"""从一个视频或目录内的每个视频均匀截取固定数量的图片。

默认从每个视频的首帧到末帧均匀选择50个不同帧，图片保存到
new_gc/photos/<视频名>/。视频少于目标数量时会明确报错，不重复图片凑数。
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
VIDEO_SUFFIXES = {".mp4", ".avi", ".mov", ".mkv", ".m4v"}


def parse_args():
    parser = argparse.ArgumentParser(description="把每个视频均匀截取成50张图片")
    parser.add_argument("inputs", nargs="+", type=Path, help="视频文件或视频目录")
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "photos",
        help="图片输出根目录，默认 new_gc/photos",
    )
    parser.add_argument("--count", type=int, default=50, help="每个视频导出张数")
    parser.add_argument(
        "--quality", type=int, default=95, help="JPEG质量，范围1~100"
    )
    parser.add_argument(
        "--recursive", action="store_true", help="递归搜索输入目录的子目录"
    )
    return parser.parse_args()


def discover_videos(inputs, recursive=False):
    """展开文件/目录参数并去重，结果按路径排序，保证每次处理顺序一致。"""
    videos = []
    for raw_path in inputs:
        path = raw_path.expanduser().resolve()
        if path.is_file():
            if path.suffix.lower() not in VIDEO_SUFFIXES:
                raise ValueError(f"不支持的视频格式: {path}")
            videos.append(path)
            continue
        if path.is_dir():
            iterator = path.rglo加b("*") if recursive else path.glob("*")
            videos.extend(
                item.resolve()
                for item in iterator
                if item.is_file() and item.suffix.lower() in VIDEO_SUFFIXES
            )
            continue
        raise FileNotFoundError(f"输入不存在: {path}")
    unique = sorted(set(videos), key=lambda item: str(item))
    if not unique:
        raise ValueError("没有找到可处理的视频")
    return unique


def reliable_frame_count(video_path):
    """优先使用容器帧数；容器没有帧数时顺序读取一次进行统计。"""
    capture = cv2.VideoCapture(str(video_path))
    try:
        if not capture.isOpened():
            raise RuntimeError(f"视频打不开: {video_path}")
        reported = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        if reported > 0:
            return reported
        count = 0
        while True:
            ok, _ = capture.read()
            if not ok:
                break
            count += 1
        return count
    finally:
        capture.release()


def sample_indices(total_frames, count):
    """计算首尾覆盖、间隔尽量相等且不重复的目标帧编号。"""
    if count <= 0:
        raise ValueError("截取数量必须大于0")
    if total_frames < count:
        raise ValueError(
            f"视频只有{total_frames}帧，无法截取{count}张不同图片"
        )
    indices = np.rint(np.linspace(0, total_frames - 1, count)).astype(int)
    if len(set(indices.tolist())) != count:
        raise RuntimeError("无法生成不重复的均匀帧编号")
    return indices.tolist()


def extract_video(video_path, output_root, count=50, quality=95):
    """顺序解码一次视频，并在目标帧位置写出JPEG图片。"""
    total_frames = reliable_frame_count(video_path)
    targets = sample_indices(total_frames, count)
    target_set = set(targets)
    output_dir = output_root / video_path.stem
    output_dir.mkdir(parents=True, exist_ok=True)

    capture = cv2.VideoCapture(str(video_path))
    saved = []
    frame_index = 0
    try:
        if not capture.isOpened():
            raise RuntimeError(f"视频打不开: {video_path}")
        while frame_index <= targets[-1]:
            ok, frame = capture.read()
            if not ok or frame is None:
                break
            if frame_index in target_set:
                sequence = len(saved) + 1
                filename = (
                    f"{video_path.stem}_{sequence:03d}_frame_{frame_index:06d}.jpg"
                )
                destination = output_dir / filename
                written = cv2.imwrite(
                    str(destination),
                    frame,
                    [cv2.IMWRITE_JPEG_QUALITY, int(quality)],
                )
                if not written:
                    raise OSError(f"图片写入失败: {destination}")
                saved.append(destination)
            frame_index += 1
    finally:
        capture.release()

    if len(saved) != count:
        raise RuntimeError(
            f"{video_path.name}标称{total_frames}帧，但实际只导出"
            f"{len(saved)}/{count}张；视频可能不完整"
        )
    print(
        f"完成: {video_path.name} -> {output_dir} "
        f"({count}张，源视频{total_frames}帧)"
    )
    return saved


def main():
    args = parse_args()
    try:
        if not 1 <= args.quality <= 100:
            raise ValueError("--quality 必须在1到100之间")
        videos = discover_videos(args.inputs, args.recursive)
        output_root = args.output.expanduser().resolve()
        output_root.mkdir(parents=True, exist_ok=True)
        total_images = 0
        for video in videos:
            total_images += len(
                extract_video(video, output_root, args.count, args.quality)
            )
        print(f"全部完成: {len(videos)}个视频，共{total_images}张图片")
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"!! 截图失败: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
