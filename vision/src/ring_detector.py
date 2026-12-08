"""将 ``tools/ring_check1.py`` 封装为状态机可直接调用的圆环检测器。

物料仍由 TensorRT YOLO Engine 识别；本模块只负责圆环1、2、3。检测函数
直接处理相机当前帧，不启动子进程、不读取磁盘图片，因此适合闭环纠偏反复调用。
"""
from dataclasses import dataclass

from tools import ring_check1


@dataclass(frozen=True)
class RingCheck1Config:
    """``ring_check1.analyze`` 的实车参数。

    参数默认值与 ``tools/ring_check1.py`` 的命令行默认值保持一致。排列恢复保持
    开启：当内部数字较弱、但三个圆环的尺寸和空间关系可靠时，可按顺序恢复
    圆环1、2、3；后续仍会再次验证圆环2确实位于圆环1与圆环3之间。
    """

    no_relight: bool = False
    major_lo: float = ring_check1.MAJOR_LO
    major_hi: float = ring_check1.MAJOR_HI
    axis_ratio_lo: float = ring_check1.AXIS_RATIO_LO
    marker_axis_ratio_lo: float = ring_check1.MARKER_AXIS_RATIO_LO
    group_dist: float = ring_check1.GROUP_DIST
    min_rings: int = ring_check1.MIN_RINGS
    cover_lo: float = ring_check1.COVER_LO
    cover_hi: float = ring_check1.COVER_HI
    morph_kernel: int = ring_check1.MORPH_KERNEL
    adapt_block: int = ring_check1.ADAPT_BLOCK
    adapt_c: float = ring_check1.ADAPT_C
    digit_min_confidence: float = 0.0
    soft_match_min: float = ring_check1.SOFT_MATCH_MIN
    soft_match_margin: float = ring_check1.SOFT_MATCH_MARGIN
    no_order_recovery: bool = False
    keep_unknown: bool = False


@dataclass(frozen=True)
class RingDetection:
    """状态机需要的单个圆环结果，坐标均对应输入原图。"""

    number: int
    center: tuple
    outer: tuple
    confidence: float


class RingCheck1Detector:
    """在进程内调用 ``ring_check1.analyze``，返回按编号索引的圆环。"""

    def __init__(self, config=None):
        self.config = config or RingCheck1Config()

    def detect(self, frame):
        results, _ellipses, _analysis_frame = ring_check1.analyze(
            frame, self.config
        )
        rings = {}
        for center, outer, _inner, _count, _points, digit, _box, confidence in results:
            if digit not in {"1", "2", "3"}:
                continue
            number = int(digit)
            rings[number] = RingDetection(
                number=number,
                center=(float(center[0]), float(center[1])),
                outer=(float(outer[0]), float(outer[1]), float(outer[2])),
                confidence=float(confidence),
            )
        return rings
