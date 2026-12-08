import numpy as np

import config.settings as C
import src.detector as detector_module
from src.detector import YOLOBackend, class_confidence_threshold


def test_light_blue_uses_strict_class_threshold():
    """浅蓝物料必须达到0.90，不能退回通用0.25阈值。"""
    assert C.CLASS_NAMES[5] == "object_light_blue"
    assert class_confidence_threshold(5) == 0.90


def test_black_uses_strict_class_threshold():
    """黑色物料必须达到0.90，不能退回通用0.25阈值。"""
    assert C.CLASS_NAMES[6] == "object_black"
    assert class_confidence_threshold(6) == 0.90


def test_other_classes_keep_global_inference_threshold():
    """单类别规则不能误改其他物料和圆环的推理阈值。"""
    for class_id in C.CLASS_NAMES:
        if class_id not in (5, 6):
            assert class_confidence_threshold(class_id) == C.INFERENCE_CONFIDENCE


def test_backend_discards_strict_classes_below_090(monkeypatch):
    """验证阈值实际位于所有调用者共用的后端输出路径中。"""
    class FakeRunner:
        def preprocess(self, _frame):
            return object(), 1.0, 0, 0

        def infer(self, _blob):
            return [object()]

    monkeypatch.setattr(
        detector_module,
        "postprocess",
        lambda *_args: [
            (5, 0.89, (1, 2, 3, 4)),
            (5, 0.90, (5, 6, 7, 8)),
            (6, 0.89, (9, 10, 11, 12)),
            (6, 0.90, (13, 14, 15, 16)),
            (1, 0.80, (17, 18, 19, 20)),
        ],
    )
    backend = object.__new__(YOLOBackend)
    backend.runner = FakeRunner()
    results = backend._infer_engine(np.zeros((8, 8, 3), dtype=np.uint8), None)

    assert [(item.cls_id, item.conf) for item in results] == [
        (5, 0.90),
        (6, 0.90),
        (1, 0.80),
    ]
