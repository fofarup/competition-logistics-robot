import pytest

import config.settings as C
from src.task import default_task_plan, parse_task_code


def test_parse_task_code_and_color_class_mapping():
    task = parse_task_code("156+123+516+231")
    assert task.groups == ("156", "123", "516", "231")
    assert task.first.colors == (1, 5, 6)
    assert task.first.color_names == ("红色", "黑色", "浅蓝色")
    assert task.first.class_ids == (1, 6, 5)
    assert task.second.colors == (5, 1, 6)
    assert task.second.ring_positions == (2, 3, 1)


@pytest.mark.parametrize(
    "code",
    [
        "",
        "123-123-123-123",
        "123+112+123+123",
        "789+123+123+123",
        "123+123+123",
    ],
)
def test_invalid_task_codes_are_rejected(code):
    with pytest.raises(ValueError):
        parse_task_code(code)


def test_default_task_is_explicitly_marked_as_fallback():
    task = default_task_plan()
    assert task.code == C.DEFAULT_TASK_CODE
    assert task.fallback is True


def test_task_code_accepts_qr_whitespace_and_full_width_plus():
    task = parse_task_code(" 156＋123\n＋516\t＋231 ")
    assert task.code == "156+123+516+231"
