from urllib.request import urlopen

import numpy as np

from src.dashboard import (
    DashboardServer,
    TaskStatus,
    render_debug_page,
    render_page,
)
from src.task import parse_task_code


def test_competition_page_is_blank_until_task_code_arrives():
    status = TaskStatus()
    page = render_page(status)
    assert "<body></body>" in page
    assert "156+123+516+231" not in page
    assert "正确抓取数量" not in page
    assert "正确放置数量" not in page


def test_competition_page_shows_task_code_in_black_until_complete():
    status = TaskStatus()
    status.set_task(parse_task_code("156+123+516+231"))
    page = render_page(status)
    assert "156+123" in page
    assert "516+231" in page
    assert page.count('class="task-line"') == 2
    assert "page.height*0.4" in page
    assert "color:#000" in page
    assert "正确抓取数量" not in page
    assert "当前阶段" not in page
    # 中途动作照常校验并计数，但比赛页不显示任何运行状态。
    assert status.record_grab(1, 1, 1) is True
    assert status.record_grab(1, 2, 1) is False
    assert status.record_placement(1, 1, 1, 1) is True
    assert status.record_placement(1, 2, 5, 1) is False
    page = render_page(status)
    assert "156+123" in page
    assert "516+231" in page
    assert "正确抓取数量" not in page


def test_competition_page_keeps_task_code_on_mid_run_failure():
    status = TaskStatus()
    status.set_task(parse_task_code("156+123+516+231"))
    status.mark_failed("对齐失败")
    page = render_page(status)
    assert "156+123" in page
    assert "516+231" in page
    assert "正确抓取数量" not in page


def test_competition_page_shows_two_counts_after_returning_to_start_area():
    status = TaskStatus()
    status.set_task(parse_task_code("156+123+516+231"))
    assert status.record_grab(1, 1, 1) is True
    assert status.record_grab(2, 1, 5) is True
    assert status.record_placement(1, 1, 1, 1) is True
    assert status.record_placement(1, 3, 6, 3) is True
    status.mark_complete()
    snapshot = status.snapshot()
    assert snapshot["correct_grabs"] == 2
    assert snapshot["correct_placements"] == 2
    assert snapshot["completed"] is True
    page = render_page(status)
    assert "正确抓取数量：2个" in page
    assert "正确放置数量：2个" in page
    assert "156+123+516+231" not in page


def test_debug_page_keeps_full_diagnostics():
    status = TaskStatus()
    status.set_task(parse_task_code("156+123+516+231"))
    page = render_debug_page(status)
    assert "156+123+516+231" in page
    assert "第一批颜色" in page
    assert "当前阶段" in page
    assert "正确抓取数量" in page
    status.mark_complete()
    page = render_debug_page(status)
    assert "已返回启停区" in page
    assert "0 / 6" in page


class FakePreviewCamera:
    def read_latest(self, timeout=0.0):
        del timeout
        return np.zeros((24, 32, 3), np.uint8)


def test_dashboard_serves_blank_competition_home_and_debug_route():
    server = DashboardServer(TaskStatus(), host="127.0.0.1", port=0).start()
    try:
        base = f"http://127.0.0.1:{server.port}"
        with urlopen(f"{base}/", timeout=1) as response:
            assert "<body></body>" in response.read().decode("utf-8")
        with urlopen(f"{base}/debug", timeout=1) as response:
            page = response.read().decode("utf-8")
            assert "当前阶段" in page
            assert "智能搬运机器人" in page
    finally:
        server.close()


def test_dashboard_exposes_non_consuming_camera_preview_page_and_jpeg():
    server = DashboardServer(
        TaskStatus(), host="127.0.0.1", port=0, camera=FakePreviewCamera()
    ).start()
    try:
        base = f"http://127.0.0.1:{server.port}"
        with urlopen(f"{base}/camera", timeout=1) as response:
            page = response.read().decode("utf-8")
            assert "当前相机实时画面" in page
        with urlopen(f"{base}/camera/source", timeout=1) as response:
            assert response.read().decode("utf-8") == "下置相机"
        with urlopen(f"{base}/camera.jpg", timeout=1) as response:
            image = response.read()
            assert response.headers.get_content_type() == "image/jpeg"
            assert image.startswith(b"\xff\xd8")
        server.set_camera(FakePreviewCamera(), "侧边扫码相机（二维码）")
        with urlopen(f"{base}/camera/source", timeout=1) as response:
            assert response.read().decode("utf-8") == "侧边扫码相机（二维码）"
    finally:
        server.close()
