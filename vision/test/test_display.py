from pathlib import Path

import config.settings as C
from src.display import CameraPreviewDisplay, KioskDisplay
from tools.kiosk import browser_command


def test_connected_monitor_reads_real_drm_status_files(tmp_path):
    connector = tmp_path / "card1-HDMI-A-1"
    connector.mkdir()
    (connector / "status").write_text("connected\n", encoding="ascii")
    assert KioskDisplay.has_connected_monitor(tmp_path) is True
    (connector / "status").write_text("disconnected\n", encoding="ascii")
    assert KioskDisplay.has_connected_monitor(tmp_path) is False


class FakeProcess:
    def __init__(self, returncode=None):
        self.returncode = returncode

    def poll(self):
        return self.returncode


def test_display_success_is_reported_without_blocking_state_machine(monkeypatch):
    monkeypatch.setattr(C, "KIOSK_STARTUP_GRACE_S", 0.0)
    monkeypatch.setattr(C, "DISPLAY_KIOSK_MODE", False)
    monkeypatch.setattr(
        KioskDisplay, "has_connected_monitor", staticmethod(lambda: True)
    )
    calls = []

    def factory(command, **kwargs):
        calls.append((command, kwargs))
        return FakeProcess()

    display = KioskDisplay(
        "http://127.0.0.1:8000/",
        environ={"DISPLAY": ":0"},
        process_factory=factory,
    )
    assert display.show() is True
    assert calls
    assert str(Path(C.PROJECT_ROOT) / "tools" / "kiosk.py") in calls[0][0]
    assert "--windowed" in calls[0][0]


def test_debug_browser_is_maximized_but_not_kiosk():
    command = browser_command("/usr/bin/chromium", "http://127.0.0.1:8000/", False)
    assert "--start-maximized" in command
    assert "--new-window" in command
    assert "--kiosk" not in command


def test_competition_browser_starts_maximized_but_remains_closeable():
    command = browser_command("/usr/bin/chromium", "http://127.0.0.1:8000/", True)
    assert "--start-maximized" in command
    assert "--app=http://127.0.0.1:8000/" in command
    assert "--kiosk" not in command


def test_missing_monitor_skips_before_starting_browser(monkeypatch):
    monkeypatch.setattr(
        KioskDisplay, "has_connected_monitor", staticmethod(lambda: False)
    )

    def forbidden_factory(*_args, **_kwargs):
        raise AssertionError("browser must not start")

    display = KioskDisplay(
        "http://127.0.0.1:8000/",
        environ={"DISPLAY": ":0"},
        process_factory=forbidden_factory,
    )
    assert display.show() is False


def test_camera_preview_automatically_opens_in_virtual_desktop(monkeypatch):
    monkeypatch.setattr(C, "CAMERA_PREVIEW_STARTUP_GRACE_S", 0.0)
    calls = []

    def factory(command, **kwargs):
        calls.append((command, kwargs))
        return FakeProcess()

    preview = CameraPreviewDisplay(
        "http://127.0.0.1:8000/camera",
        environ={"DISPLAY": ":1001"},
        process_factory=factory,
        browser_finder=lambda: "/usr/bin/chromium",
    )
    assert preview.show() is True
    assert "--app=http://127.0.0.1:8000/camera" in calls[0][0]


def test_camera_preview_without_graphical_session_skips_safely():
    def forbidden_factory(*_args, **_kwargs):
        raise AssertionError("browser must not start")

    preview = CameraPreviewDisplay(
        "http://127.0.0.1:8000/camera",
        environ={},
        process_factory=forbidden_factory,
    )
    assert preview.show() is False
