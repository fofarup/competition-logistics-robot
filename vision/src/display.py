"""HDMI 显示屏的非关键页面启动封装。

显示功能不能影响比赛动作：没有物理显示器、没有图形会话、浏览器缺失或
启动失败时一律返回 False，由状态机打印提示后继续执行后续流程。
"""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import config.settings as C


class _ManagedDisplay:
    """统一回收由显示模块启动的浏览器进程。"""

    process = None

    def close(self):
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=1.0)
        self.process = None


class KioskDisplay(_ManagedDisplay):
    def __init__(self, url, environ=None, process_factory=subprocess.Popen):
        self.url = str(url)
        self.environ = dict(os.environ if environ is None else environ)
        self.process_factory = process_factory
        self.process = None
        self.launcher = C.PROJECT_ROOT / "tools" / "kiosk.py"

    @staticmethod
    def has_connected_monitor(drm_root="/sys/class/drm"):
        """检查至少一个真实 DRM 接口已连接，排除只有远程虚拟桌面的情况。"""
        root = Path(drm_root)
        try:
            statuses = root.glob("card*-*/status")
            return any(
                path.read_text(encoding="ascii").strip() == "connected"
                for path in statuses
            )
        except OSError:
            return False

    def show(self):
        """按配置启动普通窗口或默认最大化窗口；显示异常不影响状态机。"""
        if self.process is not None and self.process.poll() is None:
            return True
        if not self.has_connected_monitor():
            print("!! 未检测到已连接的HDMI显示器，跳过本机页面显示")
            return False
        if not (self.environ.get("DISPLAY") or self.environ.get("WAYLAND_DISPLAY")):
            print("!! 当前进程不在图形桌面会话中，跳过本机页面显示")
            return False
        if not self.launcher.is_file():
            print(f"!! 页面启动器不存在，跳过显示: {self.launcher}")
            return False
        command = [
            sys.executable,
            str(self.launcher),
            "--url",
            self.url,
            "--once",
            "--wait-timeout",
            "2",
            "--kiosk" if C.DISPLAY_KIOSK_MODE else "--windowed",
        ]
        try:
            self.process = self.process_factory(
                command,
                env=self.environ,
                start_new_session=True,
                # Chrome会尝试访问联网服务并打印SSL/DBus诊断；这些内容与
                # 本地相机页无关，不能淹没底盘和机械臂的关键动作日志。
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            deadline = time.monotonic() + C.KIOSK_STARTUP_GRACE_S
            while time.monotonic() < deadline:
                code = self.process.poll()
                if code is not None:
                    print(f"!! 页面浏览器启动失败（退出码{code}），继续后续流程")
                    self.process = None
                    return False
                time.sleep(0.05)
            mode = "可缩放的最大化窗口" if C.DISPLAY_KIOSK_MODE else "调试最大化窗口"
            print(f"✓ HDMI显示屏已启动{mode}: {self.url}")
            return True
        except (OSError, RuntimeError, ValueError) as exc:
            print(f"!! 页面显示启动失败: {exc}，继续后续流程")
            self.process = None
            return False



class CameraPreviewDisplay(_ManagedDisplay):
    """在当前图形桌面自动打开下置相机网页。

    不检查物理 DRM 接口：开发时 Nano 常通过 NoMachine/X11 虚拟桌面运行，
    只要 main.py 继承了 DISPLAY/WAYLAND_DISPLAY 就弹出预览。systemd 的
    纯后台环境没有图形变量时安全跳过，网页仍可从其它电脑打开。
    """

    def __init__(
        self,
        url,
        environ=None,
        process_factory=subprocess.Popen,
        browser_finder=None,
    ):
        self.url = str(url)
        self.environ = dict(os.environ if environ is None else environ)
        self.process_factory = process_factory
        self.browser_finder = browser_finder or self._find_browser
        self.process = None

    @staticmethod
    def _find_browser():
        for name in ("google-chrome-stable", "chromium", "chromium-browser"):
            path = shutil.which(name)
            if path:
                return path
        raise FileNotFoundError("未找到 Google Chrome/Chromium")

    def show(self):
        if self.process is not None and self.process.poll() is None:
            return True
        if not (
            self.environ.get("DISPLAY") or self.environ.get("WAYLAND_DISPLAY")
        ):
            print(f"!! 当前没有图形桌面，不能自动弹出相机画面；请打开 {self.url}")
            return False
        try:
            browser = self.browser_finder()
            profile = C.PROJECT_ROOT / ".camera-preview-profile"
            command = [
                browser,
                f"--user-data-dir={profile}",
                f"--app={self.url}",
                "--window-size=960,600",
                "--no-first-run",
                "--no-default-browser-check",
                "--noerrdialogs",
                "--disable-session-crashed-bubble",
            ]
            self.process = self.process_factory(
                command,
                env=self.environ,
                start_new_session=True,
                # 预览只访问本机HTTP页面；忽略Chrome联网服务产生的
                # SSL/DBus诊断，保留终端给机器人动作和故障信息。
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            deadline = time.monotonic() + C.CAMERA_PREVIEW_STARTUP_GRACE_S
            while time.monotonic() < deadline:
                code = self.process.poll()
                if code is not None:
                    print(f"!! 相机预览窗口启动失败（退出码{code}），状态机继续")
                    self.process = None
                    return False
                time.sleep(0.05)
            print(f"✓ 已自动打开下置相机实时画面: {self.url}")
            return True
        except (OSError, RuntimeError, ValueError) as exc:
            print(f"!! 相机预览窗口启动失败: {exc}，状态机继续")
            self.process = None
            return False
