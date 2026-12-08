#!/usr/bin/env python3
"""在 Nano 本机显示任务网页，支持普通窗口和默认最大化两种模式。

本脚本从 GNOME 图形会话启动，等待 main.py 的网页可访问后打开独立 Chrome
配置。默认模式由config/settings.py集中控制，也可通过命令行临时覆盖。
"""
import argparse
import shutil
import subprocess
import sys
import time
from pathlib import Path
from urllib.error import URLError
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import config.settings as C


def find_browser(explicit=None):
    if explicit:
        path = shutil.which(explicit) or explicit
        if Path(path).is_file():
            return str(path)
        raise FileNotFoundError(f"指定浏览器不存在: {explicit}")
    for name in ("google-chrome-stable", "chromium", "chromium-browser"):
        path = shutil.which(name)
        if path:
            return path
    raise FileNotFoundError("未找到 Google Chrome/Chromium")


def wait_for_page(url, timeout=None):
    deadline = None if timeout is None else time.monotonic() + timeout
    while deadline is None or time.monotonic() < deadline:
        try:
            with urlopen(url, timeout=1.0) as response:
                if response.status == 200:
                    return True
        except (OSError, URLError):
            pass
        time.sleep(0.5)
    return False


def browser_command(browser, url, kiosk):
    """生成浏览器命令；两种模式都保留窗口边框和控制按钮。"""
    profile_name = ".kiosk-profile" if kiosk else ".display-debug-profile"
    command = [
        browser,
        f"--user-data-dir={ROOT / profile_name}",
        "--no-first-run",
        "--no-default-browser-check",
        "--noerrdialogs",
        "--disable-session-crashed-bubble",
        "--disable-translate",
    ]
    if kiosk:
        command.extend(
            (
                f"--app={url}",
                "--start-maximized",
                "--disable-pinch",
                "--overscroll-history-navigation=0",
            )
        )
    else:
        command.extend(("--start-maximized", "--new-window", url))
    return command


def main():
    parser = argparse.ArgumentParser(description="new_gc HDMI任务页面启动器")
    parser.add_argument("--url", default="http://127.0.0.1:8000/")
    parser.add_argument("--browser")
    parser.add_argument("--wait-timeout", type=float)
    parser.add_argument("--once", action="store_true", help="浏览器退出后不重启")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--kiosk", dest="kiosk", action="store_true")
    mode.add_argument("--windowed", dest="kiosk", action="store_false")
    parser.set_defaults(kiosk=C.DISPLAY_KIOSK_MODE)
    args = parser.parse_args()
    browser = find_browser(args.browser)
    if not wait_for_page(args.url, args.wait_timeout):
        print(f"等待网页超时: {args.url}", file=sys.stderr)
        return 2
    command = browser_command(browser, args.url, args.kiosk)
    mode_label = "默认最大化窗口" if args.kiosk else "调试窗口"
    print(f"启动{mode_label}显示: {args.url}")
    result = subprocess.run(command, check=False)
    # 操作人员关闭窗口后保持关闭；显示窗口不参与机器人状态机控制。
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
