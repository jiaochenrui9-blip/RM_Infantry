# -*- coding: utf-8 -*-
"""
RM-Tuner 入口：起本地服务，再用 Edge（没有就 Chrome）的应用模式开一个独立窗口。窗口关了程序就退出。

    python main.py            正常用
    python main.py --serve    只起服务、不开窗口（开发时用浏览器访问打印出来的地址，Ctrl+C 退出）
"""

import argparse
import os
import shutil
import subprocess
import tempfile
import time
import webbrowser
from pathlib import Path

from tuner import server


def find_browser():
    pf86 = os.environ.get("PROGRAMFILES(X86)", r"C:\Program Files (x86)")
    pf = os.environ.get("PROGRAMFILES", r"C:\Program Files")
    local = os.environ.get("LOCALAPPDATA", "")
    candidates = [
        Path(pf86, r"Microsoft\Edge\Application\msedge.exe"),
        Path(pf, r"Microsoft\Edge\Application\msedge.exe"),
        Path(local, r"Microsoft\Edge\Application\msedge.exe"),
        Path(pf, r"Google\Chrome\Application\chrome.exe"),
        Path(pf86, r"Google\Chrome\Application\chrome.exe"),
        Path(local, r"Google\Chrome\Application\chrome.exe"),
    ]
    for c in candidates:
        if c.is_file():
            return str(c)
    return shutil.which("msedge") or shutil.which("chrome")


def open_window(url: str) -> bool:
    exe = find_browser()
    if not exe:
        webbrowser.open(url)
        return False
    # 单独的用户目录：和平时用的浏览器分开，窗口大小、界面设置能记住
    profile = Path(os.environ.get("LOCALAPPDATA", tempfile.gettempdir()), "RM-Tuner", "browser")
    subprocess.Popen([exe, f"--app={url}", f"--user-data-dir={profile}", "--no-first-run",
                      "--no-default-browser-check", "--window-size=1600,960"])
    return True


def main() -> None:
    ap = argparse.ArgumentParser(description="RM-Tuner 无线调参上位机")
    ap.add_argument("--serve", action="store_true", help="只起服务、不开窗口")
    ap.add_argument("--port", type=int, default=8765, help="本地端口，被占了会自动换一个")
    args = ap.parse_args()

    srv, hub, url = server.start(args.port)
    try:
        if args.serve:
            print(f"RM-Tuner 在 {url}，Ctrl+C 退出", flush=True)
            while True:
                time.sleep(1.0)
        open_window(url)
        # 窗口连上以后，所有窗口都断开 5 s（刷新页面只断一下）就退出；30 s 还没有窗口连上，再用默认浏览器开一次
        deadline = time.monotonic() + 30.0
        fallback_done = False
        while True:
            time.sleep(0.5)
            if hub.client_count():
                continue
            now = time.monotonic()
            if hub.ever_client:
                if now - hub.last_seen > 5.0:
                    break
            elif now > deadline:
                if fallback_done:
                    break
                webbrowser.open(url)
                fallback_done = True
                deadline = now + 60.0
    except KeyboardInterrupt:
        pass
    finally:
        hub.close()
        srv.shutdown()


if __name__ == "__main__":
    main()
