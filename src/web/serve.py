#!/usr/bin/env python3
"""车机看板静态页：默认 http://0.0.0.0:8090"""
from __future__ import annotations

import argparse
import errno
import os
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer


def find_web_root() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    if os.path.isfile(os.path.join(here, "index.html")):
        return here
    try:
        from ament_index_python.packages import get_package_share_directory

        share = os.path.join(get_package_share_directory("svtrobo_swerve"), "web")
        if os.path.isfile(os.path.join(share, "index.html")):
            return share
    except Exception:
        pass
    return here


def main() -> None:
    parser = argparse.ArgumentParser(description="Serve src/web dashboard")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8090)
    args = parser.parse_args()

    root = find_web_root()
    if not os.path.isfile(os.path.join(root, "index.html")):
        raise SystemExit("找不到看板 index.html（root=%s）" % root)
    os.chdir(root)

    class Handler(SimpleHTTPRequestHandler):
        def log_message(self, fmt: str, *log_args) -> None:
            print("[%s] %s" % (self.log_date_time_string(), fmt % log_args))

    class ReuseHTTPServer(ThreadingHTTPServer):
        allow_reuse_address = True

    try:
        httpd = ReuseHTTPServer((args.host, args.port), Handler)
    except OSError as e:
        if e.errno in (errno.EADDRINUSE, getattr(errno, "WSAEADDRINUSE", -1)):
            print(
                "车机看板端口 %s:%d 已被占用，跳过本次启动；"
                "请直接访问已有页面，或改端口 web_port:=xxxx / 关掉旧进程："
                "  fuser -k %d/tcp" % (args.host, args.port, args.port)
            )
            # 退出码 0：bringup 不报 process has died
            return
        raise

    print("车机看板: http://%s:%d/  (本机可用 http://127.0.0.1:%d/)" % (
        args.host, args.port, args.port))
    print("静态目录: %s" % root)
    print("需另开: ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nstopped")


if __name__ == "__main__":
    main()
