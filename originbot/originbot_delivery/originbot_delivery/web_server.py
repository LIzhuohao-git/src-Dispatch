#!/usr/bin/env python3

import functools
import http.server
import json
import os
import re
import subprocess
import threading

import rclpy
from rclpy.node import Node


class WebHandler(http.server.SimpleHTTPRequestHandler):
    """静态页面 + 少量本机管理接口。

    /api/fleet/restart 只重启 systemd 里的整车服务；ROS_DOMAIN_ID 这类
    启动期环境变量无法在运行中的进程里修改，必须由服务管理器重启整栈。
    """

    def log_message(self, format, *args):
        return

    def _send_json(self, status, payload):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)
        self.wfile.flush()

    def do_POST(self):
        path = self.path.split("?", 1)[0].rstrip("/")
        if path != "/api/fleet/restart":
            self.send_error(404, "Not Found")
            return
        self._handle_fleet_restart()

    def _handle_fleet_restart(self):
        # 自定义头会触发跨域预检；没有 OPTIONS 处理，别的网页无法静默调用
        if self.headers.get("X-Fleet-Action") != "restart":
            self._send_json(403, {"ok": False, "message": "缺少请求头"})
            return
        service = os.environ.get("ORIGINBOT_SERVICE_NAME", "originbot-delivery")
        if not re.fullmatch(r"[A-Za-z0-9_.@-]+", service):
            self._send_json(400, {"ok": False, "message": "服务名非法"})
            return
        if os.geteuid() != 0:
            self._send_json(
                403,
                {
                    "ok": False,
                    "message": "重启整车服务需要 root 权限；请用 sudo systemctl restart "
                    + service,
                },
            )
            return
        try:
            active = subprocess.run(
                ["systemctl", "is-active", "--quiet", service],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )
        except OSError as exc:
            self._send_json(
                500,
                {"ok": False, "message": f"无法调用 systemctl：{exc}"},
            )
            return
        if active.returncode != 0:
            self._send_json(
                409,
                {
                    "ok": False,
                    "message": f"{service} 未在 systemd 中运行；请手动重启 launch。",
                },
            )
            return

        # 先回包，再延迟重启；否则 systemd 会把当前 HTTP 连接一起杀掉。
        self._send_json(
            200,
            {
                "ok": True,
                "message": "整车服务重启中；页面会断开，约 10 秒后刷新即可。",
            },
        )

        def _restart():
            subprocess.Popen(
                # --no-block 先把重启任务排进 systemd 就返回；否则 systemd
                # 停服务时会把正在执行的 systemctl 自己也杀掉。
                ["systemctl", "--no-block", "restart", service],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )

        timer = threading.Timer(0.8, _restart)
        timer.daemon = True
        timer.start()


class WebServer(Node):
    def __init__(self):
        super().__init__("delivery_web_server")
        self.declare_parameter("port", 8080)
        self.declare_parameter("www_root", "")

        port = int(self.get_parameter("port").value)
        www_root = self.get_parameter("www_root").value
        if not www_root:
            from ament_index_python.packages import get_package_share_directory

            www_root = os.path.join(
                get_package_share_directory("originbot_delivery"),
                "static",
            )

        handler = functools.partial(WebHandler, directory=www_root)
        self.httpd = http.server.ThreadingHTTPServer(("0.0.0.0", port), handler)
        self.thread = threading.Thread(
            target=self.httpd.serve_forever, name="delivery-web", daemon=True
        )
        self.thread.start()
        self.get_logger().info(f"Web UI listening on http://0.0.0.0:{port}")

    def shutdown(self):
        self.httpd.shutdown()
        self.httpd.server_close()


def main(args=None):
    rclpy.init(args=args)
    node = WebServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
