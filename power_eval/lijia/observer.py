"""礼嘉旁观页。只从同机 Isaac 实例读取现有画面，不持有控制器。"""

import argparse
import json
from html import escape
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlencode, urlsplit


class Observer(BaseHTTPRequestHandler):
    def log_request(self, code="-", size="-"):
        if isinstance(code, int) and code >= 400:
            super().log_request(code, size)

    def send_body(self, code, mime, body):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def sim_json(self, path):
        conn = HTTPConnection("127.0.0.1", self.server.sim_port, timeout=5)
        try:
            conn.request("GET", path)
            reply = conn.getresponse()
            if reply.status != 200:
                raise ValueError("实例尚未就绪")
            return json.load(reply)
        finally:
            conn.close()

    def viewport_stream(self, path):
        # 每次浏览器重连都取当前实例，Isaac 重启后旧会话 ID 会失效。
        session = self.sim_json("/viewer/session")["id"]
        conn = HTTPConnection("127.0.0.1", self.server.sim_port, timeout=10)
        try:
            conn.request("GET", path + "?" + urlencode({"session": session}))
            stream = conn.getresponse()
            if stream.status != 200:
                raise ValueError("实时流尚未就绪")
            self.send_response(200)
            self.send_header("Content-Type", stream.getheader("Content-Type"))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.connection.settimeout(10)
            try:
                while chunk := stream.read1(64 * 1024):
                    self.wfile.write(chunk)
            except (OSError, HTTPException):
                # 上下游任一端断开就结束这次流，已发过的 HTTP 响应不能再写错误页。
                return
        finally:
            conn.close()

    def do_GET(self):
        try:
            url = urlsplit(self.path)
            path = url.path
            if path == "/":
                self.send_body(200, "text/html; charset=utf-8", self.server.page)
            elif path == "/stations":
                self.send_body(200, "text/html; charset=utf-8", self.server.stations)
            elif path == "/agent.zip" and self.server.agent_package:
                self.send_body(200, "application/zip", self.server.agent_package.read_bytes())
            elif path == "/live.mjpg":
                self.viewport_stream("/viewer/stream.mjpg")
            elif path == "/wrist.mjpg" and self.server.wrist_view:
                self.viewport_stream("/viewer/wrist.mjpg")
            elif path == "/state":
                view = parse_qs(url.query).get("view", ["viewport"])
                if view == ["wrist"] and self.server.wrist_view:
                    upstream = "/viewer/wrist-state"
                elif view == ["viewport"]:
                    upstream = "/viewer/state"
                else:
                    self.send_error(404)
                    return
                meta = self.sim_json(upstream)["viewport"]
                if not meta:
                    raise ValueError("等待首帧")
                if self.server.camera_state:
                    meta["robot_cameras"] = self.sim_json("/sim/camera_state")
                self.send_body(200, "application/json", json.dumps(meta).encode())
            else:
                self.send_error(404)
        except (BrokenPipeError, ConnectionResetError):
            return
        except (OSError, HTTPException, ValueError, KeyError):
            self.send_error(503, "Waiting for the Isaac viewport")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", required=True)
    parser.add_argument("--port", type=int, default=18776)
    parser.add_argument("--sim-port", type=int, default=18774)
    parser.add_argument("--scene-label")
    parser.add_argument("--camera-state", action="store_true", help="展示机载相机的实际渲染状态")
    parser.add_argument("--wrist-view", action="store_true", help="提供按需打开的 H012 右腕画面")
    parser.add_argument("--wrist-label", default="右腕 720p", help="右腕画面按钮和工位页的显示名称")
    parser.add_argument("--agent-package", type=Path, help="工位目录提供的 Agent 工具 ZIP")
    args = parser.parse_args()
    with ThreadingHTTPServer((args.bind, args.port), Observer) as server:
        server.sim_port = args.sim_port
        server.camera_state = args.camera_state
        server.wrist_view = args.wrist_view
        server.agent_package = args.agent_package.resolve(strict=True) if args.agent_package else None
        label = args.scene_label or ("礼嘉原始 3DGS" if args.sim_port == 18774 else "礼嘉工位")
        if args.sim_port in (18774, 18784):
            label += " · 七路常开"
        wrist_label = escape(args.wrist_label)
        page = Path(__file__).with_name("observer.html").read_text().replace("礼嘉工位", escape(label))
        page = page.replace("__WRIST_LABEL__", wrist_label)
        if args.wrist_view:
            page = page.replace('<body>', '<body data-wrist-view>')
        server.page = page.encode()
        server.stations = Path(__file__).with_name("stations.html").read_text().replace("__WRIST_LABEL__", wrist_label).encode()
        server.serve_forever()
