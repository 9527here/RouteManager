"""礼嘉旁观页。只从同机 Isaac 实例读取现有画面，不持有控制器。"""

import argparse
import json
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlencode, urlsplit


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

    def viewport_stream(self):
        # 每次浏览器重连都取当前实例，Isaac 重启后旧会话 ID 会失效。
        session = self.sim_json("/viewer/session")["id"]
        conn = HTTPConnection("127.0.0.1", self.server.sim_port, timeout=10)
        try:
            conn.request("GET", "/viewer/stream.mjpg?" + urlencode({"session": session}))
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
            path = urlsplit(self.path).path
            if path == "/":
                self.send_body(200, "text/html; charset=utf-8", self.server.page)
            elif path == "/live.mjpg":
                self.viewport_stream()
            elif path == "/state":
                meta = self.sim_json("/viewer/state")["viewport"]
                if not meta:
                    raise ValueError("等待首帧")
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
    args = parser.parse_args()
    with ThreadingHTTPServer((args.bind, args.port), Observer) as server:
        server.sim_port = args.sim_port
        server.page = Path(__file__).with_name("observer.html").read_bytes()
        server.serve_forever()
