"""HTTP 线程只交换普通 JSON，物理操作由实例主循环处理。"""

import json
import os
import queue
import shutil
import threading
from concurrent.futures import Future
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

from .contract import select
from .frame_feed import FrameFeed


class Api:
    def __init__(self, host, port, viewer=None, *, lan_address=None, downloads=None, wrist_view=False, observer_url=None):
        if wrist_view and viewer is None:
            raise ValueError("右腕旁观需要启用视口会话")
        self.lock = threading.Lock()
        self.requests = queue.Queue()
        self.feed = FrameFeed() if viewer is not None else None
        self.wrist_feed = FrameFeed() if wrist_view else None
        self.ready = False
        self.status = {"safety": "UNKNOWN", "error": "仿真正在启动"}
        self.snapshot = None
        self.camera_state = None
        self.downloads = downloads or {}
        api = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def reply(self, status, data):
                body = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                url = urlsplit(self.path)
                if url.path == "/" and observer_url:
                    self.send_response(302)
                    self.send_header("Location", observer_url)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                if url.path in api.downloads:
                    file, mime = api.downloads[url.path]
                    try:
                        stream = file.open("rb")
                    except FileNotFoundError:
                        return self.reply(503, {"error": "本次仿真的交付文件尚未就绪"})
                    with stream:
                        self.send_response(200)
                        self.send_header("Content-Type", mime)
                        self.send_header("Content-Length", str(os.fstat(stream.fileno()).st_size))
                        self.send_header("Cache-Control", "no-store")
                        self.end_headers()
                        try:
                            shutil.copyfileobj(stream, self.wfile, length=256 * 1024)
                        except (BrokenPipeError, ConnectionResetError):
                            pass
                    return
                viewer_enabled = viewer is not None and self.server is api.server and (
                    not lan_address or self.client_address[0].startswith("127.")
                )
                if url.path == "/viewer/session" and viewer_enabled:
                    return self.reply(200, viewer)
                if viewer_enabled:
                    feed = {
                        "/viewer/state": api.feed,
                        "/viewer/stream.mjpg": api.feed,
                        "/viewer/wrist-state": api.wrist_feed,
                        "/viewer/wrist.mjpg": api.wrist_feed,
                    }.get(url.path)
                    if feed is not None:
                        if not url.path.endswith(".mjpg"):
                            return self.reply(200, feed.state())
                        if parse_qs(url.query).get("session") != [viewer["id"]]:
                            return self.reply(409, {"error": "窗口已更换"})
                        return feed.serve(self)
                with api.lock:
                    ready, status, snap = api.ready, api.status.copy(), api.snapshot
                    cameras = api.camera_state
                if not ready:
                    return self.reply(503, {"error": status["error"] or "仿真未就绪"})
                if url.path == "/sim/status":
                    return self.reply(200, status)
                if url.path == "/sim/camera_state":
                    if snap is None or cameras is None:
                        return self.reply(503, {"error": status["error"] or "等待相机采样"})
                    return self.reply(200, cameras)
                if url.path != "/sim/ground_truth":
                    return self.reply(404, {"error": "未知接口"})
                if snap is None:
                    return self.reply(500, {"error": status["error"]})
                try:
                    query = parse_qs(url.query, keep_blank_values=True, strict_parsing=True) if url.query else {}
                    if set(query) - {"object_ids"}:
                        raise ValueError("仅支持 object_ids 查询参数")
                    result = select(snap, query.get("object_ids", []))
                except ValueError as exc:
                    return self.reply(400, {"error": str(exc)})
                return self.reply(200, result)

            def do_POST(self):
                if self.path != "/sim/reset":
                    return self.reply(404, {"error": "未知接口"})
                try:
                    size = int(self.headers.get("Content-Length", "0"))
                    if (
                        self.headers.get_content_type() != "application/json"
                        or not 0 < size <= 1048576
                    ):
                        raise ValueError("需要 application/json 请求正文")
                    data = json.loads(self.rfile.read(size))
                except (ValueError, UnicodeError) as exc:
                    return self.reply(400, {"error": str(exc)})
                with api.lock:
                    if not api.ready:
                        return self.reply(503, {"error": "仿真未就绪"})
                    future = Future()
                    api.requests.put((future, data))
                code, value = future.result()
                return self.reply(code, value)

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.listeners = [self.server]
        if lan_address and host not in ("", "0.0.0.0", lan_address):
            try:
                self.listeners.append(ThreadingHTTPServer((lan_address, self.server.server_port), Handler))
            except OSError:
                self.server.server_close()
                raise
        for listener in self.listeners:
            threading.Thread(target=listener.serve_forever, daemon=True).start()

    def update_camera_state(self, state):
        with self.lock:
            self.camera_state = state

    def publish(self, snapshot, safety, error):
        with self.lock:
            self.snapshot = snapshot
            self.ready = True
            self.status = {"safety": safety, "error": error}

    def unavailable(self, reason):
        with self.lock:
            self.ready = False
            self.status = {"safety": "UNKNOWN", "error": reason}

    def fault(self, reason):
        with self.lock:
            self.ready = True
            self.snapshot = None
            self.status = {"safety": "LOCKED", "error": reason}

    def close(self):
        if self.feed is not None:
            self.feed.close()
        if self.wrist_feed is not None:
            self.wrist_feed.close()
        self.unavailable("实例已停止")
        while not self.requests.empty():
            future, _ = self.requests.get_nowait()
            future.set_result((503, {"error": "实例已停止"}))
        for listener in self.listeners:
            listener.shutdown()
            listener.server_close()
