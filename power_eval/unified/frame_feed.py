"""原生视口最新一帧的内存广播。慢浏览器直接取最新帧，不反压物理线程。"""

import threading


class FrameFeed:
    def __init__(self):
        self.condition = threading.Condition()
        self.jpeg = None
        self.meta = {}
        self.performance = {}
        self.readers = 0
        self.closed = False

    def publish(self, jpeg, meta):
        with self.condition:
            self.jpeg, self.meta = jpeg, meta
            self.condition.notify_all()

    def state(self):
        with self.condition:
            return {
                "viewport": self.meta,
                "performance": self.performance,
                "stream": True,
            }

    def serve(self, handler):
        handler.send_response(200)
        handler.send_header(
            "Content-Type", "multipart/x-mixed-replace; boundary=viewport"
        )
        handler.send_header("Cache-Control", "no-store")
        handler.end_headers()
        with self.condition:
            self.readers += 1
        last = 0
        try:
            handler.connection.settimeout(5)
            handler.wfile.write(b"--viewport\r\n")
            while True:
                with self.condition:
                    self.condition.wait_for(
                        lambda seen=last: (
                            self.closed or self.meta.get("frame", 0) != seen
                        ),
                        timeout=2.0,
                    )
                    if self.closed:
                        break
                    jpeg = self.jpeg
                    last = self.meta.get("frame", 0)
                if jpeg:
                    header = f"Content-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\nX-Frame: {last}\r\n\r\n"
                    handler.wfile.write(
                        header.encode("ascii") + jpeg + b"\r\n--viewport\r\n"
                    )
                    handler.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        finally:
            with self.condition:
                self.readers -= 1

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()
