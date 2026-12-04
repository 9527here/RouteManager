"""在物理线程以外打包和发布完整曝光组，队列只保留最新的待发组。"""

import threading


class CameraDelivery:
    def __init__(self, prepare):
        self._prepare = prepare
        self._condition = threading.Condition()
        self._sending = threading.Lock()
        self._generation = 0
        self._pending = None
        self._completed = []
        self._error = None
        self._closed = False
        self._overwritten = 0
        self._thread = threading.Thread(target=self._run, name="camera-delivery", daemon=True)
        self._thread.start()

    def submit(self, stamp, frames, preview, preview_meta):
        with self._condition:
            if self._pending is not None:
                self._overwritten += 1
            self._pending = (self._generation, stamp, frames, preview, preview_meta)
            self._condition.notify()

    def poll(self):
        with self._condition:
            completed, self._completed = self._completed, []
            return completed, self._overwritten, self._error

    def reset(self):
        # 等正在发送的一组结束，丢弃仍在建包或排队的旧回合图像。
        with self._sending, self._condition:
            self._generation += 1
            self._pending = None
            self._completed.clear()
            self._error = None

    def close(self):
        self.reset()
        with self._condition:
            self._closed = True
            self._condition.notify()
        self._thread.join()

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closed or self._pending is not None)
                if self._closed:
                    return
                job, self._pending = self._pending, None
            generation, stamp, frames, preview, preview_meta = job
            try:
                send = self._prepare(stamp, frames, preview, preview_meta)
                with self._sending:
                    if generation == self._generation:
                        send()
                        roles = tuple(frame[0].frame_id.removesuffix("_optical") for frame in frames)
                        with self._condition:
                            self._completed.append((stamp, roles))
            except Exception as exc:
                with self._condition:
                    if generation == self._generation:
                        self._error = exc
