"""XRoboToolkit 位姿协议与接收缓冲；不依赖 Isaac。"""
import copy
from collections import deque
import json
import math
import socket
import threading
import time


def _vector(value, length):
    if not isinstance(value, list) or len(value) != length:
        raise ValueError('位姿/轴数组长度不符')
    result = [float(v) for v in value]
    if not all(math.isfinite(v) for v in result):
        raise ValueError('输入含非有限值')
    return result


def validate(payload):
    if not isinstance(payload, dict) or payload.get('schema') != 'xr_pose_v1':
        raise ValueError('未知 VR 位姿协议')
    result = {'schema': 'xr_pose_v1', 'session': str(payload['session']),
              'seq': int(payload['seq']), 'source_timestamp_ns': int(payload['source_timestamp_ns']),
              'source': str(payload.get('source', 'unknown')), 'controllers': {}}
    if not result['session'] or result['seq'] < 0 or result['source_timestamp_ns'] < 0:
        raise ValueError('输入时序字段无效')
    for key in ('head', 'left', 'right'):
        item = payload['head'] if key == 'head' else payload['controllers'][key]
        pose = _vector(item['pose'], 7)
        norm = math.sqrt(sum(v*v for v in pose[3:]))
        tracked = bool(item.get('valid', False))
        if tracked and not .98 <= norm <= 1.02:
            raise ValueError('跟踪位姿四元数无效')
        value = {'pose': pose, 'valid': tracked}
        if key != 'head':
            for field in ('grip', 'trigger'):
                number = float(item[field])
                if not math.isfinite(number) or not 0 <= number <= 1:
                    raise ValueError('扳机/侧握应为 0～1')
                value[field] = number
            value['axis'] = _vector(item.get('axis', [0., 0.]), 2)
            value['stop'] = bool(item.get('stop', False))
            result['controllers'][key] = value
        else:
            result['head'] = value
    return result


class PoseReceiver:
    def __init__(self, port=63902, clock=time.monotonic):
        self.port, self.clock = int(port), clock
        self.lock = threading.Lock()
        self.latest = None
        self.received = self.source_changed = None
        self.frames = self.dropped = 0
        self.record_queue = None
        self.record_lost = 0
        self.error = None
        self.socket = None
        self.stop_event = threading.Event()

    def ingest(self, raw):
        try:
            packet = validate(json.loads(raw))
            now = self.clock()
            with self.lock:
                old = self.latest
                if old and old['session'] == packet['session']:
                    if packet['seq'] <= old['seq'] or packet['source_timestamp_ns'] < old['source_timestamp_ns']:
                        raise ValueError('乱序/重放输入已拒绝')
                if old is None or old['session'] != packet['session'] or old['source_timestamp_ns'] != packet['source_timestamp_ns']:
                    self.source_changed = now
                self.latest, self.received = packet, now
                self.frames += 1
                self._queue_record(packet)
        except (ValueError, KeyError, TypeError, OverflowError) as error:
            with self.lock:
                self.dropped += 1
                self.error = str(error)
                self._queue_record(None)

    def _queue_record(self, packet):
        if self.record_queue is not None:
            if len(self.record_queue)==self.record_queue.maxlen:
                self.record_lost += 1
            self.record_queue.append((time.monotonic_ns(),packet))

    def begin_recording(self):
        with self.lock:
            self.record_queue=deque(maxlen=4096)
            self.record_lost=0

    def take_recorded(self, finish=False):
        """接收线程只入队。仿真主线程在采样或保存时取走实际到达的消息。"""
        with self.lock:
            packets=list(self.record_queue or ())
            lost=self.record_lost
            self.record_lost=0
            if finish:
                self.record_queue=None
            elif self.record_queue is not None:
                self.record_queue.clear()
            return packets,lost

    def start(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(('127.0.0.1', self.port))
        self.port = self.socket.getsockname()[1]
        self.socket.settimeout(.1)
        self.thread = threading.Thread(target=self._receive, daemon=True, name='xr-pose-input')
        self.thread.start()
        return self

    def _receive(self):
        while not self.stop_event.is_set():
            try:
                raw, _ = self.socket.recvfrom(65536)
                self.ingest(raw)
            except socket.timeout:
                pass
            except OSError:
                return

    def snapshot(self):
        with self.lock:
            now = self.clock()
            return copy.deepcopy(self.latest), {
                'port': self.port, 'frames': self.frames, 'dropped': self.dropped,
                'frame_age_s': None if self.received is None else now-self.received,
                'source_age_s': None if self.source_changed is None else now-self.source_changed,
                'last_error': self.error}

    def stop(self):
        self.stop_event.set()
        if self.socket:
            self.socket.close()
        if hasattr(self, 'thread'):
            self.thread.join(timeout=1.)
