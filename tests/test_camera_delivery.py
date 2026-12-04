import threading
import unittest
from types import SimpleNamespace

from power_eval.unified.camera_delivery import CameraDelivery


class CameraDeliveryTest(unittest.TestCase):
    def test_discards_old_generation_and_coalesces_only_pending_exposures(self):
        started = threading.Event()
        release = threading.Event()
        delivered = threading.Event()
        sent = []

        def prepare(stamp, *_args):
            if stamp == 1:
                started.set()
                if not release.wait(3):
                    raise AssertionError("测试未释放相机打包线程")

            def send():
                sent.append(stamp)
                delivered.set()

            return send

        delivery = CameraDelivery(prepare)
        frame = (SimpleNamespace(frame_id="head_optical"),)
        try:
            delivery.submit(1, (frame,), None, None)
            self.assertTrue(started.wait(3))
            delivery.reset()
            delivery.submit(2, (frame,), None, None)
            delivery.submit(3, (frame,), None, None)
            release.set()
            self.assertTrue(delivered.wait(3))
        finally:
            release.set()
            # 拿到发送锁以后，工作线程已完成入账。
            with delivery._sending:
                completed, overwritten, error = delivery.poll()
            delivery.close()
        self.assertEqual(sent, [3])
        self.assertEqual(completed, [(3, ("head",))])
        self.assertEqual(overwritten, 1)
        self.assertIsNone(error)
