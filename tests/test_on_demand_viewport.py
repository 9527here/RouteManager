import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from power_eval.unified.viewport import DemoViewport


class TestOnDemandViewport(unittest.TestCase):
    def test_skip_static_draws_and_keep_the_texture_for_connected_viewers(self):
        utility = SimpleNamespace(capture_viewport_to_buffer=Mock())
        with tempfile.TemporaryDirectory() as folder, patch.dict(
            sys.modules, {"omni.kit.viewport.utility": utility}
        ), patch("power_eval.unified.viewport.time.monotonic", return_value=100.0):
            for reason in ("disconnected", "sensor_only", "still", "motion", "event", "view",
                           "heartbeat", "readback", "continuous", "sensor_sample"):
                with self.subTest(reason=reason):
                    view = DemoViewport.__new__(DemoViewport)
                    view.context = SimpleNamespace(get_stage_id=lambda: 1)
                    view.stage_id = 1
                    view.folder = Path(folder)
                    view.on_demand = reason != "continuous"
                    view.fast_view = False
                    view.feed = SimpleNamespace(readers=int(reason not in ("disconnected", "sensor_only")))
                    view.capture = object() if reason == "readback" else None
                    view.last_draw, view.last_physics = 0, 0
                    view.camera, view.mode, view.last_episode = "side", "auto", "one"
                    view.paths = {"side": "/World/Viewer/side", "button": "/World/Viewer/button"}
                    camera = "button" if reason == "view" else "side"
                    view.api = SimpleNamespace(camera_path=view.paths[camera], updates_enabled=True)
                    view.device = None
                    view.completed = ("one", 0, "side", "auto")
                    view.episode = SimpleNamespace(id="one", events=[1] if reason == "event" else [],
                                                   physical_ns=lambda: 10**9)
                    view.last_pose = np.zeros(1)
                    view.last_shot = 98.9 if reason == "heartbeat" else 99.5
                    view._preview_pose = lambda: np.array([0.01 if reason in ("motion", "sensor_sample") else 0.0])
                    view.physx = Mock()
                    view.world = SimpleNamespace(app=Mock())
                    view.world.app.is_running.return_value = False

                    release_parked = Mock()
                    if reason in ("sensor_sample", "sensor_only"):
                        view.update(shared_render=True)
                    else:
                        view.update(before_independent_render=release_parked)
                    self.assertEqual(view.api.updates_enabled, reason != "sensor_only")
                    self.assertEqual(release_parked.call_count,
                                     int(reason not in ("disconnected", "sensor_sample", "sensor_only", "continuous")))
                    self.assertEqual(view.physx.update_transformations.call_count,
                                     int(reason not in ("still", "disconnected", "sensor_only", "sensor_sample")))
                    self.assertEqual(view.world.app.update.call_count,
                                     int(reason not in ("still", "disconnected", "sensor_only", "sensor_sample")))
