import sys
import unittest
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, PropertyMock, call, patch

import numpy as np

try:
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import CameraInfo

    from power_eval.unified.sensors import Sensors, half_resolution_info
except ModuleNotFoundError as exc:
    if exc.name not in {"rclpy", "sensor_msgs", "std_msgs", "geometry_msgs"}:
        raise
    Sensors = None


@unittest.skipIf(Sensors is None, "需要 ROS 2 的 Python 消息包")
class TestSensorSubscriptionRendering(unittest.TestCase):
    def test_right_wrist_resolution_flags_are_mutually_exclusive(self):
        with self.assertRaisesRegex(ValueError, "不能同时启用"):
            Sensors(None, None, None, None, right_wrist_2x480=True, right_wrist_1080p=True)
        with self.assertRaisesRegex(ValueError, "独立的机载相机"):
            Sensors(None, None, None, None, cameras_enabled=False, right_wrist_1080p=True)

    def test_reuse_textures_and_stop_on_last_unsubscribe_or_capture_error(self):
        sensor = Sensors.__new__(Sensors)
        sensor.camera_policy = "on-demand"
        sensor.reuse_resident_cameras = True
        sensor.active_roles = set()
        sensor._enabled_roles = set()
        sensor._warm_draws = {}
        sensor.skipped_samples = 0
        sensor.last_image_ns = None
        sensor.cameras = {}
        sensor.role_samples = {}
        sensor._capture_images = Mock(return_value=True)
        switches, requests = {}, {}
        for name in ("head", "right_wrist", "chest"):
            texture = Mock()
            switches[name] = PropertyMock()
            type(texture).updates_enabled = switches[name]
            requests[name] = Mock()
            requests[name].get_subscription_count.return_value = int(name != "chest")
            info = Mock()
            info.get_subscription_count.return_value = 0
            sensor.cameras[name] = (SimpleNamespace(hydra_texture=texture),
                                    {"rgb": (None, requests[name])}, None, info)
            sensor.role_samples[name] = 0
        stamp = SimpleNamespace(sec=12, nanosec=0)
        preview = Mock()
        self.assertFalse(sensor.images(stamp, before_render=preview))
        self.assertFalse(sensor.images(stamp, before_render=preview))
        self.assertTrue(sensor.images(stamp, before_render=preview))
        self.assertEqual([c.kwargs["discard"] for c in sensor._capture_images.call_args_list],
                         [True, True, False])
        switches["head"].assert_called_once_with(True)
        switches["right_wrist"].assert_called_once_with(True)
        switches["chest"].assert_not_called()
        requests["right_wrist"].get_subscription_count.return_value = 0
        sensor.images(stamp, before_render=preview)
        self.assertEqual(switches["right_wrist"].call_args_list, [call(True), call(False)])
        switches["head"].assert_called_once_with(True)
        requests["head"].get_subscription_count.return_value = 0
        sensor.images(stamp, before_render=preview)
        self.assertEqual(preview.call_count, 4)
        self.assertEqual(sensor.role_samples, {"head": 2, "right_wrist": 1, "chest": 0})
        self.assertEqual(sensor.active_roles, set())
        switches["head"].assert_called_once_with(True)
        sensor.reuse_resident_cameras = False
        requests["head"].get_subscription_count.return_value = 1
        self.assertFalse(sensor.images(stamp, before_render=preview))
        self.assertTrue(sensor._capture_images.call_args.kwargs["discard"])
        self.assertFalse(sensor.images(stamp, before_render=preview))
        requests["head"].get_subscription_count.return_value = 0
        sensor.images(stamp, before_render=preview)
        sensor.reuse_resident_cameras = True
        # 重新订阅驻留中的机位只需一次成功的同步读取，未就绪时仍可重试。
        requests["head"].get_subscription_count.return_value = 1
        self.assertTrue(sensor.images(stamp, before_render=preview))
        self.assertFalse(sensor._capture_images.call_args.kwargs["discard"])
        self.assertFalse(sensor.images(stamp, warm=True, before_render=preview))
        self.assertTrue(sensor._capture_images.call_args.kwargs["discard"])
        requests["head"].get_subscription_count.return_value = 0
        sensor.images(stamp, warm=True, before_render=preview)
        requests["head"].get_subscription_count.return_value = 1
        self.assertFalse(sensor.images(stamp, before_render=preview))
        self.assertTrue(sensor._capture_images.call_args.kwargs["discard"])
        requests["head"].get_subscription_count.return_value = 0
        sensor.images(stamp, before_render=preview)
        # 无人旁观的空档无 Kit 绘制；单独绘制旁观视口前才需要停用驻留的机位。
        sensor.suspend_demand()
        self.assertEqual(switches["head"].call_args_list, [call(True), call(False)])
        requests["head"].get_subscription_count.return_value = 1
        sensor._capture_images.side_effect = RuntimeError("读回失败")
        with self.assertRaises(RuntimeError):
            sensor.images(stamp, before_render=preview)
        self.assertTrue(sensor._capture_images.call_args.kwargs["discard"])
        self.assertEqual(switches["head"].call_args_list, [call(True), call(False), call(True), call(False)])
        self.assertEqual(sensor.active_roles, set())

    def test_web_preview_shares_right_wrist_without_creating_dds_demand(self):
        sensor = Sensors.__new__(Sensors)
        sensor.camera_policy = "on-demand"
        sensor.reuse_resident_cameras = True
        sensor.active_roles = set()
        sensor._enabled_roles = set()
        sensor._warm_draws = {}
        sensor.skipped_samples = 0
        sensor._capture_images = Mock(return_value=True)
        sensor.cameras = {}
        requests = {}
        for role in ("head", "right_wrist", "left_wrist"):
            channels = {kind: Mock() for kind in ("rgb", "depth")}
            for publisher in channels.values():
                publisher.get_subscription_count.return_value = 0
            info = Mock()
            info.get_subscription_count.return_value = 0
            requests[role] = channels
            sensor.cameras[role] = (SimpleNamespace(hydra_texture=SimpleNamespace(updates_enabled=False)),
                                    {kind: (None, pub) for kind, pub in channels.items()}, None, info)
        sensor.role_samples = dict.fromkeys(sensor.cameras, 0)
        stamp = SimpleNamespace(sec=12, nanosec=0)
        preview = Mock()

        for _ in range(3):
            sensor.images(stamp, preview=preview)
        sensor._capture_images.assert_called_with(
            stamp, False, {"right_wrist": {"rgb"}}, incremental=True, discard=False,
            submit=None, preview=preview, publish_wrist_rgb=False,
        )
        self.assertEqual(sensor.role_samples, dict.fromkeys(sensor.cameras, 0))
        self.assertEqual(sensor.active_roles, {"right_wrist"})
        self.assertTrue(sensor.cameras["right_wrist"][0].hydra_texture.updates_enabled)
        self.assertFalse(sensor.cameras["head"][0].hydra_texture.updates_enabled)

        requests["right_wrist"]["rgb"].get_subscription_count.return_value = 1
        requests["right_wrist"]["depth"].get_subscription_count.return_value = 1
        sensor.images(stamp, preview=preview)
        sensor._capture_images.assert_called_with(
            stamp, False, {"right_wrist": {"rgb", "depth"}}, incremental=True, discard=False,
            submit=None, preview=preview, publish_wrist_rgb=True,
        )
        self.assertEqual(sensor.role_samples["right_wrist"], 1)

        for pub in requests["right_wrist"].values():
            pub.get_subscription_count.return_value = 0
        sensor.images(stamp)
        self.assertEqual(sensor._capture_images.call_count, 4)
        self.assertEqual(sensor.active_roles, set())

    def test_on_demand_waits_once_and_delivers_only_fresh_complete_groups(self):
        role = "right_wrist"
        rgb = np.full((3, 4, 3), 128, dtype=np.uint8)
        depth = np.full((3, 4), 1.5, dtype=np.float32)
        rgb_annot, depth_annot = Mock(), Mock()
        rgb_annot.get_data.return_value = rgb
        depth_annot.get_data.return_value = depth
        rgb_pub, depth_pub, info_pub = Mock(), Mock(), Mock()
        rgb_pub.get_subscription_count.return_value = depth_pub.get_subscription_count.return_value = 1
        info = CameraInfo(height=3, width=4)
        product = SimpleNamespace(hydra_texture=SimpleNamespace(updates_enabled=False))
        sensor = Sensors.__new__(Sensors)
        sensor.camera_policy = "on-demand"
        sensor.reuse_resident_cameras = True
        sensor.active_roles = set()
        sensor._enabled_roles = set()
        sensor._warm_draws = {}
        sensor.rendered_by_role = {role: 0}
        sensor.role_samples = {role: 0}
        sensor.render_steps = sensor.skipped_samples = 0
        sensor.max_render_wait_s = 0.0
        sensor.last_image_ns = None
        sensor.scan_depth = sensor.rgbd_batch = None
        sensor.cameras = {role: (product, {"rgb": (rgb_annot, rgb_pub),
                                          "depth": (depth_annot, depth_pub)}, info, info_pub)}
        sensor.mounts = {role: (0, np.eye(4), Mock())}
        sensor.render_sizes = {role: (4, 3)}
        sensor.w = SimpleNamespace(
            arm=Mock(get_link_transforms=Mock(return_value=np.array([[[0., 0., 0., 0., 0., 0., 1.]]]))),
            sim=Mock(),
        )
        sensor.rep = Mock()
        submit = Mock()
        omni = ModuleType("omni")
        omni.physx = Mock()
        pxr = ModuleType("pxr")
        pxr.Gf = Mock()
        with patch.dict(sys.modules, {"omni": omni, "omni.physx": omni.physx, "pxr": pxr}):
            sensor.w.sim.get_simulation_time.return_value = 1.0
            self.assertFalse(sensor.images(Time(sec=1), submit=submit))
            self.assertIn("未收到新绘制", sensor.last_capture_issue)
            sensor.rep.orchestrator.step.side_effect = lambda **_: sensor._count_render(role)
            for sec in (2, 3):
                sensor.w.sim.get_simulation_time.return_value = float(sec)
                self.assertFalse(sensor.images(Time(sec=sec), submit=submit))
            rgb_annot.get_data.assert_not_called()
            submit.assert_not_called()
            sensor.w.sim.get_simulation_time.return_value = 4.0
            depth_annot.get_data.return_value = np.array([])
            self.assertFalse(sensor.images(Time(sec=4), submit=submit))
            submit.assert_not_called()
            self.assertIn("depth", sensor.last_capture_issue)
            self.assertEqual(sensor.rep.orchestrator.step.call_count, 4)
            sensor.w.sim.get_simulation_time.return_value = 5.0
            depth_annot.get_data.return_value = depth
            self.assertTrue(sensor.images(Time(sec=5), preview=Mock(), submit=submit))
            self.assertEqual(sensor.rep.orchestrator.step.call_count, 5)
            t, groups, wrist_rgb = submit.call_args.args
            (header, outputs, queued_info_pub, queued_info), = groups
            queued_rgb_pub, queued_rgb, rgb_encoding = outputs[0]
            queued_depth_pub, queued_depth, depth_encoding = outputs[1]
            self.assertEqual((t.sec, header.stamp.sec, queued_info.header.stamp.sec), (5, 5, 5))
            self.assertIs(queued_rgb_pub, rgb_pub)
            self.assertIs(queued_depth_pub, depth_pub)
            self.assertIs(queued_info_pub, info_pub)
            self.assertEqual((rgb_encoding, depth_encoding), ("rgb8", "32FC1"))
            self.assertIs(wrist_rgb, queued_rgb)
            rgb.fill(10)
            depth.fill(2.0)
            self.assertTrue((queued_rgb == 128).all())
            self.assertTrue((queued_depth == 1.5).all())
            self.assertEqual(info.header.stamp.sec, 0)
            self.assertIsNone(sensor.last_image_ns)
            self.assertEqual(sensor.skipped_samples, 4)
            sensor.record_delivery(t, [role])
            self.assertEqual(sensor.last_image_ns, 5_000_000_000)
            self.assertEqual(sensor.role_samples[role], 1)
            for publisher in (rgb_pub, depth_pub, info_pub):
                publisher.publish.assert_not_called()
            sensor.w.sim.get_simulation_time.side_effect = [6.0, 7.0]
            with self.assertRaisesRegex(RuntimeError, "跨越物理步"):
                sensor.images(Time(sec=6), submit=submit)
            submit.assert_called_once()

    def test_startup_prewarm_checks_buffers_silently_and_survives_role_switch(self):
        sensor = Sensors.__new__(Sensors)
        sensor.camera_policy = "on-demand"
        sensor.reuse_resident_cameras = True
        sensor.active_roles, sensor._enabled_roles, sensor._warm_draws = set(), set(), {}
        sensor.render_steps = sensor.skipped_samples = 0
        sensor.max_render_wait_s = 0.0
        sensor.last_image_ns = None
        sensor.scan_depth = sensor.rgbd_batch = None
        sensor.cameras, sensor.mounts, sensor.render_sizes = {}, {}, {}
        roles = ("head", "right_wrist", "chest")
        sensor.rendered_by_role = dict.fromkeys(roles, 0)
        sensor.role_samples = dict.fromkeys(roles, 0)
        rgb = np.full((3, 4, 3), 128, dtype=np.uint8)
        depth = np.full((3, 4), 1.5, dtype=np.float32)
        for role in roles:
            outputs = {"rgb": (Mock(get_data=Mock(return_value=rgb)), Mock()),
                       "depth": (Mock(get_data=Mock(return_value=depth)), Mock())}
            for _, publisher in outputs.values():
                publisher.get_subscription_count.return_value = 0
            info_pub = Mock()
            info_pub.get_subscription_count.return_value = 0
            product = SimpleNamespace(hydra_texture=SimpleNamespace(updates_enabled=False))
            sensor.cameras[role] = (product, outputs, CameraInfo(height=3, width=4), info_pub)
            sensor.mounts[role] = (0, np.eye(4), Mock())
            sensor.render_sizes[role] = (4, 3)
        head = sensor.cameras["head"][1]["rgb"][1]
        wrist = sensor.cameras["right_wrist"][1]["rgb"][1]
        wrist_depth = sensor.cameras["right_wrist"][1]["depth"][0]
        wrist_depth.get_data.side_effect = [np.zeros_like(depth), depth]
        sensor.w = SimpleNamespace(
            arm=Mock(get_link_transforms=Mock(return_value=np.array([[[0., 0., 0., 0., 0., 0., 1.]]]))),
            sim=Mock(get_simulation_time=Mock(return_value=1.0)),
        )

        def draw_fresh(**kwargs):
            self.assertTrue(kwargs["wait_for_render"])
            for role in sensor._enabled_roles:
                sensor._count_render(role)

        sensor.rep = Mock(orchestrator=Mock(step=Mock(side_effect=draw_fresh)))
        omni = ModuleType("omni")
        omni.physx = Mock()
        pxr = ModuleType("pxr")
        pxr.Gf = Mock()
        with patch.dict(sys.modules, {"omni": omni, "omni.physx": omni.physx, "pxr": pxr}):
            prewarm_roles = ("head", "right_wrist")
            sensor.prewarm(prewarm_roles, Time(sec=1))
            self.assertEqual(sensor.render_steps, 7)
            self.assertEqual(sensor.rendered_by_role, {"head": 3, "right_wrist": 4, "chest": 0})
            self.assertEqual(sensor._enabled_roles, set())
            self.assertEqual(sensor.active_roles, set())
            self.assertEqual(sensor.role_samples, dict.fromkeys(roles, 0))
            self.assertIsNone(sensor.last_image_ns)
            for _, outputs, _, info_pub in sensor.cameras.values():
                for _, publisher in outputs.values():
                    publisher.publish.assert_not_called()
                info_pub.publish.assert_not_called()
            self.assertFalse(sensor.images(Time(sec=1)))
            self.assertEqual(sensor.render_steps, 7)

            for sec, enabled in ((2, (head, wrist)), (3, (head,)), (4, (wrist,))):
                for publisher in (head, wrist):
                    publisher.get_subscription_count.return_value = int(publisher in enabled)
                sensor.w.sim.get_simulation_time.return_value = float(sec)
                self.assertTrue(sensor.images(Time(sec=sec)))
            self.assertEqual(sensor.render_steps, 10)
            self.assertEqual(wrist.publish.call_args.args[0].header.stamp.sec, 4)

            sensor.w.sim.get_simulation_time.return_value = 5.0
            sensor.rep.orchestrator.step.side_effect = None
            self.assertFalse(sensor.images(Time(sec=5)))
            self.assertIn("未收到新绘制", sensor.last_capture_issue)
            self.assertEqual(wrist.publish.call_count, 2)
            sensor.w.sim.get_simulation_time.return_value = 6.0
            sensor.rep.orchestrator.step.side_effect = draw_fresh
            self.assertFalse(sensor.images(Time(sec=6), warm=True))
            self.assertEqual(wrist.publish.call_count, 2)

    def test_supersample_outputs_one_calibrated_rgbd_frame_for_ros_and_web(self):
        info = half_resolution_info({
            "width": 8, "height": 6,
            "k": [6.0, 0.0, 4.0, 0.0, 6.0, 3.0, 0.0, 0.0, 1.0],
            "p": [6.0, 0.0, 4.0, 0.0, 0.0, 6.0, 3.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        })
        self.assertEqual((info["width"], info["height"]), (4, 3))
        self.assertEqual((info["k"][0], info["k"][2], info["k"][5]), (3.0, 1.75, 1.25))
        self.assertEqual((info["p"][0], info["p"][2], info["p"][6]), (3.0, 1.75, 1.25))
        rgb = np.arange(6 * 8 * 3, dtype=np.uint8).reshape(6, 8, 3)
        depth = np.arange(1, 1 + 6 * 8, dtype=np.float32).reshape(6, 8)
        depth[1, 1] = 0.0
        rgb_out, depth_out, info_out = Mock(), Mock(), Mock()
        sensor = Sensors.__new__(Sensors)
        sensor.cameras = {"right_wrist": (None, {
            "rgb": (Mock(get_data=Mock(return_value=rgb)), rgb_out),
            "depth": (Mock(get_data=Mock(return_value=depth)), depth_out),
        }, CameraInfo(**info), info_out)}
        sensor.render_sizes = {"right_wrist": (8, 6)}
        sensor.mounts = {"right_wrist": (0, np.eye(4), Mock())}
        sensor.w = SimpleNamespace(
            arm=Mock(get_link_transforms=Mock(return_value=np.array([[[0., 0., 0., 0., 0., 0., 1.]]]))),
            sim=Mock(get_simulation_time=Mock(return_value=3.0)),
        )
        sensor.rep = Mock()
        sensor.scan_depth = sensor.rgbd_batch = None
        sensor.render_steps = 0
        sensor.max_render_wait_s = 0.0
        omni = ModuleType("omni")
        omni.physx = Mock()
        pxr = ModuleType("pxr")
        pxr.Gf = Mock()
        stamp, preview = Time(sec=3), Mock()
        with patch.dict(sys.modules, {"omni": omni, "omni.physx": omni.physx, "pxr": pxr}):
            sensor._capture_images(stamp, False, {"right_wrist": {"rgb", "depth"}}, preview=preview)
        rgb_msg, depth_msg, info_msg = (pub.publish.call_args.args[0] for pub in (rgb_out, depth_out, info_out))
        for msg in (rgb_msg, depth_msg, info_msg):
            self.assertEqual((msg.width, msg.height), (4, 3))
            self.assertEqual(msg.header.stamp, stamp)
            self.assertEqual(msg.header.frame_id, "right_wrist_optical")
        wrist_rgb = preview.call_args.args[1]
        self.assertEqual(preview.call_args.args[0], stamp)
        np.testing.assert_array_equal(np.frombuffer(rgb_msg.data, dtype=np.uint8).reshape(3, 4, 3), wrist_rgb)
        expected_depth = depth[1::2, 1::2].copy()
        expected_depth[0, 0] = np.nan
        np.testing.assert_array_equal(np.frombuffer(depth_msg.data, dtype="<f4").reshape(3, 4), expected_depth)
