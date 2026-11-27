import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.error import URLError

from power_eval.gui_demo import BUTTON, DOMAIN, PORT, DemoBusy, GuiDemo, proc_id, read
from power_eval.protocol import atomic_json


class TestBtn05GuiDemo(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.demo = GuiDemo(self.temp.name)
        self.worker = {"pid": os.getpid(), "birth": proc_id(os.getpid())}
        self.key = "a" * 32
        self.session = {"key": self.key, **self.worker}
        self.folder = self.demo.session_dir(self.key)
        self.instance = self.folder / "instance"
        self.instance.mkdir(parents=True)
        atomic_json(Path(self.temp.name) / "session.json", self.session)
        self.identity = {"id": "viewer-a", "pid": os.getpid()}
        atomic_json(self.instance / "interfaces.json", {"viewer": self.identity})
        atomic_json(self.instance / "viewport.json", {"frame": 1})

    def query(self, path):
        if path == "/viewer/session":
            return self.identity.copy()
        if path == "/sim/status":
            return {"safety": "NORMAL", "error": ""}
        return {
            "episode_id": "episode_1",
            "objects": [{"id": BUTTON, "state": {"lit": False, "pressed": False}}],
            "events": [],
        }

    def test_requires_matching_visible_instance(self):
        with (
            patch.object(self.demo, "query", side_effect=URLError("无窗口")),
            self.assertRaises(DemoBusy),
        ):
            self.demo.start(self.key)
        with patch.object(
            self.demo, "query", return_value={"id": "wrong", "pid": os.getpid()}
        ):
            self.assertFalse(self.demo.connected(self.session))
        with (
            patch.object(self.demo, "query", side_effect=self.query),
            self.assertRaises(DemoBusy),
        ):
            self.demo.start("b" * 32)

    def test_starts_one_external_client_and_reuses_window(self):
        with (
            patch.object(self.demo, "query", side_effect=self.query),
            patch("power_eval.gui_demo.launch", return_value=self.worker) as launch,
        ):
            self.demo.open()
            launch.assert_not_called()
            first = self.demo.start(self.key)
            cmd = launch.call_args.args[0]
            self.assertTrue(cmd[0].endswith("/run_unified_client.sh"))
            self.assertEqual(cmd[cmd.index("--seed") + 1], "42")
            self.assertEqual(
                Path(cmd[cmd.index("--interfaces") + 1]),
                self.instance / "interfaces.json",
            )
            with self.assertRaises(DemoBusy):
                self.demo.start(self.key)
            launch.assert_called_once()
            self.demo.stop(self.key, first)
            self.assertTrue((self.folder / "runs" / first / "STOP").is_file())
            self.assertEqual(self.demo.state()["job"]["state"], "stopping")

    def test_view_choice_and_history_are_session_scoped(self):
        with patch.object(self.demo, "query", side_effect=self.query):
            self.demo.view(self.key, "button")
            self.assertEqual(
                read(self.instance / "view_request.json"), {"view": "button"}
            )
            with self.assertRaises(ValueError):
                self.demo.view(self.key, "arbitrary")
            self.assertEqual(self.demo.state()["domain"], DOMAIN)
            self.assertEqual(self.demo.state()["port"], PORT)
            self.assertFalse((self.instance / "watch").exists())
            self.demo.state(watch_viewport=True)
            self.assertTrue((self.instance / "watch").exists())
        for parts in (
            ["..", "viewport.jpg"],
            [self.key, "..", "before.json"],
            [self.key, "b" * 32, "etc"],
        ):
            with self.assertRaises(ValueError):
                self.demo.media(parts)
