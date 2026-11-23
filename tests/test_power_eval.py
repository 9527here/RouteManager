import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from power_eval.protocol import SEEDS, TASKS, atomic_json, initial_arm, prompt
from power_eval.report import compare, stats, write_report
from power_eval.report_view import render_report_html
from power_eval.runner import check_split, plan
from power_eval.web import Jobs, arguments


class TestPowerProtocol(unittest.TestCase):
    def test_repeats_keep_initial_conditions_and_have_distinct_ids(self):
        args = SimpleNamespace(tasks=list(TASKS),language=["canonical"],seeds=list(SEEDS),repeats=2)
        rows = plan(args)
        self.assertEqual(len(rows),80)
        self.assertEqual(len({r["id"] for r in rows}),80)
        np.testing.assert_array_equal(initial_arm(rows[0]["seed"]),initial_arm(rows[1]["seed"]))
        self.assertFalse(np.array_equal(initial_arm(SEEDS[0]),initial_arm(SEEDS[1])))
        args.seeds = [5,5]
        with self.assertRaises(ValueError):
            plan(args)

    def test_language_preserves_requested_order_and_split(self):
        self.assertLess(prompt("red_then_green","spatial").find("下方"),prompt("red_then_green","spatial").find("上方"))
        spec = [{"seed":SEEDS[0],"language":"heldout","instruction":prompt("press_red","heldout")}]
        self.assertFalse(check_split({},spec)["heldout_texts_checked"])
        for meta in ({"train_seeds":[SEEDS[0]]},{"validation_seeds":[SEEDS[0]]},
                     {"train_seeds":[1],"validation_seeds":[1]},{"training_instructions":[spec[0]["instruction"]]}):
            with self.subTest(meta=meta),self.assertRaises(ValueError):
                check_split(meta,spec)

    def test_gui_passes_exact_seeds_and_rejects_duplicates(self):
        data = {"tasks":["press_green"],"language":["spatial"],"seeds":[5,7],"repeats":2}
        self.assertIn("spatial",arguments(data))
        self.assertEqual(arguments(data)[arguments(data).index("--seeds")+1:][:2],["5","7"])
        with self.assertRaises(ValueError):
            arguments({**data,"seeds":[5,5]})

    def test_preview_uses_only_archived_camera_files(self):
        with tempfile.TemporaryDirectory() as tmp, patch("power_eval.web.RUNS", Path(tmp)):
            folder = Path(tmp) / "camera_run"
            folder.mkdir()
            atomic_json(folder / "manifest.json", {"protocol":"routemanager.power_button/v1",
                        "eval_background":{"mode":"3d"}, "planned":1})
            atomic_json(folder / "status.json", {"state":"completed", "scored":1})
            (folder / "initial_wrist.png").touch()
            job, = Jobs().listing()
            self.assertEqual(job["background_mode"], "3d")
            self.assertEqual(job["camera_views"], ["wrist"])


def episode(seed=1, success=True, **extra):
    return {"id":str(seed),"seed":seed,"task":"press_red","instruction":"按红钮","language":"canonical","repeat":1,
            "status":"scored","reason":"success" if success else "timeout","success":success,"interventions":0,
            "initial_q_rad":[0.]*6,"policy_ms":[2.,3.],"observation_to_physics_ms":[4.,5.],**extra}


class TestPowerReports(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)

    def run_folder(self, name, rows, **meta):
        directory = self.base/name
        (directory/"episodes").mkdir(parents=True)
        atomic_json(directory/"manifest.json",{"protocol":"v1","policy":"http","policy_id":name,"training":{},
                    "action_mode":"joint","planned":len(rows),**meta})
        for row in rows:
            atomic_json(directory/"episodes"/(row["id"]+".json"),row)
        return directory

    def test_incomplete_and_assisted_episodes_have_correct_denominators(self):
        rows=[episode(1,disturbance_observed=True),episode(2,disturbance_observed=True,interventions=1),
              episode(3,False),episode(4,False,status="interrupted",reason="interrupted")]
        result=stats(rows)
        self.assertEqual(result["success_rate"],2/3)
        self.assertEqual(result["recovery_rate"],.5)
        self.assertEqual(result["policy_ms"]["samples"],6)
        self.assertIsNone(stats([rows[2]])["recovery_rate"])
        folder=self.run_folder("a",rows,policy_id="<script>bad()</script>")
        self.assertFalse(write_report(folder)["complete"])
        self.assertIn("&lt;script&gt;",(folder/"report.html").read_text())

    def test_html_refresh_preserves_sources_and_embeds_offline_assets(self):
        folder = self.run_folder("test", [episode(instruction="<input>")])
        write_report(folder)
        sources = [p for p in folder.rglob("*") if p.is_file() and p.name != "report.html"]
        previous = [(p.read_bytes(),p.stat().st_mtime_ns) for p in sources]
        render_report_html(folder)
        self.assertEqual(previous, [(p.read_bytes(),p.stat().st_mtime_ns) for p in sources])
        html = (folder/"report.html").read_text()
        self.assertIn("&lt;input&gt;", html)
        self.assertIn("<style>", html)
        self.assertIn(".report-metrics", html)
        self.assertNotIn("@font-face", html)
        self.assertNotIn('href="/ui/console.css"', html)

    def test_paired_comparison_rejects_different_resets_and_missing_episodes(self):
        left=self.run_folder("a",[episode(1),episode(2,False)])
        right=self.run_folder("b",[episode(1),episode(2)])
        self.assertEqual(compare(left,right,"policy")["success_delta_pp"],50)
        atomic_json(right/"episodes/2.json",episode(2,initial_q_rad=[.1]*6))
        with self.assertRaisesRegex(ValueError,"初态"):
            compare(left,right,"policy")
        (right/"episodes/2.json").unlink()
        with self.assertRaisesRegex(ValueError,"回合"):
            compare(left,right,"policy")

    def test_training_ablation_enforces_fair_budget(self):
        meta={"dataset":"v1","base_model":"same","source_pool":"same","effective_samples":100,"training_steps":10,
              "compute_budget":"1 GPU-hour","filter":"v1","collection_background":"fixed","training_initial":"nominal",
              "action_mode":"joint","vr":False}
        left=self.run_folder("a",[episode()],training=meta)
        right=self.run_folder("b",[episode()],training={**meta,"dataset":"v2","filter":"v2"})
        self.assertEqual(compare(left,right,"filter")["success_delta_pp"],0.)
        other=self.run_folder("c",[episode()],training={**meta,"filter":"v2","effective_samples":99})
        with self.assertRaisesRegex(ValueError,"effective_samples"):
            compare(left,other,"filter")
