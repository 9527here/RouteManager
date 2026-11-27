import argparse
import hashlib
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np

from power_eval import d3
from power_eval.protocol import JOINTS


class D3ReleaseTests(unittest.TestCase):
    def test_versioned_inspector_receipt_requires_026_motion_and_018_light(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            sha = "a"*64
            receipt = {"file_sha256":sha, "记录文件":"检查器验收.json"}
            op = {"positions":[0,86]}
            rows = [{"state":s,"degrees":86*s,"levels":{"018":80+170*s}} for s in (0,1,0)]
            report = {"cabinet_sha256":sha, "inspector_rows":{"Item026":"旋钮_储能开关"},
                      "sliders":{m:{"026":rows} for m in ("joint_state","drive_target")}}
            file = root/"检查器验收.json"
            self.assertFalse(d3.receipt_ready(root,receipt,sha,op))
            file.write_text(json.dumps(report))
            self.assertTrue(d3.receipt_ready(root,receipt,sha,op))
            self.assertFalse(d3.receipt_ready(root,receipt,"b"*64,op))
            rows[1]["levels"]["018"] = 80
            file.write_text(json.dumps(report))
            self.assertFalse(d3.receipt_ready(root,receipt,sha,op))

    def test_previous_receipt_blocks_collection_and_not_evaluation(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            robot=root/"humanoid_robot.usd"; robot.write_bytes(b"H012")
            (root/"GGD_D3.usda").write_bytes(b"new")
            (root/"cabinet.json").write_text(json.dumps(dict(robot_sha256=hashlib.sha256(b"H012").hexdigest(),
                physics={"operators":[dict(key="Item026",name="储能",kind="selector",states=["关","开"],positions=[0,86])]})))
            (root/"验收记录.json").write_text(json.dumps(dict(file_sha256=hashlib.sha256(b"old").hexdigest(),checks={"test":True})))
            parser=argparse.ArgumentParser()
            d3.setup(parser,int,int)
            args=parser.parse_args(["--package",td,"--robot-usd",str(robot),"--mode","collect","--output",str(root/"run")])
            with self.assertRaisesRegex(ValueError,"定版"):
                d3.run(args)
            self.assertFalse(args.output.exists())
            self.assertFalse(d3.assets(root,robot)[2]["package_ready"])
            (root/"验收记录.json").write_text(json.dumps(dict(file_sha256=hashlib.sha256(b"new").hexdigest(),checks={"test":True})))
            self.assertTrue(d3.assets(root,robot)[2]["package_ready"])

    def test_waiter_can_stop_without_starting_simulation(self):
        with tempfile.TemporaryDirectory() as td:
            out=Path(td)
            args=SimpleNamespace(mode="collect",output=out,package=out,robot_usd=None,released_sha256=None,
                                 seeds=[41001],repeats=1,resume=False)
            state=dict(cabinet_sha256="a"*64,receipt_sha256="b"*64,package_ready=False)
            with patch.object(d3,"assets",return_value=(out,None,state)), patch.object(d3,"run_ready") as start, \
                    patch.object(d3.time,"sleep",side_effect=lambda _: (out/"STOP").touch()):
                self.assertEqual(d3.wait_for_release(args)["state"],"interrupted")
                start.assert_not_called()
            self.assertFalse((out/"dataset").exists())

    def test_wait_starts_exactly_once_after_matching_delivery(self):
        with tempfile.TemporaryDirectory() as td:
            out=Path(td)
            args=SimpleNamespace(mode="collect",output=out,package=out,robot_usd=None,released_sha256=None,
                                 seeds=None,repeats=1,resume=False)
            pending=dict(cabinet_sha256="a"*64,receipt_sha256="b"*64,package_ready=False)
            with patch.object(d3,"assets",side_effect=[(out,None,pending),(out,None,{**pending,"package_ready":True})]), \
                    patch.object(d3.time,"sleep"),patch.object(d3,"run_ready",return_value="started") as start:
                self.assertEqual(d3.wait_for_release(args),"started")
                start.assert_called_once_with(args)
            self.assertFalse((out/"dataset").exists())

    def test_web_keeps_acquisition_and_test_seeds_apart(self):
        with self.assertRaisesRegex(ValueError,"交叉"):
            d3.web_arguments({"mode":"collect","wait_release":True,"seeds":[72001]})
        self.assertIn("--wait-for-release",d3.web_arguments({"mode":"collect","wait_release":True}))


class SourceRoundTrip(unittest.TestCase):
    def test_metric_gripper_action_frame_alignment_and_independent_review(self):
        from power_eval.d3_record import EpisodeObserver
        from scripts.review_human_episode import build
        from scripts.human_episode_replay import replay_frames
        from scripts.human_episode_store import fingerprint
        class View:
            def __init__(self,names):
                self.shared_metatype=SimpleNamespace(dof_names=names)
                self.link_paths=[["/test/"+names[0]]]
            def get_dof_positions(self):
                return np.zeros((1,len(self.shared_metatype.dof_names)),np.float32)
            get_dof_velocities=get_dof_positions
            def get_root_transforms(self):
                return np.array([[0,0,0,0,0,0,1]],np.float32)
            def get_link_transforms(self):
                return self.get_root_transforms()[None,:]
        arm=View([*JOINTS,"right_gripper_joint"])
        cabinet=SimpleNamespace(view=View(["Item026"]),root=SimpleNamespace(AppendPath=lambda p:"/D3/"+p),optics={"018":"lamp"})
        pixels=np.tile(np.arange(64,dtype=np.uint8)[None,:,None],(48,1,3))
        rig=SimpleNamespace(views=["chest","wrist"],capture=lambda w:{k:pixels.copy() for k in ("chest","wrist")},
                            calibration={k:dict(status="unknown",camera_frame=k,intrinsics=None,distortion=None) for k in ("chest","wrist")})
        w=SimpleNamespace(arm=arm,cabinet=cabinet,gripper=6,
            root=None,robot_path="/test",model={"example":True},targets=arm.get_dof_positions(),
            sim=SimpleNamespace(get_simulation_time=time.monotonic),rig=rig,read_lamp_material=lambda:False)
        spec=dict(task=d3.TASK,instruction=d3.INSTRUCTION,id="case",seed=45)
        obs=dict(q=np.zeros(6),width=.011,angle=41.,pad=np.array([.008,.009]),clearance_m=.004)
        with tempfile.TemporaryDirectory() as td:
            path=Path(td); observer=EpisodeObserver(w,spec,path,dict(policy="reference",protocol=d3.PROTOCOL,assets={}),"roundtrip")
            observer.begin(obs);observer.phase("夹持")
            for _ in range(4):
                observer.action(obs["q"],.009)
                observer.state(obs)
                observer.frame("夹持",obs)
                time.sleep(.03)
            entry=observer.finish(dict(status="scored",success=False,reason="timeout"))
            self.assertEqual(entry["quality"],"PASS")
            self.assertGreater(entry["training_frames"],0)
            source=path/"dataset"/entry["path"]
            frames=list(replay_frames(source))
            self.assertTrue(frames)
            before=fingerprint(source)
            page=build(path/"dataset","roundtrip",path/"review.html")
            self.assertIn("41.0",page.read_text())
            self.assertIn(before["sha256"],page.read_text())
            self.assertEqual(fingerprint(source),before)
            from power_eval import web
            (path/"manifest.json").write_text("{}")
            with patch.object(web,"RUNS",path.parent):
                url=f"/runs/{path.name}/dataset/videos/roundtrip/observation.images.wrist.mp4"
                self.assertEqual(web.review_asset(url)[1],"video/mp4")
                with self.assertRaises(ValueError):
                    web.review_asset(url.replace("observation.images.wrist.mp4","hidden.mp4"))
