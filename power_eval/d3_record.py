"""开发评测保留阶段证据；正式采集复用项目的事务式 HDF5 5.0.0 写入器。"""
from pathlib import Path

import numpy as np

from .protocol import JOINTS, PHYSICS_HZ, atomic_json


class EpisodeObserver:
    def __init__(self,world,spec,output,manifest,source_id=None,preview=False):
        self.w, self.spec, self.out = world,spec,Path(output)
        self.manifest, self.source_id, self.preview = manifest,source_id,preview
        self.writer = None
        self.previous_phase = None
        self.audit = []
        self.poses = []

    def begin(self,obs):
        if self.source_id:
            from scripts.human_episode_hdf5 import EpisodeWriter, field
            from scripts.human_episode_recorder import _part
            arm_names = [f"right_joint{i}" for i in range(1,7)]
            layout = [dict(names=arm_names,units=["rad"]*6,state="/observation/joint_state/right_arm/joint_position",
                           action="/action/right_arm_absolute/action"),
                      dict(names=["right_gripper_width"],units=["m"],state="/observation/gripper/right/width",
                           action="/action/right_gripper_width/action")]
            self.names = list(self.w.arm.shared_metatype.dof_names)
            self.cabinet_names = list(self.w.cabinet.view.shared_metatype.dof_names)
            parts = {}
            for i,name in enumerate(self.names):
                part,order = _part(name)
                parts.setdefault(part,[]).append((order,i))
            self.parts = {}
            self.flange_frames = {}
            if self.w.root is not None:
                from pxr import Usd,UsdPhysics
                for prim in Usd.PrimRange(self.w.root):
                    if prim.GetName() in ("left_arm_6_link","right_arm_6_link") and prim.HasAPI(UsdPhysics.RigidBodyAPI):
                        mount = prim.GetAttribute("routeManager:flangeFrame").Get()
                        if mount is not None:
                            self.flange_frames[prim.GetName()] = np.asarray(mount).T.copy()
            for part,values in parts.items():
                ids = [i for _,i in sorted(values)]
                names = [self.names[i] for i in ids]
                units = ["m" if n=="lift_joint" else "rad" for n in names]
                self.parts[part] = (ids,dict(source="PhysX articulation",source_clock="isaac_simulation_time",
                    fields=[field("joint_position",names,units),field("joint_velocity",names,[u+"/s" for u in units])]))
            self.writer = EpisodeWriter(self.out/"dataset",self.source_id,
                robot=dict(model="H012",arms=["right_arm"],prim_path=self.w.robot_path,
                           gripper_stroke_model=self.w.model),
                task=self.spec["task"],instruction=self.spec["instruction"],layout=layout,
                cameras=list(self.w.rig.views) if self.w.rig else [],
                simulation=dict(simulator="Isaac Sim",version="6.2",engine="CPU PhysX",assets=getattr(self.w,"archived_assets",[]),
                     source_clock="isaac_simulation_time",step_ns=round(1e9/PHYSICS_HZ),
                     seed=self.spec["seed"],scene="D3 026 储能开关",
                     realized=dict(assets=self.manifest["assets"],protocol=self.manifest["protocol"],
                                   episode=self.spec["id"],initial_q_rad=obs["q"].tolist())),
                source="program" if self.manifest["policy"] in ("reference","hold") else "policy",state="active")
            self.state(obs)
        return self.images("initial" if self.preview else None)

    def stamp(self):
        return self.writer.now(), round(self.w.sim.get_simulation_time()*1e9)

    def action(self,q,width):
        if not self.writer:
            return
        from scripts.human_episode_hdf5 import field
        ts,sim = self.stamp()
        for interface,source,names,values,units in (
            ("right_arm_absolute","H012 final absolute targets",JOINTS,q,["rad"]*6),
            ("right_gripper_width","H012 metric gripper command accepted by native linkage adapter",
             ["right_gripper_width"],[width],["m"]),
            ("right_gripper_native","PhysX final leader target after H012 linkage conversion",
             ["right_gripper_joint"],[self.w.targets[0,self.w.gripper]],["rad"])):
            arr = np.asarray(values,np.float32)
            definition = dict(source=source,source_clock="isaac_simulation_time",fields=[field("action",names,units)])
            self.writer.append("/action/"+interface,definition,dict(action=arr),dict(action=np.isfinite(arr)),ts,sim)

    def state(self,obs):
        if not self.writer:
            return
        from scripts.human_episode_hdf5 import field
        q = self.w.arm.get_dof_positions()[0].copy()
        dq = self.w.arm.get_dof_velocities()[0].copy()
        ts,sim = self.stamp()
        for part,(ids,definition) in self.parts.items():
            vals = dict(joint_position=q[ids],joint_velocity=dq[ids])
            if not all(np.isfinite(v).all() for v in vals.values()):
                raise ValueError("整机关节反馈含无效数值")
            self.writer.append("/observation/joint_state/"+part,definition,vals,
                               {k:np.isfinite(v) for k,v in vals.items()},ts,sim)
        definition = dict(source="PhysX measured gripper leader angle and packaged linkage FK",
                          source_clock="isaac_simulation_time",fields=[field("width",["right_gripper_width"],["m"])])
        self.writer.append("/observation/gripper/right",definition,
                           dict(width=np.array([obs["width"]],np.float32)),dict(width=np.array([True])),ts,sim)
        if self.flange_frames:
            from scipy.spatial.transform import Rotation
            from .d3_world import transform
            links = self.w.arm.get_link_transforms()[0]
            for name,local in self.flange_frames.items():
                part = name.split("_6_link")[0]
                pose = transform(links[self.w.links[name]]) @ local
                frame = part+"_flange"
                schema = dict(source="PhysX link pose with H012 authored flangeFrame",source_clock="isaac_simulation_time",
                    fields=[field("position",["x","y","z"],["m"]*3,"world",frame),
                            field("orientation",["qx","qy","qz","qw"],["1"]*4,"world",frame)])
                values = dict(position=pose[:3,3].astype(np.float32),
                              orientation=Rotation.from_matrix(pose[:3,:3]).as_quat().astype(np.float32))
                self.writer.append("/observation/end_effector/"+part+"/flange",schema,values,dict(pose=True),ts,sim)
        # 按原始关节顺序保存全柜、整机、基座与接触，三维回放可以重建同一物理时刻。
        self.audit.append((ts,sim,q,self.w.cabinet.view.get_dof_positions()[0].copy(),
                           self.w.arm.get_root_transforms()[0].copy(),obs["angle"],
                           obs["pad"].copy(),obs["clearance_m"]))

    def phase(self,name):
        self.previous_phase = name
        if self.writer:
            self.writer.event("phase","controller",name,{})

    def images(self,save=None):
        if not self.w.rig:
            return {}
        images = self.w.rig.capture(self.w)
        if self.writer:
            ts,sim = self.stamp()
            for role,im in images.items():
                self.writer.rgb(role,im,ts,sim,"Isaac RTX "+role,"isaac_simulation_time",self.w.rig.calibration[role])
        if save:
            from PIL import Image
            previews = {**images, "wrist": self.w.rig.capture_wrist(self.w)}
            for role,im in previews.items():
                Image.fromarray(im).save(self.out/(save+"_"+role+".png"))
        return images

    def frame(self,phase,obs):
        images = self.images() if self.writer or self.manifest["policy"] in ("http","lerobot") else {}
        if self.writer:
            ts,sim = self.stamp()
            bodies = np.concatenate((self.w.arm.get_link_transforms()[0],
                                     self.w.cabinet.view.get_link_transforms()[0]))
            self.poses.append((ts,sim,bodies,self.w.read_lamp_material()))
        return images

    def finish(self,result):
        if self.preview and self.w.rig and result["status"]=="scored":
            self.images("final")
        if self.writer is None:
            return None
        from scripts.human_episode_replay import validate
        writer = self.writer
        self.writer = None
        try:
            trace = writer.tx.work/"d3_physics.npz"
            keys = ("timestamp_ns","source_timestamp_ns","robot_q","cabinet_q","base_pose_xyzw","knob_deg",
                    "pad_impulse_Ns","clearance_m")
            np.savez_compressed(trace,**{k:np.asarray(v) for k,v in zip(keys,zip(*self.audit),strict=True)},
                                robot_names=self.names,cabinet_names=self.cabinet_names)
            metrics = writer.tx.work/"result.json"
            atomic_json(metrics,result)
            assets = [(trace,"d3_physics"),(metrics,"evaluation")]
            if self.poses:
                pose_file = writer.tx.work/"d3_link_poses.npz"
                ts,sim,poses,lamp = zip(*self.poses)
                np.savez_compressed(pose_file,timestamp_ns=ts,source_timestamp_ns=sim,poses=poses,lamp_on=lamp,
                    paths=[*self.w.arm.link_paths[0],*self.w.cabinet.view.link_paths[0]],
                    lamp_path=str(self.w.cabinet.root.AppendPath(self.w.cabinet.optics["018"])))
                assets.append((pose_file,"d3_link_poses"))
            outcome = "unknown" if result["status"]!="scored" else ("success" if result["success"] else "failure")
            if result["status"]=="error":
                writer.errors.append(result["error"])
            row = writer.seal(writer.now()+1,outcome,result["reason"],assets=assets)
            verified = validate(Path(row["episode_path"]))
            from scripts.review_human_episode import build
            build(self.out/"dataset",row["episode_id"],self.out/"reviews"/(row["episode_id"]+".html"))
            return dict(episode_id=row["episode_id"],path=row["path"],quality=verified["quality_status"],
                        aligned_frames=row["aligned_frame_count"],training_frames=row["training_frame_count"])
        finally:
            writer.close()
