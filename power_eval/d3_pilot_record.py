"""记录 D3 验收的物理子步、下发动作和同一物理时刻的原始相机画面。"""

import json
from contextlib import ExitStack
from pathlib import Path

import numpy as np
from PIL import Image

from .protocol import atomic_json


class PilotRecorder:
    def __init__(self, world, directory, ros=None, *, images=True):
        if images and world.rig is None:
            raise ValueError("带图验收需要胸部和右腕相机")
        self.w, self.ros, self.images = world, ros, images
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.phase_name = "initial"
        self.frame_index = 0
        self.last_command = None
        self.camera_shapes = None
        self.joint_names = list(world.arm.shared_metatype.dof_names)
        self._files = ExitStack()
        try:
            self.actions = self._open("actions.jsonl")
            self.physics = self._open("physics.jsonl")
            self.observations = self._open("observations.jsonl")
            if not images:
                self._write_calibration({})
        except BaseException:
            self.close()
            raise

    def _open(self, name):
        return self._files.enter_context((self.directory / name).open("x", encoding="utf-8", buffering=1))

    def _stamp(self):
        return round(self.w.sim.get_simulation_time() * 1_000_000_000)

    @staticmethod
    def _append(file, row):
        file.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")

    def _write_calibration(self, cameras):
        atomic_json(self.directory / "calibration.json", {
            "source_clock": "isaac_simulation_time",
            "cameras": cameras,
            "right_arm_joint_names": [self.joint_names[i] for i in self.w.joints],
            "robot_joint_names": self.joint_names,
            "robot_joint_position_units": ["m" if name == "lift_joint" else "rad" for name in self.joint_names],
        })

    def begin(self, obs):
        self.state(obs)
        return self.frame(self.phase_name, obs)

    def phase(self, name):
        self.phase_name = name

    def action(self, q, width):
        self.last_command = {
            "stamp_ns": self._stamp(),
            "phase": self.phase_name,
            "joints_rad": np.asarray(q, dtype=float).tolist(),
            "width_m": float(width),
        }
        self._append(self.actions, self.last_command)

    def state(self, obs):
        self._append(self.physics, {
            "stamp_ns": self._stamp(),
            "phase": self.phase_name,
            "joints_rad": obs["q"].tolist(),
            "angle_deg": float(obs["angle"]),
            "pad_impulses_Ns": obs["pad"].tolist(),
            "clearance_m": float(obs["clearance_m"]),
            "forbidden_contacts": obs["forbidden"],
            "width_m": float(obs["width"]),
        })

    def frame(self, phase, obs):
        stamp = self._stamp()
        pixels = self.w.rig.capture(self.w) if self.images else {}
        if self._stamp() != stamp:
            raise RuntimeError("D3 相机曝光期间跨越了物理步")
        if self.images and set(pixels) != {"chest", "wrist"}:
            raise RuntimeError("D3 同一物理步的胸部和右腕图像未收齐")
        shapes = {}
        for name, rgb in pixels.items():
            if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
                raise ValueError(f"{name} 图像需要 rgb8 H×W×3 缓冲")
            shapes[name] = rgb.shape[:2]
        if self.camera_shapes is None and pixels:
            self.camera_shapes = shapes
            self._write_calibration({
                name: {**self.w.rig.calibration[name], "width": width, "height": height, "encoding": "rgb8"}
                for name, (height, width) in shapes.items()
            })
        elif self.camera_shapes is not None and shapes != self.camera_shapes:
            raise ValueError("同一 D3 验收期间相机图像尺寸发生变化")

        robot_joints = self.w.arm.get_dof_positions()[0].tolist()
        lamp_on = bool(self.w.read_lamp_material())
        if self._stamp() != stamp:
            raise RuntimeError("D3 相机与关节反馈不在同一物理步")
        if self.ros is not None:
            self.ros.publish(obs, pixels, stamp)
        files = {}
        for name, rgb in pixels.items():
            relative = Path("frames") / name / f"{self.frame_index:06d}.png"
            destination = self.directory / relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(rgb).save(destination, format="PNG", compress_level=1)
            files[name] = relative.as_posix()
        self._append(self.observations, {
            "stamp_ns": stamp,
            "phase": phase,
            "frame_index": self.frame_index,
            "images": files,
            "joints_rad": obs["q"].tolist(),
            "robot_joint_positions": robot_joints,
            "width_m": float(obs["width"]),
            "angle_deg": float(obs["angle"]),
            "lamp_018_on": lamp_on,
        })
        self.frame_index += 1
        return pixels

    def close(self):
        self._files.close()

    def __enter__(self):
        return self

    def __exit__(self, *_exc_info):
        self.close()
