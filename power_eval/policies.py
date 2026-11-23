"""内置物理参考与外部策略入口。外部策略只接收关节反馈、指令及启用的相机。"""
import base64
import io
import json
import urllib.request
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def action_from_joints(env, q):
    if env.action_mode == "joint":
        return q
    point, rot = env.world.kin.forward(q)
    return np.r_[point, Rotation.from_matrix(rot).as_rotvec()]


class ReferencePolicy:
    """读取目标几何和机械阶段的脚本，用作物理正负对照。"""
    def __init__(self, env, mode):
        self.env, self.mode = env, mode

    def reset(self, observation, instruction, seed):
        self.start = observation["agent_pos"].copy()
        self.last = self.start.copy()
        self.stage = None
        self.approached = False
        self.gap = .024

    def act(self, observation, instruction):
        env, w = self.env, self.env.world
        if self.mode == "hold":
            return action_from_joints(env, self.start), False
        target = env.goals[env.progress // 2]
        if self.mode == "wrong":
            target = "red" if target == "green" else "green"
        if self.stage != env.progress:
            self.stage, self.approached, self.gap = env.progress, False, .024
        pre = w.centers[target] - w.forward * .024
        if np.linalg.norm(w.tip() - pre) < .002:
            self.approached = True
        if env.progress % 2 == 0 and self.approached:
            self.gap = max(-.003, self.gap - .0008)
        else:
            self.gap = .024
        point = w.centers[target] - w.forward * self.gap
        q = w.kin.inverse(point, w.orientation, self.last)
        delta = q - self.last
        self.last = self.last + delta / max(1., np.max(np.abs(delta)) / .035)
        return action_from_joints(env, self.last), False


class HTTPPolicy:
    def __init__(self, url, action_mode, model_id):
        self.url, self.action_mode, self.model_id = url, action_mode, model_id

    def _request(self, payload):
        req = urllib.request.Request(self.url, data=json.dumps(payload, allow_nan=False).encode(),
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=30) as response:
            result = json.load(response)
        if result.get("model_id") != self.model_id:
            raise ValueError("策略服务返回的 model_id 与登记版本不同")
        return result

    def reset(self, observation, instruction, seed):
        self._request({"op": "reset", "instruction": instruction, "seed": seed, "action_mode": self.action_mode})

    def act(self, observation, instruction):
        from PIL import Image
        payload = {"op": "act", "instruction": instruction, "action_mode": self.action_mode,
                   "observation.state": observation["agent_pos"].tolist()}
        for name, image in observation.get("pixels", {}).items():
            stream = io.BytesIO()
            Image.fromarray(image).save(stream, format="PNG")
            payload[f"observation.images.{name}"] = base64.b64encode(stream.getvalue()).decode("ascii")
        result = self._request(payload)
        assisted = result.get("human_intervention", False)
        if not isinstance(assisted, bool):
            raise ValueError("human_intervention 必须是布尔值")
        return result["action"], assisted


class LeRobotPolicy:
    """加载本机 LeRobot checkpoint 和随权重导出的归一化、反归一化处理器。"""
    def __init__(self, checkpoint, device, robot_type="h012_right"):
        import torch
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import get_policy_class, make_pre_post_processors
        from lerobot.policies.utils import prepare_observation_for_inference
        directory = Path(checkpoint).resolve(strict=True)
        cfg = PreTrainedConfig.from_pretrained(directory)
        cfg.device = device
        self.policy = get_policy_class(cfg.type).from_pretrained(directory, config=cfg).to(device).eval()
        self.pre, self.post = make_pre_post_processors(cfg, pretrained_path=directory,
            preprocessor_overrides={"device_processor": {"device": device}})
        self.torch, self.device, self.robot_type = torch, device, robot_type
        self.prepare_observation = prepare_observation_for_inference

    def reset(self, observation, instruction, seed):
        self.torch.manual_seed(seed)
        self.policy.reset()
        self.pre.reset()
        self.post.reset()

    def act(self, observation, instruction):
        torch = self.torch
        batch = {"observation.state": observation["agent_pos"]}
        for name, image in observation.get("pixels", {}).items():
            batch[f"observation.images.{name}"] = image
        batch = self.prepare_observation(batch, torch.device(self.device), task=instruction, robot_type=self.robot_type)
        with torch.inference_mode():
            action = self.post(self.policy.select_action(self.pre(batch)))
        return action.detach().cpu().numpy().reshape(-1), False
