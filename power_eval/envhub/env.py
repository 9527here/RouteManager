"""LeRobot 本地 EnvHub 入口，加载本项目的 H012 台架与 Arena 评分。"""
import sys
from pathlib import Path

project = str(Path(__file__).resolve().parents[2])
if project not in sys.path:
    sys.path.insert(0, project)

from power_eval.env import make_env as _make_env
from power_eval.protocol import CONTROL_HZ, JOINTS

LEROBOT_SIM = {"fps": CONTROL_HZ, "control_mode": "position", "semantics": "h012-right-absolute-joint-radians-v1",
               "state_names": list(JOINTS), "action_names": list(JOINTS), "robot_type": "h012_right"}


def make_env(n_envs=1, use_async_envs=False, **kwargs):
    if kwargs.get("action_mode", "joint") != "joint":
        raise ValueError("该 EnvHub 入口声明绝对关节弧度；末端动作评测使用项目工作台")
    return _make_env(n_envs=n_envs, use_async_envs=use_async_envs, **kwargs)
