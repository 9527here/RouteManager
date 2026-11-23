"""与 LeRobot EnvHub 一致的 Gymnasium 入口；评分和策略观测分别构造。"""
from functools import partial
import time

import gymnasium as gym
import numpy as np
from gymnasium import spaces
from scipy.spatial.transform import Rotation

from .protocol import BUTTONS, DEFAULT_HORIZON, TASKS, prompt, robot_asset

_SHARED_APP = None
_EMBEDDED_ACTIVE = False


def boot():
    from .arena_runtime import prepare
    prepare()
    from isaacsim import SimulationApp
    return SimulationApp({"headless": True, "hide_ui": True, "disable_viewport_updates": True,
                          "extra_args": ["--/exts/isaacsim.core.simulation_manager/default_engine=physx",
                                         "--/exts/isaacsim.physics.newton/auto_switch_on_startup=false"]})


def _pressed(env, key):
    return [env.world.loaded_peak[key] >= env.world.press_m]


def _released(env, key):
    w = env.world
    return [abs(w.travel()[key]) <= w.release_m and key not in w.impulses and w.clearance(key) >= w.retreat_m]


class InvalidAction(ValueError):
    """策略输出不符合本次动作契约。"""


class PowerButtonEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 30}

    def __init__(self, app=None, robot=None, task="press_green", language="canonical", rgb=False,
                 action_mode="joint", horizon=DEFAULT_HORIZON, perturbed=False, background=None, scene_file=None):
        if task not in TASKS or action_mode not in ("joint", "ee") or horizon < 1:
            raise ValueError("无效的任务、动作表示或回合长度")
        self.task, self.language = task, language
        self.task_description = prompt(task, language)
        global _SHARED_APP, _EMBEDDED_ACTIVE
        self.embedded = app is None
        if self.embedded:
            if _EMBEDDED_ACTIVE:
                raise RuntimeError("当前进程已有活动的 H012 环境")
            if _SHARED_APP is None:
                import atexit
                _SHARED_APP = boot()
                atexit.register(_SHARED_APP.close)
            app = _SHARED_APP
        self.app = app
        from .world import ButtonWorld
        self.world = ButtonWorld(self.app, robot_asset(robot), rgb, background, scene_file)
        if self.embedded:
            _EMBEDDED_ACTIVE = True
        self.rgb, self.action_mode, self.horizon, self.perturbed = rgb, action_mode, horizon, perturbed
        obs_space = {"agent_pos": spaces.Box(-np.inf, np.inf, (6,), np.float32)}
        if rgb:
            obs_space["pixels"] = spaces.Dict({k: spaces.Box(0, 255, (480,640,3), np.uint8) for k in ("front","wrist")})
        self.observation_space = spaces.Dict(obs_space)
        if self.action_mode == "joint":
            lo, hi = self.world.kin.limits.T.astype(np.float32)
            self.action_space = spaces.Box(lo, hi, dtype=np.float32)
        else:
            self.action_space = spaces.Box(-np.inf, np.inf, (6,), np.float32)
        self.ended = True

    def _obs(self):
        self.observation_ns = time.perf_counter_ns()
        obs = {"agent_pos": self.world.q().astype(np.float32)}
        if self.rgb:
            obs["pixels"] = self.world.images()
        return obs

    def reset(self, *, seed=None, options=None):
        from isaaclab_arena.progress_tracking.completion_criteria import CompletionCriteria
        from isaaclab_arena.progress_tracking.progress_tracker import ProgressTracker
        from isaaclab_arena.tasks.predicates.temporal import TrueForConsecutiveStepsCfg
        super().reset(seed=seed)
        options = options or {}
        self.task = options.get("task", self.task)
        self.language = options.get("language", self.language)
        self.task_description = prompt(self.task, self.language)
        self.goals = TASKS[self.task]
        predicates = []
        for key in self.goals:
            predicates.extend([partial(_pressed, key=key),
                               TrueForConsecutiveStepsCfg(predicate=partial(_released, key=key), required_steps=3)])
        self.tracker = ProgressTracker([CompletionCriteria("press_and_release", predicate_sequence=predicates)], 1, "cpu")
        self.world.reset(seed, self.perturbed)
        self.step_count = self.progress = 0
        self.ended = False
        self.peaks = {k: 0. for k in BUTTONS}
        self.impulses = {k: 0. for k in BUTTONS}
        self.events = []
        return self._obs(), {"is_success": False}

    def convert_action(self, action):
        try:
            values = np.asarray(action, dtype=np.float64)
        except (ValueError, TypeError, OverflowError) as exc:
            raise InvalidAction("策略动作不能转换为数值") from exc
        if values.shape != (6,) or not np.isfinite(values).all():
            raise InvalidAction("策略动作必须是 6 个有限数值")
        if self.action_mode == "ee":
            try:
                return self.world.kin.inverse(values[:3], Rotation.from_rotvec(values[3:]).as_matrix(), self.world.q())
            except ValueError as exc:
                raise InvalidAction(str(exc)) from exc
        lo, hi = self.world.kin.limits.T
        if np.any(values < lo - 1e-6) or np.any(values > hi + 1e-6):
            raise InvalidAction("关节动作超过当前资产限位")
        return values

    def step(self, action):
        import torch
        if self.ended:
            raise RuntimeError("新回合需要先 reset")
        w = self.world
        target = self.goals[self.progress // 2]
        w.advance(self.convert_action(action))
        self.step_count += 1
        for key in BUTTONS:
            self.peaks[key] = max(self.peaks[key], w.peak[key])
            self.impulses[key] = max(self.impulses[key], w.impulses.get(key, 0.))
        wrong = [k for k in BUTTONS if k != target and (k in w.impulses or w.peak[k] >= w.press_m)]
        reason = "non_target_contact" if w.forbidden else "wrong_button" if wrong else None
        if not reason:
            self.tracker.step(self, torch.tensor([self.step_count]))
            events = self.tracker.get_events()[0]
            if len(events) > self.progress:
                self.events.append({"step": self.step_count, "button": target,
                                    "phase": "press" if self.progress % 2 == 0 else "release",
                                    "loaded_travel_mm": w.loaded_peak[target]*1000,
                                    "residual_mm": abs(w.travel()[target])*1000,
                                    "normal_clearance_mm": w.clearance(target)*1000})
            self.progress = len(events)
        success = bool(self.tracker.is_complete().item()) and reason is None
        terminated = bool(reason or success)
        truncated = self.step_count >= self.horizon and not terminated
        self.ended = terminated or truncated
        info = {"is_success": success, "reason": reason or ("success" if success else "timeout" if truncated else None),
                "progress": self.progress, "steps": self.step_count, "wrong_buttons": wrong,
                "forbidden_contacts": sorted(w.forbidden), "events": list(self.events),
                "peak_travel_mm": {k: v*1000 for k,v in self.peaks.items()},
                "final_residual_mm": {k: abs(v)*1000 for k,v in w.travel().items()},
                "max_pad_impulse_Ns": dict(self.impulses)}
        return self._obs(), self.progress/(2*len(self.goals)), terminated, truncated, info

    def render(self):
        if not self.rgb:
            raise RuntimeError("需要在创建环境时启用 rgb")
        return self.world.images()["front"]

    def close(self):
        global _EMBEDDED_ACTIVE
        if self.world is not None:
            self.world.close()
            self.world = None
            if self.embedded:
                _EMBEDDED_ACTIVE = False


def make_env(n_envs=1, use_async_envs=False, cfg=None, **kwargs):
    """本地 EnvHub 工厂，每个进程承载一个 Kit 实例，种子按回合传入。"""
    if n_envs != 1 or use_async_envs:
        raise ValueError("H012 原生物理环境每进程一套，请串行提交测试种子")
    kwargs.setdefault("rgb", True)
    if cfg is not None and getattr(cfg, "task", None):
        kwargs.setdefault("task", cfg.task)
    task = kwargs.get("task", "press_green")
    return {task: {0: gym.vector.SyncVectorEnv([partial(PowerButtonEnv, **kwargs)])}}
