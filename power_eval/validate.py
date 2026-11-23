"""原生验收同时检查机械动作、双路动态成像和独立评分。"""
import json
import traceback

import numpy as np

from .env import PowerButtonEnv, boot
from .policies import ReferencePolicy
from .protocol import atomic_json


def verify(output=None):
    app = boot()
    env = None
    exit_code = 0
    try:
        env = PowerButtonEnv(app=app, rgb=True, task="green_then_red")
        obs, _ = env.reset(seed=2908)
        w = env.world
        initial_q, initial_time = w.q(), w.sim.get_simulation_time()
        first, second = w.images(), w.images()
        if w.sim.get_simulation_time() != initial_time or not np.array_equal(w.q(),initial_q):
            raise RuntimeError("单独渲染改变了物理时钟或关节状态")
        def change(frame, reference):
            return float(np.abs(frame.astype(np.float32) - reference).mean())
        still = {k:change(second[k],v) for k,v in first.items()}
        moving = dict.fromkeys(first,0.)
        policy = ReferencePolicy(env,"reference")
        policy.reset(obs,env.task_description,2908)
        for _ in range(env.horizon):
            action,_ = policy.act(obs,env.task_description)
            obs,_,terminated,truncated,info = env.step(action)
            for k,v in obs["pixels"].items():
                moving[k] = max(moving[k],change(v,first[k]))
            if terminated or truncated:
                break
        if not info["is_success"] or any(moving[k] <= max(1.,3*still[k]) for k in still):
            raise RuntimeError(f"顺序接触或运动成像未通过，结果 {info['reason']}，静态 {still}，动态 {moving}")
        result = {"pass":True,"seed":2908,"mount_error_mm":w.mount_error_mm, "events":info["events"],
                  "still_rgb_mae":still, "motion_rgb_max_mae":moving,"render_preserved_physics":True}
        if output:
            atomic_json(output,result)
        print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)
    except BaseException:
        exit_code = 1
        traceback.print_exc()
        raise
    finally:
        if env is not None:
            env.close()
        app.close(exit_code=exit_code)
