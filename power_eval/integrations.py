"""隔离加载 LeRobot，使用同一个官方 EnvHub 加载器联调 SO-101 与 H012。"""
import fcntl
import hashlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

from .protocol import ROOT, atomic_json

SO101_REV = "ccbdf2be7f8494e39f68f36e36c4fbdb72aa3a3d"
# Isaac 环境已经提供 torch、gymnasium 及图像运行时。在独立目录补充这一版实际调用的依赖。
WHEELS = ["lerobot==0.7.0","draccus==0.11.6","mergedeep==1.3.4","typing-inspect==0.9.0",
          "mypy-extensions==1.1.0","transformers==5.22.0","tokenizers==0.23.1"]


def prepare_lerobot():
    base = ROOT/"outputs/dependencies"
    base.mkdir(parents=True,exist_ok=True)
    identity = hashlib.sha256("\n".join(WHEELS).encode()).hexdigest()[:12]
    target = base/("power_eval_lerobot_"+identity)
    with (base/(target.name+".lock")).open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        if not target.is_dir():
            with tempfile.TemporaryDirectory(dir=base) as scratch:
                packages = Path(scratch)/"packages"
                subprocess.run([sys.executable,"-m","pip","install","--disable-pip-version-check","--no-deps",
                                "--only-binary=:all:","--target",str(packages),*WHEELS],check=True)
                packages.rename(target)
    if str(target) not in sys.path:
        sys.path.insert(0,str(target))
    return target


def hub_smoke(provider, seed, output):
    from huggingface_hub import snapshot_download
    prepare_lerobot()
    from lerobot.sim.integrations import envhub
    if provider == "so101":
        cache = ROOT/"outputs/dependencies/power_eval_hub"
        options = dict(repo_id="lerobot/so101-tabletop-isaac",revision=SO101_REV,cache_dir=cache,
                       allow_patterns=["env.py","README.md","so101_new_calib/*","textures/*"])
        try:
            source = snapshot_download(**options, local_files_only=True)
            if not (Path(source)/"so101_new_calib/configuration/so101_new_calib_base.usd").is_file():
                raise FileNotFoundError("SO-101 缓存尚不完整")
        except FileNotFoundError:
            source = snapshot_download(**options)
        kwargs = {"episode_length": 2}
    else:
        source = str(ROOT/"power_eval/envhub")
        kwargs = {"task":"press_green", "horizon":2, "rgb":True}
    suite = envhub.make_envs(str(source), n_envs=1, use_async_envs=False, trust_remote_code=True, **kwargs)
    vector = next(iter(suite.values()))[0]
    try:
        obs,_ = vector.reset(seed=[seed])
        state = obs["agent_pos"]
        cameras = {k: list(frame.shape) for k,frame in obs["pixels"].items()}
        if state.shape != (1,6) or set(cameras) != {"front","wrist"}:
            raise RuntimeError("相机或状态命名与接入契约不符")
        for image in obs["pixels"].values():
            if image.shape != (1,480,640,3) or image.dtype != np.uint8 or image.std() < 1:
                raise RuntimeError("EnvHub 相机帧异常")
        for _ in range(2):
            obs,reward,terminated,truncated,info = vector.step(state.copy())
        if not truncated[0] or terminated[0] or not np.isfinite(obs["agent_pos"]).all():
            raise RuntimeError("静止策略未得到预期的超时和有限关节反馈")
        result = {"provider":provider,"source":str(source),"revision":SO101_REV if provider=="so101" else None,
                  "loader":"lerobot 0.7.0 EnvHub","seed":seed,"actions":2,"policy":"hold",
                  "shapes":cameras,"state":list(state.shape),"reward":float(reward[0]),
                  "terminated":bool(terminated[0]),"truncated":bool(truncated[0]),"interface_pass":True}
        if output:
            atomic_json(output,result)
        print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)
    finally:
        vector.close()
