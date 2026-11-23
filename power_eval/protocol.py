"""任务、物理参与者和语言标签独立登记；种子确定初态，重复号只标识重复试验。"""
import hashlib
import json
import tempfile
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "assets/l3_operable"
PROTOCOL = "routemanager.power_button/v1"
ARENA_REV = "ccc08da56e07b867ecf01af795092440142fe920"
SEEDS = (72001, 72007, 72011, 72019, 72029, 72031, 72043, 72047, 72053, 72073)
JOINTS = tuple(f"right_arm_{i}_joint" for i in range(1, 7))
BUTTONS = {"green": "object_0_variant", "red": "object_1"}
TASKS = {"press_green": ("green",), "press_red": ("red",),
         "green_then_red": ("green", "red"), "red_then_green": ("red", "green")}
COLORS = {"green": "绿", "red": "红"}
SLOTS = {"green": "上", "red": "下"}
LANGUAGE = ("canonical", "paraphrase", "attribute", "spatial", "heldout")
NOMINAL = np.array([0.12, 0.30, 1.13, 0.25, -0.68, 1.55])
GRIPPER_ANGLE = 0.83
PHYSICS_HZ = 240
CONTROL_HZ = 30
DEFAULT_HORIZON = 180


def prompt(task, family):
    goals = TASKS[task]
    def clause(button):
        return {
            "canonical": f"按下{COLORS[button]}色按钮并松开",
            "paraphrase": f"把{COLORS[button]}钮按动一次，再放手让它回弹",
            "attribute": f"按压圆帽为{COLORS[button]}色的控件并释放",
            "spatial": f"按一下两枚按钮中位于{SLOTS[button]}方的那枚，再移开手指",
            "heldout": f"让{COLORS[button]}色按钮触发一次，随后使它回弹",
        }[family]
    return "，然后".join(clause(k) for k in goals) + "。"


def initial_arm(seed, perturbed=False):
    rng = np.random.default_rng(seed)
    # 台架测试分布。幅度是实验变量，以弧度给出，不对应现场标定公差。
    return NOMINAL + rng.uniform(-1, 1, 6) * (0.065 if perturbed else 0.015)


def episodes(tasks, families, seeds, repeats):
    for task in tasks:
        for family in families:
            for seed in seeds:
                for repeat in range(1, repeats + 1):
                    yield {"task": task, "language": family, "seed": seed, "repeat": repeat,
                           "instruction": prompt(task, family),
                           "id": f"{task}-{family}-s{seed}-r{repeat}"}


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def robot_asset(explicit=None):
    if explicit:
        return Path(explicit).expanduser().resolve(strict=True)
    directory = ROOT / "third_party/vla_assets/L2_仿真运行/机器人/H012_RM65"
    current = directory / "当前版本/rm65_right_arm_gripper.usd"
    if current.is_file():
        return current.resolve()
    candidates = sorted({p.resolve() for p in directory.rglob("rm65_right_arm_gripper.usd")})
    if len(candidates) != 1:
        raise ValueError(f"找到 {len(candidates)} 个 H012 单右臂，请用 --robot-usd 指定本次资产")
    return candidates[0]


def atomic_json(path, data):
    atomic_text(path,json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False))


def atomic_text(path, text):
    path = Path(path)
    with tempfile.NamedTemporaryFile("w",encoding="utf-8",dir=path.parent,prefix="."+path.name,
                                     suffix=".tmp",delete=False) as stream:
        temp = Path(stream.name)
        try:
            stream.write(text)
            stream.close()
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)
