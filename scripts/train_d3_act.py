"""从已封存的 D3 成功示教训练本地 LeRobot ACT。以仿真控制步索引动作块。"""

import argparse
import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import h5py
import numpy as np
import torch
import torchvision.transforms.functional as vision

from power_eval.integrations import prepare_lerobot
from power_eval.protocol import atomic_json, digest

STATE = "observation.state"
ACTION = "action"
IMAGE = "observation.images.wrist"
SHAPE = (72, 96)
CHUNK = 96
REPLAN = 90
ARM = "action/right_arm_absolute"
GRIP = "action/right_gripper_width"
WRIST = "observation/images/wrist/rgb"
Q = "observation/joint_state/right_arm"
WIDTH = "observation/gripper/right"


def read_images(path, frame_numbers):
    if frame_numbers != sorted(set(frame_numbers)):
        raise ValueError("相机索引未随控制步递增")
    expression = "+".join(f"eq(n,{i})" for i in frame_numbers)
    decoded = subprocess.run(
        [
            "ffmpeg",
            "-nostdin",
            "-loglevel",
            "error",
            "-threads",
            "1",
            "-i",
            str(path),
            "-vf",
            f"select='{expression}'",
            "-vsync",
            "0",
            "-pix_fmt",
            "rgb24",
            "-threads",
            "1",
            "-f",
            "rawvideo",
            "pipe:1",
        ],
        check=True,
        stdout=subprocess.PIPE,
    )
    frames = np.frombuffer(decoded.stdout, np.uint8).reshape(len(frame_numbers), 480, 640, 3)
    images = []
    for frame, rgb in zip(frame_numbers, frames, strict=True):
        if rgb.std() < 1:
            raise ValueError(f"{path} 第 {frame} 帧不可用")
        tensor = torch.from_numpy(rgb.copy()).permute(2, 0, 1).float().div_(255)
        images.append(vision.resize(tensor, list(SHAPE)).half().numpy())
    return np.stack(images)


def read_episode(dataset, row):
    source = dataset / row["path"]
    (video,) = [v for v in row["video_assets"] if v["source_path"] == "/" + WRIST]
    movie = dataset / video["uri"]
    if digest(source) != row["sha256"] or digest(movie) != video["sha256"]:
        raise ValueError(f"归档校验失败 {row['episode_id']}")
    if (row["task_id"], row["quality_status"], row["task_result"], row["control_source"]) != (
        "d3_storage_knob_on",
        "PASS",
        "success",
        "program",
    ):
        raise ValueError("该训练器只读取通过验收的 D3 026 脚本示教")
    with h5py.File(source) as f:
        if not f["metadata/complete"][()] or f["metadata/schema_version"].asstr()[()] != "5.0.0":
            raise ValueError("需要已封存的 HDF5 5.0.0")
        t = f[ARM + "/source_timestamp_ns"][:]
        if not np.array_equal(t, f[GRIP + "/source_timestamp_ns"][:]) or not np.all(np.diff(t) > 0):
            raise ValueError("手臂和夹爪控制步不一致")
        state_t = f[Q + "/source_timestamp_ns"][:]
        qi = np.searchsorted(state_t, t)
        if not np.array_equal(state_t[qi], t) or not np.array_equal(
            t, f[WIDTH + "/source_timestamp_ns"][:][qi]
        ):
            raise ValueError("控制时刻缺少同步反馈")
        if not np.all(f[Q + "/timestamp_ns"][:][qi] <= f[ARM + "/timestamp_ns"][:]):
            raise ValueError("反馈晚于动作下发")
        state = np.column_stack((f[Q + "/joint_position"][:][qi], f[WIDTH + "/width"][:][qi]))
        actions = np.column_stack((f[ARM + "/action"][:], f[GRIP + "/action"][:]))
        allowed = f["aligned/training_valid"][:]
        idx = f["aligned/source_indices/" + ARM][:]
        idx_grip = f["aligned/source_indices/" + GRIP][:]
        vi = f["aligned/source_indices/" + WRIST][:]
        times = f[WRIST + "/source_timestamp_ns"][:]
        rgb_valid = f[WRIST + "/valid/rgb"][:].reshape(-1)
        frames = {}
        for frame in np.flatnonzero(allowed & (idx >= 0) & (idx == idx_grip) & (vi >= 0)):
            k = idx[frame]
            if times[vi[frame]] == t[k] and rgb_valid[vi[frame]]:
                frames.setdefault(int(k), int(frame))
        valid = np.zeros(len(t), dtype=bool)
        valid[list(frames)] = True
        for group, key, indices in (
            (ARM, "action", slice(None)),
            (GRIP, "action", slice(None)),
            (Q, "joint_position", qi),
            (WIDTH, "width", qi),
        ):
            if not f[group + "/valid/" + key][:][indices][valid].all():
                raise ValueError("控制步含无效状态或动作")
        if not np.isfinite(state[valid]).all() or not np.isfinite(actions[valid]).all():
            raise ValueError("记录包含非有限值")
        if not frames:
            raise ValueError("找不到有效的同步控制步")
        starts = set(range(min(frames), len(t), 6))
        for k in range(0, len(t), REPLAN):
            starts.update(range(k - 3, k + 4))
        starts.add(max(frames))
        starts = np.array(sorted(starts.intersection(frames)), dtype=int)
        aligned_count, eligible_count = len(allowed), int(allowed.sum())
    images = read_images(movie, [frames[k] for k in starts])
    offsets = starts[:, None] + np.arange(CHUNK)
    bounded = np.minimum(offsets, len(actions) - 1)
    # 缺步即结束动作块，不能把缺失的两侧当作连续动作。
    mask = np.logical_and.accumulate((offsets < len(t)) & valid[bounded], axis=1)
    return {
        "state": state[starts],
        "action": actions[bounded],
        "mask": mask,
        "image": images,
        "starts": starts,
        "states_for_stats": state[valid],
        "actions_for_stats": actions[valid],
        "info": {
            "id": row["episode_id"],
            "source": row["path"],
            "sha256": row["sha256"],
            "video_sha256": video["sha256"],
            "total_frames": aligned_count,
            "training_valid_frames": eligible_count,
            "eligible_control_steps": int(valid.sum()),
            "anchors": len(starts),
        },
    }


def train(args):
    prepare_lerobot()
    from lerobot.configs import FeatureType, NormalizationMode, PolicyFeature
    from lerobot.policies.act.configuration_act import ACTConfig
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.act.processor_act import make_act_pre_post_processors
    from lerobot.processor import ImageCropResizeProcessorStep

    output = args.output.resolve()
    output.mkdir(exist_ok=False, parents=True)
    torch.manual_seed(args.seed)
    torch.set_num_threads(1)
    dataset = args.dataset.resolve()
    rows = sorted(
        map(json.loads, (dataset / "manifests/episodes.jsonl").read_text().splitlines()),
        key=lambda r: r["episode_id"],
    )
    if len(rows) < 10 or len({r["episode_id"] for r in rows}) != len(rows):
        raise ValueError("至少需要十条不同的封存示教")
    groups = {"train": [], "validation": [], "test": []}
    partition = np.random.default_rng(args.seed).permutation(len(rows))
    held = max(1, len(rows) // 10)
    indexes = {
        "train": partition[2 * held :],
        "validation": partition[:held],
        "test": partition[held : 2 * held],
    }
    split = {int(i): key for key, ids in indexes.items() for i in ids}
    print(f"读取 {len(rows)} 条轨迹，按整条轨迹划分", flush=True)
    with ThreadPoolExecutor(max_workers=5) as pool:
        for i, episode in enumerate(pool.map(lambda r: read_episode(dataset, r), rows)):
            groups[split[i]].append(episode)
            if (i + 1) % 10 == 0:
                print(f"已核对与解码 {i + 1}/{len(rows)}", flush=True)
    atomic_json(
        output / "split.json", {s: [e["info"] for e in episodes] for s, episodes in groups.items()}
    )
    train_set = groups["train"]

    def train_stats(key):
        values = torch.from_numpy(np.concatenate([e[key] for e in train_set]))
        return {"mean": values.mean(0), "std": values.std(0, unbiased=False).clamp_min(1e-5)}

    stats = {STATE: train_stats("states_for_stats"), ACTION: train_stats("actions_for_stats")}
    cfg = ACTConfig(
        device="cuda",
        push_to_hub=False,
        use_vae=False,
        dropout=0,
        dim_model=96,
        n_heads=4,
        dim_feedforward=384,
        n_encoder_layers=2,
        n_decoder_layers=1,
        chunk_size=CHUNK,
        n_action_steps=REPLAN,
        pretrained_backbone_weights=None,
        input_features={
            STATE: PolicyFeature(FeatureType.STATE, (7,)),
            IMAGE: PolicyFeature(FeatureType.VISUAL, (3, *SHAPE)),
        },
        output_features={ACTION: PolicyFeature(FeatureType.ACTION, (7,))},
    )
    cfg.normalization_mapping["VISUAL"] = NormalizationMode.IDENTITY
    pre, post = make_act_pre_post_processors(cfg, dataset_stats=stats)
    pre.steps.insert(-1, ImageCropResizeProcessorStep(resize_size=SHAPE))
    policy = ACTPolicy(cfg).cuda()
    tensors = {}
    for name, episodes in groups.items():
        arrays = {
            key: torch.from_numpy(np.concatenate([episode[key] for episode in episodes])).cuda()
            for key in ("state", "image", "action", "mask", "starts")
        }
        tensors[name] = {
            STATE: (arrays["state"] - stats[STATE]["mean"].cuda())
            / (stats[STATE]["std"].cuda() + 1e-8),
            IMAGE: arrays["image"],
            ACTION: (arrays["action"] - stats[ACTION]["mean"].cuda())
            / (stats[ACTION]["std"].cuda() + 1e-8),
            "action_is_pad": ~arrays["mask"],
            "start": arrays["starts"],
        }
    data = tensors["train"]
    anchors = torch.where((data["start"] % REPLAN <= 2) | (data["start"] % REPLAN >= REPLAN - 2))[0]
    optimizer = torch.optim.AdamW(policy.parameters(), lr=0.0003, weight_decay=0.0001)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, args.steps, eta_min=0.000015)
    modeldir = output / "pretrained_model"

    def batch(data, ids):
        return {
            k: data[k][ids].float() if k == IMAGE else data[k][ids]
            for k in (STATE, IMAGE, ACTION, "action_is_pad")
        }

    @torch.inference_mode()
    def measure(data):
        errors = torch.zeros(7, device="cuda")
        total = 0
        for ids in torch.arange(len(data[STATE]), device="cuda").split(48):
            b = batch(data, ids)
            pred = policy.predict_action_chunk(b)
            mask = ~b["action_is_pad"]
            errors += (pred - b[ACTION]).abs()[mask].sum(0)
            total += int(mask.sum())
        normalized = errors / total
        mae = (normalized * stats[ACTION]["std"].cuda()).cpu().tolist()
        return {
            "normalized_mae": float(normalized.mean()),
            "arm_joint_mae_rad": mae[:6],
            "gripper_mae_mm": 1000 * mae[-1],
            "supervised_chunk_elements": total,
        }

    initial = measure(tensors["validation"])
    best = float("inf")
    history = []
    for step in range(1, args.steps + 1):
        policy.train()
        ids = torch.cat(
            [
                torch.randint(len(data[STATE]), (16,), device="cuda"),
                anchors[torch.randint(len(anchors), (16,), device="cuda")],
            ]
        )
        b = batch(data, ids)
        loss, _ = policy(b)
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(policy.parameters(), 3.0)
        optimizer.step()
        schedule.step()
        if step % 100 == 0 or step == args.steps:
            holdout = measure(tensors["validation"])
            history.append(
                {"step": step, "train_batch_l1": float(loss.detach()), "validation": holdout}
            )
            print(
                step,
                "validation",
                holdout["normalized_mae"],
                "gripper mm",
                holdout["gripper_mae_mm"],
                flush=True,
            )
            if holdout["normalized_mae"] < best:
                best = holdout["normalized_mae"]
                best_step = step
                policy.save_pretrained(modeldir)
                pre.save_pretrained(modeldir)
                post.save_pretrained(modeldir)
            atomic_json(output / "history.json", history)
    restored = ACTPolicy.from_pretrained(modeldir).cuda().eval()
    policy = restored
    result = {
        "dataset": str(dataset),
        "split_seed": args.seed,
        "steps": args.steps,
        "best_step": best_step,
        "gpu": torch.cuda.get_device_name(),
        "parameters": sum(p.numel() for p in policy.parameters()),
        "control_hz": 30,
        "chunk": CHUNK,
        "replan": REPLAN,
        "input_image": list(SHAPE),
        "source_manifest_sha256": digest(dataset / "manifests/episodes.jsonl"),
        "splits": {k: len(v) for k, v in groups.items()},
        "before_training": initial,
        "validation": measure(tensors["validation"]),
        "test": measure(tensors["test"]),
    }
    atomic_json(output / "training_result.json", result)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--steps", type=int, default=1600)
    parser.add_argument("--seed", type=int, default=20261124)
    train(parser.parse_args())
