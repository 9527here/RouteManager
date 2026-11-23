#!/usr/bin/env python3
"""检查人形采集结果，并报告迁移到 GenieSim 数据格式所缺的信息。

本工具只读取文件，不转换数据，也不宣称与 GenieSim 消费端兼容。
"""

import argparse
import json
import math
from pathlib import Path


def _read_json(path):
    with path.open(encoding="utf-8") as stream:
        return json.load(stream)


def _valid_time(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def inspect_episode(directory):
    root = Path(directory).resolve()
    if root.is_file():
        if __package__:
            from .human_episode_replay import LEGACY_H5, legacy_rows, validate, version
        else:
            from human_episode_replay import LEGACY_H5, legacy_rows, validate, version
        try:
            if version(root)==LEGACY_H5:
                import h5py
                with h5py.File(root,'r') as h5:
                    return dict(inspection=LEGACY_H5,sample_count=sum(1 for _ in legacy_rows(root)),
                        metadata=json.loads(h5['metadata_json'].asstr()[()]),
                        task_result=json.loads(h5['result_json'].asstr()[()]),training_ready=False,errors=[],warnings=[])
            return validate(root)
        except (ValueError,KeyError,OSError,TypeError) as error:
            return dict(episode=str(root),errors=[str(error)],warnings=[])
    errors = []
    warnings = []
    samples = []
    metadata = {}
    result = {}
    for name in ("metadata.json", "result.json"):
        try:
            data = _read_json(root / name)
            if not isinstance(data, dict):
                raise ValueError("顶层必须是对象")
            if name == "metadata.json":
                metadata = data
            else:
                result = data
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            errors.append(f"{name}: {exc}")

    try:
        with (root / "samples.jsonl").open(encoding="utf-8") as stream:
            for line_number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    row = json.loads(line)
                    if not isinstance(row, dict):
                        raise ValueError("样本必须是对象")
                    samples.append(row)
                except (ValueError, json.JSONDecodeError) as exc:
                    errors.append(f"samples.jsonl:{line_number}: {exc}")
    except OSError as exc:
        errors.append(f"samples.jsonl: {exc}")

    if not samples:
        errors.append("没有可读取的样本")
    if metadata.get("schema_version") != "human_episode_v1":
        errors.append("metadata.json 的 schema_version 不是 human_episode_v1")
    if result.get("schema_version") != "human_episode_v1":
        errors.append("result.json 的 schema_version 不是 human_episode_v1")
    if result.get("recording_status") != "completed":
        errors.append("采集结果未标记为完成")
    if result.get("sample_count") != len(samples):
        errors.append("result.json 的样本数与实际记录不一致")
    if result.get("action_success") is not True:
        warnings.append("动作未被标记为成功；采集完成不代表任务成功")
    times = []
    image_counts = {}
    image_lag = []
    missing_targets = {"position_target": 0, "velocity_target": 0}
    joint_names = None
    for index, row in enumerate(samples):
        if row.get("sample_index") != index:
            errors.append(f"样本 {index}: sample_index 不连续")
        sim_time = row.get("sim_time")
        if not _valid_time(sim_time):
            errors.append(f"样本 {index}: sim_time 缺失或不是有限数")
        else:
            times.append(float(sim_time))
        names = row.get("joint_names")
        if not isinstance(names, list) or not names or not all(isinstance(x, str) for x in names):
            errors.append(f"样本 {index}: joint_names 缺失或无效")
            names = []
        elif len(set(names)) != len(names):
            errors.append(f"样本 {index}: joint_names 包含重复名称")
        elif joint_names is None:
            joint_names = names
        elif names != joint_names:
            errors.append(f"样本 {index}: 关节名称或顺序发生变化")
        for field in ("joint_position", "joint_velocity"):
            values = row.get(field)
            if not isinstance(values, list) or len(values) != len(names) or not all(_valid_time(v) for v in values):
                errors.append(f"样本 {index}: {field} 无效或与关节数量不符")
        for field in missing_targets:
            values = row.get(field)
            if values is None:
                missing_targets[field] += 1
            elif (not isinstance(values, list) or len(values) != len(names)
                  or not all(_valid_time(v) for v in values)):
                errors.append(f"样本 {index}: {field} 无效或与关节数量不符")
        images = row.get("images", [])
        if not isinstance(images, list):
            errors.append(f"样本 {index}: images 必须是列表")
            continue
        for img in images:
            if not isinstance(img, dict):
                errors.append(f"样本 {index}: 图像记录不是对象")
                continue
            camera = img.get("camera_path")
            path = img.get("path")
            if not isinstance(camera, str) or not isinstance(path, str):
                errors.append(f"样本 {index}: 图像相机或路径缺失")
                continue
            image_file = (root / path).resolve()
            if not image_file.is_relative_to(root) or not image_file.is_file():
                errors.append(f"样本 {index}: 图像路径无效或文件不存在: {path}")
            image_counts[camera] = image_counts.get(camera, 0) + 1
            read_time = img.get("read_sim_time")
            if _valid_time(read_time) and _valid_time(sim_time):
                image_lag.append(abs(float(read_time) - float(sim_time)))
            else:
                warnings.append(f"样本 {index}: 图像读取时刻缺失")
    if any(b <= a for a, b in zip(times, times[1:])):
        errors.append("sim_time 非严格递增")
    if not image_counts:
        warnings.append("没有记录图像")
    else:
        warnings.append("图像读取时间差不代表相机曝光与关节状态已同步")
    if result.get("image_count") != sum(image_counts.values()):
        errors.append("result.json 的图像数与实际记录不一致")
    for field, count in missing_targets.items():
        if count:
            warnings.append(f"{field} 缺失 {count}/{len(samples)} 帧，不能作为已知动作补零")

    return {
        "episode": str(root),
        "inspection": "human_episode_v1 只读完整性检查",
        "official_geniesim_compatible": False,
        "sample_count": len(samples),
        "joint_count": len(joint_names or []),
        "sim_time_start": times[0] if times else None,
        "sim_time_end": times[-1] if times else None,
        "image_counts": image_counts,
        "max_image_read_sim_time_offset_s": max(image_lag) if image_lag else None,
        "missing_target_counts": missing_targets,
        "task_result": result,
        "metadata": metadata,
        "errors": errors,
        "warnings": warnings,
        "compatibility_gaps": [
            "GenieSim 转换器的机器人型号、关节排序及夹爪映射需要针对本机器人实现并核验",
            "需要独立验证相机曝光时间与机器人状态/动作的时间对齐；读取时刻不能代表曝光时刻",
            "需要定义并验证绝对时间基准、末端位姿、相机内外参及目标动作的来源和语义",
            "应使用实际 GenieSim 消费端验证字段、单位和数据布局，当前没有进行官方格式转换",
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", help="已提交的 HDF5 或历史 human_episode_v1 目录")
    args = parser.parse_args()
    report = inspect_episode(args.episode)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 1 if report["errors"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
