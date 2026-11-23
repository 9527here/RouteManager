"""按真正结束的回合统计；中断、作业错误和没有发生的扰动保留独立状态。"""
import html
import json
import statistics
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from .protocol import atomic_json, atomic_text

REASONS = {"success": "成功", "wrong_button": "误碰其他按钮", "non_target_contact": "接触非目标部件",
           "timeout": "超时", "invalid_action": "动作无效", "interrupted": "已中断", "error": "运行错误",
           "indicator_mismatch":"储能灯反馈异常","goal_not_held":"未完成转动及退出"}
POLICIES = {"reference":"物理参考脚本","hold":"静止负对照","wrong":"误按负对照"}
LABELS = {"canonical": "标准指令", "paraphrase": "同义改写", "attribute": "属性描述",
          "d3_storage_knob_on":"D3 储能旋钮：关转开",
          "spatial": "空间关系", "heldout": "留出表达", "press_green": "按绿钮", "press_red": "按红钮",
          "green_then_red": "先绿后红", "red_then_green": "先红后绿"}


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def load_rows(directory):
    return [read_json(p) for p in sorted((Path(directory) / "episodes").glob("*.json"))]


def stats(rows):
    scored = [r for r in rows if r["status"] == "scored"]
    eligible = [r for r in scored if r.get("disturbance_observed")]
    def latency(key):
        xs = [x for r in scored for x in r.get(key, [])]
        return ({"p50": float(np.percentile(xs, 50)), "p95": float(np.percentile(xs, 95)),
                 "samples": len(xs)} if xs else None)
    wins = sum(r["success"] for r in scored)
    residuals = [e["residual_mm"] for r in scored for e in r.get("events",[])
                 if e["phase"] == "release" and "residual_mm" in e]
    return {"scored": len(scored), "successes": wins, "success_rate": wins/len(scored) if scored else None,
            "autonomous_successes": sum(r["success"] and not r["interventions"] for r in scored),
            "recovery_eligible": len(eligible),
            "recovery_rate": sum(r["success"] and not r["interventions"] for r in eligible)/len(eligible) if eligible else None,
            "assisted_episodes": sum(bool(r["interventions"]) for r in scored),
            "policy_ms": latency("policy_ms"), "observation_to_physics_ms": latency("observation_to_physics_ms"),
            "max_confirmed_release_residual_mm":max(residuals,default=None),
            "outcomes": dict(Counter(r["reason"] for r in rows))}


def pct(value):
    return "—" if value is None else f"{100*value:.1f}%"


def esc(value):
    return html.escape(str(value), quote=True)


def table(headers, rows):
    head = "".join('<th scope="col">' + esc(x) + "</th>" for x in headers)
    body = "".join("<tr>" + "".join("<td>" + esc(x) + "</td>" for x in row) + "</tr>" for row in rows)
    return f'<div class="scroll"><table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'


def write_report(directory, manifest=None):
    directory = Path(directory)
    manifest = manifest or read_json(directory / "manifest.json")
    rows = load_rows(directory)
    aggregate = stats(rows)
    groups = {}
    for field in ("task", "language", "seed", "repeat"):
        buckets = defaultdict(list)
        for row in rows:
            buckets[row[field]].append(row)
        groups[field] = {str(k): stats(v) for k,v in buckets.items()}
    summary = {"protocol": manifest["protocol"], "planned": manifest["planned"], "recorded": len(rows),
               "complete": len(rows) == manifest["planned"] and len(rows) == aggregate["scored"],
               "totals": aggregate, "groups": groups}
    atomic_json(directory/"summary.json", summary)
    # Arena 的逐回合分析入口以 variations 和 success 配对。中断/基础设施错误仍保留在原始记录。
    records = []
    scored = sorted((r for r in rows if r["status"] == "scored"),key=lambda r:(r.get("started",""),r["id"]))
    for index,r in enumerate(scored):
        records.append(json.dumps({"job_name":directory.name,"env_id":0,"episode_in_env":index,
            "seed":r["seed"],"success":r["success"],"episode_length":r.get("steps",0),
            "language_instruction":r["instruction"],"timestamp":r.get("ended"),"episode_id":r["id"],
            "reason":r["reason"],"variations":{"task":r["task"],"language":r["language"],
            "initial_q_rad":r["initial_q_rad"],"background":manifest.get("eval_background",{}).get("mode","fixed"),
            "action_mode":manifest["action_mode"],"repeat":r["repeat"]}},ensure_ascii=False,allow_nan=False))
    atomic_text(directory/"episode_results.jsonl", "".join(line+"\n" for line in records))
    from .report_view import render_report_html
    render_report_html(directory, manifest=manifest, rows=rows, summary=summary)
    return summary


def compare(left, right, vary):
    runs = [Path(left), Path(right)]
    manifests = [read_json(p/"manifest.json") for p in runs]
    first, second = manifests
    axes = {"policy", "eval_background", "eval_initial", "language", "disturbance",
            "collection_background", "training_initial", "vr", "filter", "action_mode"}
    if vary not in axes:
        raise ValueError("未知对照变量")
    differences = []
    def equal(key):
        if first.get(key) != second.get(key):
            differences.append(key)
    for k in ("protocol","arena_revision","code_sha256","runtime","assets","horizon","control_hz","physics_hz","rgb","thresholds"):
        equal(k)
    for k in ("eval_background", "eval_initial", "disturbance", "action_mode"):
        if vary != k:
            equal(k)
    training_axes = {"collection_background", "training_initial", "vr", "filter", "action_mode"}
    if vary in training_axes:
        if any(m["policy"] not in ("http","lerobot") for m in manifests):
            differences.append("训练消融需要已登记的模型策略")
        equal("model_device")
        required = ("base_model","effective_samples","training_steps","compute_budget","source_pool","dataset",
                    "collection_background","training_initial","vr","filter","action_mode")
        a, b = first["training"], second["training"]
        if not all(k in a and k in b and a[k] is not None and b[k] is not None
                   and a[k] != "" and b[k] != "" for k in required):
            differences.append("缺少同模型、有效样本、计算预算或数据来源记录")
        for k in required:
            if k not in ("dataset", vary) and a.get(k) != b.get(k):
                differences.append("training."+k)
        if a.get(vary) == b.get(vary):
            differences.append("两组训练的所选变量相同")
    elif vary != "policy":
        equal("policy")
        equal("policy_id")
        equal("model_device")
        equal("training")
    elif first["policy_id"] == second["policy_id"]:
        differences.append("两组策略版本相同，请选择实际变化的实验变量")
    def indexed(directory):
        out = {}
        for row in load_rows(directory):
            key = (row["task"], row["seed"], row["repeat"], "" if vary == "language" else row["language"])
            if key in out or row["status"] != "scored":
                raise ValueError("对照需要每个配对键恰好一条已评分记录")
            out[key] = row
        return out
    a,b = map(indexed, runs)
    if not a or a.keys() != b.keys() or any(len(a) != m["planned"] for m in manifests):
        differences.append("测试任务、种子、重复号或已完成回合不匹配")
    if vary in {"eval_background","eval_initial","disturbance"} and first[vary] == second[vary]:
        differences.append("两组所选变量相同")
    if vary == "language" and set(a) == set(b) and any(a[k]["language"] == b[k]["language"] for k in a):
        differences.append("配对指令组相同")
    if vary != "eval_initial":
        for k in a.keys() & b.keys():
            if np.max(np.abs(np.array(a[k]["initial_q_rad"]) - b[k]["initial_q_rad"])) > .002:
                differences.append("配对回合的实测初态差超过 0.002 rad")
                break
    if differences:
        raise ValueError("无法归因于单一变量：" + "、".join(differences))
    pairs = [{"key": list(k), "left": a[k]["success"], "right": b[k]["success"]} for k in sorted(a)]
    return {"vary": vary, "left": stats(list(a.values())), "right": stats(list(b.values())), "pairs": pairs,
            "success_delta_pp": 100 * statistics.mean(int(row["right"]) - int(row["left"]) for row in pairs)}
