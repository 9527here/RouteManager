"""为已封存的 v5 轨迹生成本地同步回放与区间标注页，审核结果独立导出。"""
import argparse
import json
import os
from pathlib import Path
from string import Template
from urllib.parse import quote

import h5py
import numpy as np

if __package__:
    from .human_episode_replay import episode_file, validate
    from .human_episode_store import committed, read_json, relative_file, atomic_text
else:
    from human_episode_replay import episode_file, validate
    from human_episode_store import committed, read_json, relative_file, atomic_text


def build(dataset, ep, output):
    path = episode_file(Path(dataset),ep).resolve(strict=True)
    checked = validate(path)
    root,row,assets = committed(path)
    output = Path(output).resolve()
    if output.suffix.lower()!=".html":
        raise ValueError("输出必须是 HTML 文件")
    output.parent.mkdir(parents=True,exist_ok=True)
    with h5py.File(path,"r") as h:
        aligned = h["aligned"]
        t = aligned["timestamp_ns"][:]
        definition = json.loads(aligned.attrs["definition_json"])
        tracks = {}
        for feature in ("observation.state","action"):
            values = aligned[feature][:]
            mask = aligned["valid/"+feature][:]
            tracks[feature] = [[round(float(v),4) if valid else None for v,valid in zip(vec,validity)]
                               for vec,validity in zip(values,mask)]
        videos = []
        for key,video in read_json(aligned,"videos_json").items():
            src = relative_file(root,video["asset"]["uri"])
            videos.append(dict(name=key.rsplit(".",1)[-1],url=quote(os.path.relpath(src,output.parent)),
                               valid=aligned["valid/"+key][:].tolist()))
        stages = []
        for raw in h["metadata"].get("events_json",[]):
            event = json.loads(raw)
            if event["type"]=="phase":
                stages.append([int(np.searchsorted(t,event["timestamp_ns"])),event["message"]])
        data = dict(episode=row["episode_id"],sha256=row["sha256"],task=h["metadata/instruction"].asstr()[()],
                    quality=checked["quality_status"],result=row["task_result"],names=definition["names"],
                    units=definition["units"],tracks=tracks,videos=videos,stages=stages,frames=len(t),
                    training=aligned["training_valid"][:].tolist())
        for asset in assets:
            if asset.get("asset_type")=="d3_physics":
                with np.load(relative_file(root,asset["uri"]),allow_pickle=False) as raw:
                    idx=np.searchsorted(raw["timestamp_ns"],t,side="right")-1
                    angles=raw["knob_deg"]
                    data["knob"]=[round(float(angles[j]),2) if j>=0 else None for j in idx]
    if not data["frames"]:
        raise ValueError("轨迹没有可回放的对齐帧")
    template=Template(Path(__file__).with_name("human_episode_review.html").read_text())
    # JSON 位于 script 数据块，转义标签起始符以保留任意中文指令和审核内容。
    html=template.substitute(data=json.dumps(data,ensure_ascii=False,allow_nan=False).replace("<","\\u003c"))
    atomic_text(output,html)
    return output


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("dataset",type=Path)
    p.add_argument("--episode")
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    print(build(a.dataset,a.episode,a.output))
