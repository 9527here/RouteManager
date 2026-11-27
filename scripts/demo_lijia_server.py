#!/usr/bin/env python3
"""通过已部署的礼嘉工作台查 D3、提交双按并回读本轮灯态。"""

import argparse
import json
import time
from urllib.request import ProxyHandler, Request, build_opener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:28768")
    args = parser.parse_args()
    base = args.url.rstrip("/")
    http = build_opener(ProxyHandler({}))

    def query(path, data=None):
        body = None if data is None else json.dumps(data).encode()
        req = Request(base + path, data=body, headers={"Content-Type": "application/json"})
        with http.open(req, timeout=8) as response:
            return json.load(response)

    endpoint = "/api/lijia-3dgs"
    state = query(endpoint)
    if state["window"] != "ready" or state.get("safety") != "NORMAL":
        raise SystemExit("仿真尚未就绪，请查看工作台的状态。")
    if (state.get("job") or {}).get("state") in {"running", "stopping"}:
        raise SystemExit("工位已有回合在执行，请等该回合结束。")
    d3 = query("/sim/ground_truth?object_ids=d3_01")
    print(f"D3 · {d3['frame_id']} · xyz 米、四元数 xyzw", d3["objects"][0]["pose"], flush=True)
    session = state["session"]
    job = query(endpoint + "/start", {"session": session})["job"]
    print("已提交种子 42 的 H012 双按任务", job, flush=True)
    last_phase = None
    deadline = time.monotonic() + 1200
    while time.monotonic() < deadline:
        job_state = query(endpoint).get("job") or {}
        if job_state.get("id") != job:
            raise SystemExit("工作台已切换回合。")
        if job_state["phase"] != last_phase:
            last_phase = job_state["phase"]
            print(last_phase, flush=True)
        if job_state["state"] == "passed":
            break
        if job_state["state"] in {"failed", "stopped"}:
            raise SystemExit(job_state["phase"])
        time.sleep(1)
    else:
        raise SystemExit("等待超时，可在工作台查看该回合的进度。")
    proof = f"/lijia-demo-assets/{session}/{job}/"
    for label, name in (("初态", "before"), ("第一次松手", "after_1"), ("第二次松手", "after_2")):
        snapshot = query(proof + name + ".json")
        button = next(x for x in snapshot["objects"] if x["id"] == "cab_01/btn_05")
        print(label, "亮" if button["state"]["lit"] else "灭")
    result = query(proof + "acceptance.json")
    truth = query("/sim/ground_truth?object_ids=cab_01%2Fbtn_05")
    if truth["episode_id"] != result["episode_id"] or truth["events"] != result["events"]:
        raise SystemExit("当前在线回合与刚提交的回合不同，请打开该回合的验收记录。")
    for event in truth["events"]:
        stamp = event["stamp"]
        print(event["seq"], f"{stamp['sec'] + stamp['nanosec'] / 1e9:.3f} s", event["action"],
              "亮" if event["state_after"]["lit"] else "灭")
    print("回合", truth["episode_id"], "\n验收记录", base + proof + "acceptance.json")


if __name__ == "__main__":
    main()
