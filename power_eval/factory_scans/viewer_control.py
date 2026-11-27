"""网页和终端共用专用 Isaac 场景查看器，指令只接受清单内的厂房与视角。"""

import argparse
import fcntl
import json
import uuid

from power_eval.gui_demo import alive, launch, read
from power_eval.protocol import ROOT, atomic_json

from .designs import DESIGNS, LABELS, LAYOUTS
from .sources import OUTPUT

MODES = {"editable": "world.usda", "reference": "reference.usda"}
VIEWS = ("overview", "aisle", "cabinets")


def check(site, mode, view):
    if (
        site not in LABELS
        or mode not in MODES
        or view not in VIEWS
        or (mode == "reference" and (view == "cabinets" or site in DESIGNS))
    ):
        raise ValueError("无效的厂房、版本或视角")
    base = LAYOUTS if mode == "editable" else OUTPUT
    file = base / site / MODES[mode]
    if not file.is_file():
        raise ValueError("场景尚未生成")
    return file.resolve()


def open_view(site, mode="editable", view="overview"):
    check(site, mode, view)
    folder = (LAYOUTS / "viewer").resolve()
    folder.mkdir(exist_ok=True, parents=True)
    with (folder / ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        req = {"id": uuid.uuid4().hex, "site": site, "mode": mode, "view": view}
        session = read(folder / "worker.json")
        atomic_json(folder / "request.json", req)
        if not alive(session):
            atomic_json(
                folder / "state.json", {"request": req["id"], "status": "opening", "site": site}
            )
            session = launch(
                [str(ROOT / "scripts/run_factory_scans.sh"), "viewer"],
                folder,
                "isaac.log",
                graphical=True,
            )
            atomic_json(folder / "worker.json", session)
        return {"request": req["id"], "status": "opening"}


def status():
    folder = LAYOUTS / "viewer"
    if not alive(read(folder / "worker.json")):
        return {"status": "closed"}
    return read(folder / "state.json") or {"status": "opening"}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("site", choices=LABELS)
    p.add_argument("mode", nargs="?", default="editable", choices=MODES)
    p.add_argument("view", nargs="?", default="overview", choices=VIEWS)
    a = p.parse_args()
    print(json.dumps(open_view(a.site, a.mode, a.view), ensure_ascii=False))
