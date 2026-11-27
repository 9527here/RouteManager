"""GUI 手动记录操作前/后。按钮只排队，物理读数统一在 Kit 更新结束后获取。"""

import math
import time
from collections import deque
from datetime import datetime

import numpy as np

from power_eval.protocol import atomic_json

from .cabinet import CabinetState
from .scene import ROBOT_PRIM


class CabinetPanel:
    def __init__(self, context, output):
        import omni.timeline
        from omni import ui

        self.context, self.output = context, output
        self.stage_id = context.get_stage_id()
        self.timeline = omni.timeline.get_timeline_interface()
        self.asset = self.physics = self.base = None
        self.record = None
        self.pending = deque()
        self.latest = 0.0
        self.message = ""
        self.labels = {}
        self.window = ui.Window("动力柜状态", width=440, height=420)
        with self.window.frame, ui.VStack(spacing=3):
            self.status = ui.Label("点击 Play 后读取柜体实际状态。", height=32, word_wrap=True)
            with ui.HStack(height=30, spacing=6):
                self.before = ui.Button("记录操作前", clicked_fn=self.mark_before, enabled=False)
                self.after = ui.Button("记录操作后", clicked_fn=self.mark_after, enabled=False)
            with ui.HStack(height=24):
                for text in ("机构（mm / °）", "操作前", "当前", "操作后"):
                    ui.Label(text)
            for name in [
                *(f"Btn{i:02d}" for i in range(1, 8)),
                "Knob01",
                "Knob02",
                "Lock_Btn",
                "Lock_Handle",
                "signal",
            ]:
                with ui.HStack(height=21):
                    ui.Label(
                        "联动灯"
                        if name == "signal"
                        else name
                        + (" / °" if name.startswith("Knob") or name == "Lock_Handle" else " / mm")
                    )
                    self.labels[name] = [ui.Label("—") for _ in range(3)]

    def mark_before(self):
        self.pending.append("before")

    def mark_after(self):
        self.pending.append("after")

    def _pose(self):
        t = self.base.get_transforms()[0]
        x, y, z, w = t[3:]
        return np.array([t[0], t[1], math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])

    def tick(self):
        if self.context.get_stage_id() != self.stage_id or self.timeline.is_stopped():
            self.before.enabled = self.after.enabled = False
            self.status.text = (
                "点击 Play 后读取柜体实际状态。"
                if self.context.get_stage_id() == self.stage_id
                else "请重新打开工厂评测场景。"
            )
            if self.asset:
                for values in self.labels.values():
                    for label in values:
                        label.text = "—"
            self.asset = self.physics = self.base = self.record = None
            self.pending.clear()
            return
        if not self.pending and time.monotonic() - self.latest < 0.1:
            return
        self.latest = time.monotonic()
        try:
            if self.asset is None:
                from omni.physics import tensors

                self.physics = tensors.create_simulation_view("numpy", stage_id=self.stage_id)
                self.physics.set_subspace_roots("/")
                self.base = self.physics.create_rigid_body_view(ROBOT_PRIM + "/Geometry/base_link")
                if self.base.count != 1:
                    raise ValueError("等待 H012 底盘")
                self.asset = CabinetState(
                    self.context.get_stage(), self.physics, self.timeline.get_current_time, self._pose
                )
                self.message = "已连接 PhysX，可记录操作前状态。"
            snapshot = self.asset.snapshot()
            for k, r in snapshot["controls"].items():
                self.labels[k][1].text = f"{r['value']:.3f}"
            if snapshot.get("indicator"):
                signal = snapshot["indicator"]
                self.labels["signal"][1].text = "亮" if signal["on"] else "灭"
                self.labels["signal"][1].tooltip = "、".join(signal["outputs"])
            self.before.enabled = True
            while self.pending:
                event = self.pending.popleft()
                if event == "before":
                    self.record = self.output / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                    self.record.mkdir(parents=True, exist_ok=False)
                    atomic_json(self.record / "before.json", snapshot)
                    for k, value in self.labels.items():
                        value[0].text = value[1].text
                        value[2].text = "—"
                    self.message = "已记录操作前状态。操作完成后点「记录操作后」。"
                elif self.record:
                    atomic_json(self.record / "after.json", snapshot)
                    for value in self.labels.values():
                        value[2].text = value[1].text
                    self.message = "已保存两次读数至 manual/" + self.record.name
                    self.record = None
            self.after.enabled = self.record is not None
            self.status.text = self.message
        except (RuntimeError, ValueError) as exc:
            self.status.text = "等待物理反馈：" + str(exc)[:80]
            self.before.enabled = self.after.enabled = False
            self.pending.clear()
            self.asset = self.physics = self.base = None

    def close(self):
        self.window.destroy()
        self.asset = self.physics = self.base = None
