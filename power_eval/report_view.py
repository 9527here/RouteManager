"""独立 HTML 报告的展示层，可从已有统计与回合证据刷新外观。"""
import base64
from pathlib import Path
from string import Template
from urllib.parse import quote

from .protocol import atomic_text
from .report import LABELS, POLICIES, REASONS, esc, load_rows, pct, read_json, table

UI = Path(__file__).with_name("ui")


def _camera_section(directory, d3=False):
    figures = []
    shots = [("initial_front","前视相机"),("initial_wrist","腕部相机")]
    if d3:
        shots = [(p+"_"+k,stage+" "+camera) for p,stage in (("initial","初态"),("final","终态"))
                 for k,camera in (("chest","胸部"),("wrist","右腕"))]
    for key,label in shots:
        file = key+".png"
        if (directory / file).is_file():
            figures.append(
                f'<figure><a href="{file}" aria-label="查看{label}原图">'
                f'<img src="{file}" alt="{label}首回合图像" loading="lazy"></a>'
                f'<figcaption>{label}</figcaption></figure>'
            )
    if not figures:
        return ""
    return ('<section class="panel report-section"><div class="panel-heading">'
            '<h2>首回合取景</h2></div>'
            '<div class="report-shots">' + "".join(figures) + "</div></section>")


def _group_sections(groups):
    headers = ("分组", "成功／已评分", "成功率", "受扰样本", "自主恢复率")
    sections = []
    for field, title in (("task", "按任务"), ("language", "按指令"), ("seed", "按种子"), ("repeat", "按重复号")):
        values = [
            (LABELS.get(key, key), f'{data["successes"]}/{data["scored"]}', pct(data["success_rate"]),
             data["recovery_eligible"], pct(data["recovery_rate"]))
            for key, data in groups[field].items()
        ]
        opened = " open" if field == "task" else ""
        sections.append(
            f'<details class="report-group"{opened}><summary>{title}<i class="chevron" aria-hidden="true">'
            f'</i></summary>{table(headers, values)}</details>'
        )
    return "".join(sections)


def _episode_table(rows, d3=False):
    if not rows:
        return '<p class="empty">尚无已记录回合</p>'
    if d3:
        def metric(row,key):
            return f"{row[key]:.2f}" if key in row else "—"
        entries = []
        for row in rows:
            source = row.get("source_episode") or {}
            lamp = {True:"亮",False:"灭"}.get(row.get("lamp_final"),"—")
            phases = "、".join(e["phase"] for e in row.get("events",[]))
            entries.append((row["id"],REASONS.get(row["reason"],row["reason"]),
                            metric(row,"bilateral_turn_deg"),metric(row,"final_angle_deg"),
                            metric(row,"clearance_mm"),lamp,phases,source.get("quality","—"),source.get("training_frames","—"),row.get("error","")))
        evidence = table(("回合","结果","双指承载最大角 °","终态 °","退出净空 mm","储能灯","阶段","源质量","训练有效帧","异常"),entries).replace('<table>','<table class="evidence-table">',1)
        reviews = [(r["id"],r["source_episode"]["episode_id"]) for r in rows if r.get("source_episode")]
        links = "".join(f'<a href="reviews/{quote(ep,safe="")}.html">{esc(case)} 回放与标注</a>' for case,ep in reviews)
        return evidence+(f'<nav class="report-links" aria-label="轨迹复核">{links}</nav>' if links else "")
    colors = {"green": "绿", "red": "红"}
    phases = {"press": "按压", "release": "退出"}
    headers = ("回合", "指令", "结果", "绿／红峰值 mm", "实际阶段", "异常")
    titles = "".join(f'<th scope="col">{title}</th>' for title in headers)
    body = []
    for row in rows:
        reason = row["reason"]
        state = reason if reason in ("error", "interrupted") else ("pass" if reason == "success" else "fail")
        events = " → ".join(colors.get(e["button"], e["button"]) + phases.get(e["phase"], e["phase"])
                            for e in row.get("events", []))
        peaks = row.get("peak_travel_mm")
        peak = "／".join(f"{peaks[key]:.2f}" for key in ("green", "red")) if peaks else "—"
        body.append(
            f'<tr><td>{esc(row["id"])}</td><td>{esc(row["instruction"])}</td>'
            f'<td><span class="status" data-state="{state}">{esc(REASONS.get(reason, reason))}</span></td>'
            f'<td>{esc(peak)}</td><td>{esc(events or "—")}</td><td>{esc(row.get("error") or "—")}</td></tr>'
        )
    return (f'<div class="scroll"><table class="evidence-table"><thead><tr>{titles}</tr></thead>'
            f'<tbody>{"".join(body)}</tbody></table></div>')


def render_report_html(directory, *, manifest=None, rows=None, summary=None):
    directory = Path(directory)
    manifest = read_json(directory / "manifest.json") if manifest is None else manifest
    summary = read_json(directory / "summary.json") if summary is None else summary
    rows = load_rows(directory) if rows is None else rows
    totals = summary["totals"]
    d3 = manifest["protocol"].startswith("routemanager.d3_knob/")

    def p95(key):
        return f'{totals[key]["p95"]:.1f} ms' if totals[key] else "—"

    metrics = (
        ("已评分／计划回合", f'{totals["scored"]}/{manifest["planned"]}'),
        ("受扰后自主恢复率", pct(totals["recovery_rate"])),
        ("策略调用 P95", p95("policy_ms")),
        ("观测至首个物理步 P95", p95("observation_to_physics_ms")),
    )
    notes = [
        f'受扰样本 {totals["recovery_eligible"]} 个，人工介入 {totals["assisted_episodes"]} 个。',
        "延迟为本机闭环墙钟时间。",
    ]
    if manifest.get("privileged_reference"):
        notes.append("脚本读取目标几何和任务阶段，此批次用于检查台架与评分器。")
    residual = totals.get("max_confirmed_release_residual_mm")
    if residual is not None:
        display = "小于 0.001 mm" if 0 < residual < .001 else f"为 {residual:.3f} mm"
        notes.append(f"已确认回位的最大残差{display}。")
    template = Template((UI / "report.html").read_text(encoding="utf-8"))
    result = template.substitute(
        style=(UI / "console.css").read_text(encoding="utf-8"),
        icon="data:image/png;base64," + base64.b64encode((UI / "mark.png").read_bytes()).decode("ascii"),
        run_name=esc(directory.name),
        protocol=esc(manifest["protocol"]),
        policy=esc(POLICIES.get(manifest["policy_id"], manifest["policy_id"])),
        embodiment=esc(manifest.get("embodiment","H012 固定右臂")),
        success_rate=pct(totals["success_rate"]),
        metrics="".join(f"<div><dt>{label}</dt><dd>{esc(value)}</dd></div>" for label, value in metrics),
        notes="".join(f"<p>{esc(note)}</p>" for note in notes),
        shots=_camera_section(directory,d3),
        groups=_group_sections(summary["groups"]),
        episodes=_episode_table(rows,d3),
    )
    atomic_text(directory / "report.html", result)
