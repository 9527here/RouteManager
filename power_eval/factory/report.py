"""工厂评测报告可离线打开。状态行以本次实测文件为准。"""

import json
import os
from html import escape
from pathlib import Path
from urllib.parse import quote

from power_eval.protocol import atomic_text


def outcome_text(result):
    if result.get("operation", {}).get("expected_negative"):
        return "未触发按压（符合静止对照预期）"
    return "通过" if result["success"] else "未通过"


def scene_sources(folder, meta, result):
    """旧回合的 USD 和栅格按当时的版本定位，可从磁盘或本机工作台打开。"""
    key = result.get("scene_sha256")
    for name in ("archived_fourteen_cabinets", "archived_before_process_bay", "archived_before_roller", "archived_signs_v1"):
        version = meta.get(name, {})
        if version and key in (version["scene_sha256"],version["geometry_sha256"]):
            source = folder.parent / Path(version["directory"]).name
            return source, "power_cabinet.usda" if key==version["scene_sha256"] else "factory.usda"
    return folder, meta["scene"] if key==meta["scene_sha256"] else meta.get("geometry_layer","factory.usda")


def write_report(folder: Path, out: Path, result: dict):
    meta = json.loads((folder / "scene.json").read_text())
    name = meta["goals"][result["goal"]]["name"]

    def rel(p):
        return escape(quote(os.path.relpath(p, out), safe="/"))

    def photo(file, caption):
        if not (out / file).is_file():
            return ""
        return f'<figure><a href="{file}"><img src="{file}" alt="{escape(caption)}"></a><figcaption>{escape(caption)}</figcaption></figure>'

    def number(value, n=2):
        return f"{value:.{n}f}" if value is not None else "—"

    before = result.get("before", {}).get("controls", {})
    after = result.get("after", {}).get("controls", {})
    press_file = out / "pressed.json"
    pressed = json.loads(press_file.read_text())["controls"] if press_file.is_file() else {}
    rows = []

    def value(data, key):
        if key not in data:
            return "—"
        r = data[key]
        return f"{number(r['value'], 3)} {r['unit']} · {escape(r['state'])}"

    for key in sorted(before):
        rows.append(
            f'<tr><th scope="row">{escape(key)}</th><td>{value(before, key)}</td>'
            f"<td>{value(pressed, key)}</td><td>{value(after, key)}</td></tr>"
        )
    nav = result.get("navigation", {})
    action = result.get("operation", {})
    images = (
        photo("before.png", "操作前")
        + photo("contact.png", "按住按钮时")
        + photo("after.png", "松手退出后")
    )
    lamp_section = ""
    if action.get("cycles"):

        def lamp_label(state):
            return "亮" if state["on"] else "灭"

        cycles = action["cycles"]
        start_lamp = result["before"]["indicator"]
        names = "、".join(start_lamp["outputs"])
        images = photo("before.png", "初始 · " + lamp_label(start_lamp))
        rows_lamp = []
        for item in cycles:
            index = item["cycle"]
            retained = item["lamp_after_release"]
            images += photo(
                "after_first.png" if index == 1 else "after.png",
                f"第 {index} 次松手 · " + lamp_label(retained),
            )
            rows_lamp.append(
                f"<tr><th>第 {index} 次</th><td>{number(item['loaded_travel_mm'])} mm</td>"
                f"<td>{number(item['residual_mm'], 3)} mm</td><td>{lamp_label(retained)}</td></tr>"
            )
        title = "Btn05 按钮灯" if names == "Btn05" else f"Btn05 按压与 {escape(names)} 灯态"
        lamp_section = (
            f"<h2>{title}</h2><p>按钮回弹后保持灯态。"
            f'实测共翻转 {len(action["indicator_events"])} 次。</p><div class="scroll"><table>'
            "<tr><th>按键</th><th>带接触最大行程</th><th>释放残余</th><th>松手后灯态</th></tr>"
            + "".join(rows_lamp)
            + "</table></div>"
        )
    arrival = nav.get("position_error_m")
    source_folder, scene_file = scene_sources(folder,meta,result)
    scene_links = " · ".join(
        f'<a href="{rel(source_folder / file)}">{text}</a>'
        for file, text in (
            (
                scene_file,
                "本回合场景",
            ),
            ("ros_map.zip", "下载 ROS 栅格地图"),
            ("scene.json", "目标坐标和资产版本"),
        )
    )
    raw = " · ".join(
        f'<a href="{file}">{text}</a>'
        for file, text in (
            ("before.json", "操作前"),
            ("pressed.json", "达到有效行程时"),
            ("after_first.json", "首按松手"),
            ("pressed_second.json", "第二次按住"),
            ("after.json", "操作后"),
            ("press_trace.json", "按压过程"),
            ("navigation_trace.json", "行驶轨迹"),
            ("result.json", "全部结果"),
        )
        if (out / file).exists()
    )
    reason = escape(result.get("error", action.get("reason", "")))
    timing = ""
    if action:
        timing = (
            f"<p>有指垫接触时的按钮最大行程 <b>{number(action.get('loaded_travel_mm'))} mm</b>，"
            f"松手后残余行程 <b>{number(action.get('residual_mm'), 3)} mm</b>，"
            f"指尖退出净空 <b>{number(action.get('retreat_mm'))} mm</b>。</p>"
        )
    css = """
    *{box-sizing:border-box}body{margin:0;color:#252b2d;background:linear-gradient(110deg,#f5f3ed,#fcfcf8);font:16px/1.65 system-ui,"Noto Sans CJK SC",sans-serif}
    main{max-width:1160px;margin:0 auto;padding:32px clamp(16px,4vw,54px) 55px}h1{font-size:clamp(27px,4vw,40px);line-height:1.2;margin:.4em 0}h2{font-size:21px;margin:28px 0 8px}
    a{color:#775136;text-underline-offset:3px}p{margin:6px 0 12px}figure{margin:0;min-width:0}figure img{width:100%;display:block;border:1px solid #d1d0c9;border-radius:5px}
    figcaption,small{color:#51595b;font-size:14px}.gallery{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,230px),1fr));gap:15px;margin:14px 0}.scroll{overflow:auto}table{width:100%;border-collapse:collapse}
    td,th{text-align:left;padding:7px 12px;border-top:1px solid #d3d3ca;white-space:nowrap;font-size:14px}th{font-weight:600}h1+p{color:#535c5e}
    """
    html = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>动力柜工厂导航评测</title><style>{css}</style><main><h1>动力柜工厂导航评测</h1>
<p>H012 R4 · {escape(meta["goals"][result["start"]]["name"])} → {escape(name)} · {"参考操作" if result["policy"] == "reference" else "静止对照"}</p>
<p><strong>{"通过" if result["success"] else "未通过"}</strong>　{reason}</p><p>{scene_links}</p>
<div class="gallery">{photo("overview.png", "厂房总览")}{photo("aisle.png", "收货区和配电检修通道")}</div>
<div class="gallery">{photo("process_bay.png", "柜列与后方管廊")}{photo("switchgear_aisle.png", "柜间通道与 H012 操作位")}</div>
<h2>导航与驻车</h2><p>实走 <b>{number(nav.get("trace_length_m"))} m</b>，到位误差 <b>{number(arrival * 1000 if arrival is not None else None, 1)} mm</b>，朝向误差 <b>{number(nav.get("heading_error_deg"))}°</b>。</p>
{photo("route.png", "ROS 地图上的规划路径与实测底盘轨迹")}
{lamp_section}<h2>柜体状态</h2>{timing}<div class="gallery">{images}</div>
<div class="scroll"><table><thead><tr><th>机构</th><th>操作前</th><th>有效按压时</th><th>操作后</th></tr></thead>
<tbody>{"".join(rows)}</tbody></table></div><p><small>线性行程向内为负，旋钮按本柜关节轴向记录。顶部 Btn01–03 的位移表示机构位置；灯光材质反馈见原始读数。</small></p>
<p>{raw}</p></main></html>"""
    atomic_text(out / "report.html", html)


def write_index(folder):
    meta = json.loads((folder / "scene.json").read_text())
    items = []
    preview = ""
    for file in sorted(
        (folder / "runs").glob("*/report.html"), key=lambda f: f.stat().st_mtime_ns, reverse=True
    ):
        run = file.parent
        result = json.loads((run / "result.json").read_text())
        src = quote(run.name, safe="")
        entry = f"runs/{src}/report.html"
        title = f"{meta['goals'][result['start']]['name']} → {meta['goals'][result['goal']]['name']}"
        outcome = outcome_text(result)
        policy = (
            "静止负对照"
            if result["policy"] == "hold"
            else ("双次按压灯态" if result.get("operation", {}).get("cycles") else "单次按压")
        )
        previous = " · 历史布局" if meta.get("process_bay") and result.get("scene_sha256") != meta["scene_sha256"] else ""
        items.append(f'<li><a href="{entry}">{escape(title)}</a>　{policy} · {outcome}{previous}</li>')
        if not preview and result.get("scene_sha256") == meta["scene_sha256"]:
            image = "process_bay.png" if (run / "process_bay.png").is_file() else "overview.png"
            if (run / image).is_file():
                preview = f'<img src="runs/{src}/{image}" alt="当前厂房与配电工位">'
    if not items:
        items.append("<li>尚无已完成的回合。</li>")
    mapping = meta.get("indicator", {})
    signal_note = (
        (
            "按一次 Btn05 点亮按钮自身的绿灯，松手保持，再按一次熄灭。"
            if mapping.get("outputs") == ["Btn05"]
            else "按一次 Btn05 点亮 " + "、".join(mapping.get("outputs", [])) + "，再按一次熄灭。"
        )
        if mapping
        else ""
    )
    feedback = ""
    check = folder / "manual_feedback_check.json"
    if check.is_file() and not meta.get("process_bay"):
        m = json.loads(check.read_text())
        feedback = (
            f"<p>状态面板独立核对：给 Knob01 下达 {m['target_deg']:g}°，"
            f"实测从 {m['before_deg']:.2f}° 到 {m['after_deg']:.2f}°。"
            '<a href="manual_feedback_check.json">读取核对记录</a></p>'
        )
    geometry_links = ""
    if meta.get("d3_sha256"):
        geometry_links='<p>工位保留原动力柜和暂存的 GGD-D3。<a href="/factory/">查看各处工厂的可编辑重建与原始 3DGS 对照</a></p>'
    elif meta.get("process_bay"):
        geometry_links = '<p>柜列按嘉利合 B 区原来的摆位排列。两排柜之间有检修通道，H012 从对排开口进入，柜后为管廊、泵和空压机。<a href="scene.json">柜位记录与模型来源</a></p>'
        if (folder/"process_validation/robot_head.jpg").is_file():
            geometry_links += '<p><a href="process_validation/robot_head.jpg">H012 头部相机画面</a> · <a href="process_validation/layout.json">通道净宽与接地实测</a></p>'
        if not preview and (folder/"process_validation/gui_gallery.jpg").is_file():
            preview = '<img src="process_validation/gui_gallery.jpg" alt="Isaac Sim 窗口中的柜列和管廊">'
    elif (folder/"conveyor_validation/side.jpg").is_file():
        geometry_links = '<p><a href="conveyor_validation/side.jpg">输送线支承与接缝实景</a> · <a href="conveyor_validation/geometry.json">输送线几何实测</a> · <a href="signs_validation/Receiving_aisle.jpg">收货月台标牌</a></p>'
    coords = "".join(
        f"<tr><th>{escape(g['name'])}</th><td>{g['xy_yaw_deg'][0]:.3f}</td>"
        f"<td>{g['xy_yaw_deg'][1]:.3f}</td><td>{g['xy_yaw_deg'][2]:g}°</td></tr>"
        for g in meta["goals"].values()
    )
    atomic_text(
        folder / "index.html",
        f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>工厂导航 · 动力柜</title><style>body{{margin:0;background:linear-gradient(115deg,#f4f1e9,#fcfbf8);color:#262c2d;font:16px/1.65 system-ui,sans-serif}}main{{max-width:1050px;margin:auto;padding:28px 22px}}h1{{font-size:34px}}h2{{font-size:21px}}a{{color:#775136}}img{{max-width:100%;height:auto;border-radius:5px}}table{{border-collapse:collapse}}td,th{{padding:5px 15px;border-bottom:1px solid #d4d3cc;text-align:left}}li{{margin:6px 0}}code{{overflow-wrap:anywhere}}</style>
<main><h1>工厂导航与动力柜操作</h1><p>36 × 24 米装配车间。H012 从收货区出发，绕开输送线，在动力柜前驻车。{signal_note}</p>
<p><a href="/factory/demo">打开 Isaac 现场演示</a> · <a href="ros_map.zip">下载 ROS 栅格地图（YAML + PGM）</a> · <a href="{quote(meta["scene"])}">场景入口 USD</a> · <a href="map_overview.png">地图预览</a> · <a href="scene.json">场景清单</a></p>
{geometry_links}{preview}<h2>评测记录</h2><ul>{"".join(items)}</ul><h2>导航目标</h2>
<table><tr><th>点位</th><th>X / m</th><th>Y / m</th><th>朝向</th></tr>{coords}</table>
<p>在 RouteManager 根目录运行 <code>./scripts/run_factory_eval.sh run</code> 开始新回合，添加 <code>--gui</code> 可观看仿真。</p>
<h2>手动检查资产状态</h2><p>运行 <code>./scripts/run_factory_eval.sh view</code>，点击 Isaac Sim 的 Play。
场景入口引用本机模型和纹理，启动器会从项目内原位打开。
在「动力柜状态」窗口依次点「记录操作前」、操作柜体、「记录操作后」，两份实测 JSON 保存在本机场景目录的 <code>manual/</code> 下。</p>{feedback}
<p>地图分辨率为 0.05 m/格，原点为 (−6, −12) m。黑色为占用、白色为自由。静态地图采用设备碰撞体投影，导航时另计机器人运输包络。</p></main></html>""",
    )
