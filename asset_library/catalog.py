"""只读连接既有模型，网页索引不搬动或修改原件。"""
import ast
import hashlib
import json
import os
import re
import time
import unicodedata
from collections import Counter, defaultdict
from pathlib import Path
from .simready_index import LICENSE_URL, ONLINE_SOURCE, records
from .thumbnail_cache import STYLE, current_thumbnail

ROOT = Path(__file__).resolve().parents[1]
LIBRARY = Path(os.environ.get("ROUTE_MANAGER_ASSET_ROOT", ROOT / "third_party/vla_assets"))
STATE = Path(os.environ.get("ROUTE_MANAGER_ASSET_WEB_CACHE", ROOT / ".asset_library"))
D3_PACKAGE = Path(os.environ.get("ROUTEMANAGER_D3_PACKAGE", Path.home() / "data/第20版_20261120_D3清晰铭牌资产/GGD_D3_1201"))
FORMATS = {".usd", ".usda", ".usdc", ".usdz", ".glb", ".obj", ".stl"}
SIMREADY_INTAKE = Path("L2_仿真运行/第三方资产/NVIDIA_SimReady")
SIMPEOPLE_ROOT = Path(os.environ.get("ROUTE_MANAGER_SIMPEOPLE_ROOT", os.environ.get("SIMPEOPLE_ROOT", Path.home() / "simpeople")))
SIMPEOPLE_LIBRARY = Path("L2_仿真运行/人物/SimPeople")
CATEGORIES = ["机器人", "人物与角色", "电柜与设备", "按钮与开关", "旋钮与压板", "阀门与管件", "工厂与场景", "工具与用品", "容器与包装", "家具与设施", "食品与日用品", "其他资产"]
TRANSLATIONS = {
    "egg": "鸡蛋", "apple": "苹果", "banana": "香蕉", "bottle": "瓶子", "cup": "杯子",
    "bowl": "碗", "plate": "盘子", "mug": "马克杯", "carton": "纸盒", "box": "箱子",
    "can": "罐子", "cabinet": "柜体", "shelf": "货架", "table": "桌子", "chair": "椅子",
    "desk": "桌子", "pallet": "托盘", "hammer": "锤子", "screwdriver": "螺丝刀",
    "wrench": "扳手", "scissors": "剪刀", "pliers": "钳子", "drill": "电钻",
    "keyboard": "键盘", "mouse": "鼠标", "book": "书本", "pen": "笔", "tape": "胶带",
    "toolbox": "工具箱", "toy": "玩具", "ball": "球", "bread": "面包", "orange": "橙子",
    "pear": "梨", "lemon": "柠檬", "peach": "桃子", "tomato": "番茄", "cucumber": "黄瓜",
    "pot": "锅具", "pan": "平底锅", "fork": "叉子", "spoon": "勺子", "knife": "刀具",
    "towel": "毛巾", "cloth": "布料", "glove": "手套", "shoe": "鞋子", "hat": "帽子",
    "remote": "遥控器", "basket": "篮子", "bin": "收纳箱", "tray": "托盘", "rack": "架子",
    "backpack": "背包", "bag": "袋子", "sponge": "海绵", "brush": "刷子", "cube": "方块",
    "charger": "充电器", "plug": "插头", "switch": "开关", "button": "按钮",
    "oscilloscope": "示波器", "electricpanel": "电控面板", "firealarm": "消防报警器",
    "poweroutlet": "电源插座", "valve": "阀门", "pipe": "管道", "gripper": "夹爪",
    "conveyor": "输送机", "forklift": "叉车", "palletjack": "托盘搬运车", "workbench": "工作台",
    "ladder": "梯子", "barrier": "护栏", "multimeter": "万用表", "compressor": "空压机",
    "pressure": "压力", "actuator": "执行器", "fuse": "熔断器", "warehouse": "仓库",
    "faucet": "水龙头", "wash": "清洗", "trolley": "推车", "crates": "周转箱",
}


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def text(value):
    if isinstance(value, (list, tuple)):
        return " ".join(map(text, value))
    return str(value or "")


def normalize(value):
    return unicodedata.normalize("NFKC", text(value)).casefold().strip()


def classify(name):
    name = normalize(name)
    groups = [
        ("机器人", r"robot|humanoid|rm65|agibot|g[12]_|人形|机械臂|夹爪|gripper"),
        ("电柜与设备", r"cabinet|electricpanel|oscilloscope|cab_01|d3|电柜|动力柜|电控|示波器"),
        ("按钮与开关", r"button|switch|按钮|开关|急停"),
        ("旋钮与压板", r"selector|knob|plate_oper|旋钮|压板"),
        ("阀门与管件", r"valve|pipe|阀门|管道|管件"),
        ("工厂与场景", r"conveyor|forklift|palletjack|liftTable|warehouse|输送|叉车|搬运车|仓库"),
        ("工具与用品", r"tool|hammer|wrench|drill|screwdriver|pliers|scissors|keyboard|mouse|工具|螺丝|扳手|钳"),
        ("容器与包装", r"box|carton|bin|basket|bottle|tray|pallet|container|箱|瓶|托盘|包装|罐"),
        ("家具与设施", r"table|desk|chair|shelf|rack|furniture|lamp|faucet|家具|桌|椅|货架|灯"),
        ("食品与日用品", r"food|fruit|egg|apple|banana|bread|cup|bowl|plate|pot|pan|fork|spoon|knife|toy|cloth|shoe|towel|日用|食品|杯|碗|盘"),
    ]
    return next((cat for cat, pattern in groups if re.search(pattern, name)), "其他资产")


def chinese_name(name, description=""):
    words = set(re.findall(r"[a-z]+", normalize(name + " " + description)))
    matches = [v for k, v in TRANSLATIONS.items() if k in words or k in normalize(name)]
    return " / ".join(dict.fromkeys(matches[:2])) or name.replace("_", " ")


def version_key(path):
    st = path.stat()
    return hashlib.sha256(f"{path.resolve()}:{st.st_mtime_ns}:{st.st_size}".encode()).hexdigest()[:20]


def local_asset_id(path):
    return hashlib.sha256(str(path.resolve()).encode()).hexdigest()[:20]


class Catalog:
    def __init__(self, library=LIBRARY):
        self.library = Path(library)
        self.assets = {}
        self.aliases = {}
        self.warnings = []
        self.updated_at = None

    def add(self, path, *, name=None, source="本地资产库", category=None, layer="L2", description="", priority=100,
            dimensions=None, license_name=None, preview_source=None, preview_root_prim=None, preview_mesh_budget=None,
            evidence=None, tags=None,
            source_url=None, source_revision=None, license_url=None, publisher=None, source_asset=None):
        path = Path(path)
        if not path.is_file() or path.suffix.lower() not in FORMATS:
            return
        path = path.resolve()
        ident = local_asset_id(path)
        if ident in self.assets:
            return self.assets[ident]
        name = name or chinese_name(path.stem, description)
        row = dict(id=ident, name=name, filename=path.name, source=source, category=category or classify(name + " " + description + " " + path.stem),
                   layer=layer, format=path.suffix[1:].upper(), path=str(path), bytes=path.stat().st_size,
                   version=version_key(path), description=description, dimensions_m=dimensions, license=license_name or "待登记",
                   priority=priority, tags=tags or [], evidence=evidence or "尚未关联验收记录",
                   importable=path.suffix.lower() in FORMATS, preview_source=str(Path(preview_source).resolve()) if preview_source else str(path),
                   preview_root_prim=preview_root_prim, preview_mesh_budget=preview_mesh_budget,
                   source_url=source_url, source_revision=source_revision,
                   license_url=license_url, publisher=publisher, source_asset=source_asset, availability="local")
        row["search_text"] = normalize(" ".join([name, path.stem, source, row["category"], description, " ".join(tags or [])]))
        self.assets[ident] = row
        return row

    def refresh(self, include_unprepared=False):
        self.assets = {}
        self.aliases = {}
        self.warnings = []
        r = self.library
        if not r.is_dir():
            self.warnings.append("资产库未挂载，请检查 ROUTE_MANAGER_ASSET_ROOT。")
        h012 = r / "L2_仿真运行/机器人/H012_RM65/当前版本"
        for filename, name, priority in [("humanoid_robot.usd", "H012 RM65 双臂轮式机器人", 0), ("rm65_right_arm_gripper.usd", "RM65 单右臂与 CTAG2F120 夹爪", 3)]:
            release = h012.resolve().name.rsplit("_", 1)[-1]
            tags = ["六轴", "机器人"]
            if re.fullmatch(r"R\d+", release):
                tags.append(release)
            row = self.add(h012 / filename, name=name, source="H012 机器人", category="机器人", priority=priority,
                     description="RM65 六轴机械臂 · CTAG2F120 · Gemini 305g 相机", tags=tags,
                     preview_root_prim="/World/H012Mobile" if filename == "humanoid_robot.usd" else "/rm65_right_arm_gripper",
                     evidence="随包提供 validation_summary.json，验收范围以随包记录为准")
            # 已收藏的 305g 工作台 URL 继续指向当前模型；旧 D435 型号保留独立身份。
            if row:
                for previous in h012.parent.glob("H012_Full_Right_Gemini305g_*_R*/" + filename):
                    previous_id = local_asset_id(previous)
                    if previous_id != row["id"]:
                        self.aliases[previous_id] = row["id"]
        cabinet = r / "L1_制作资产/载体设备/动力柜/PowerDistributingCabinet_physics.usdc"
        self.add(cabinet, name="原动力柜 · 可操作机构", category="电柜与设备", source="电力操作资产", layer="L1", priority=1,
                 description="带按钮、旋钮与柜门的动力柜，保留原生 USD 机构")
        self.add_d3_packages(D3_PACKAGE)
        for folder in sorted((r / "L1_制作资产/操作资产").glob("valve_*")):
            if folder.is_dir():
                for file in folder.glob("*.usd*"):
                    self.add(file, name="工业阀门 " + folder.name.removeprefix("valve_"), source="电力操作资产", category="阀门与管件", layer="L1", priority=5)
        for row in read_json(ROOT / "assets/l3_operable/catalog.json", []):
            kind = row["kind"]
            label = {"button": "按钮", "selector": "选择旋钮", "plate": "螺丝压板"}.get(kind, kind)
            dims = row.get("reference_dimensions")
            self.add(ROOT / "assets/l3_operable" / row["usd"], name=f"{label} · {row['id']}", source="电气操作机构",
                     category="按钮与开关" if kind == "button" else "旋钮与压板", priority=10,
                     description=f"{len(row.get('joints', []))} 个声明关节 · 参考尺寸，未标定到真机", dimensions=dims,
                     evidence="机构循环验证通过；机器人接触未验证" if row.get("fixture_validation", {}).get("passed") else "未关联验收记录")
        for row in read_json(ROOT / "assets/USD001/catalog.json", {}).get("assets", []):
            # 网页按源包编号下架指定外观，原图集仍按完整清单加载。
            if row["id"] in {"001", "002", "003", "005", "010"}:
                continue
            self.add(ROOT / "assets/USD001" / row["load_file"], name=row["appearance_name"], source="电柜外观资产", category="电柜与设备", priority=20,
                     description="、".join(row.get("visible_features", [])), evidence="外观候选；尚未完成物理适配")
        for row in read_json(ROOT / "assets/oxford_devices/catalog.json", []):
            if not isinstance(row, dict) or row["id"] in {"safety_switch", "e_stop_button", "isolator_switch"}:
                continue
            self.add(ROOT / "assets/oxford_devices" / row.get("usd", ""), name=chinese_name(row["id"]), source="Oxford 操作机构", category="按钮与开关", priority=15,
                     license_name="BSD-3-Clause", description=row["id"])
        for row in read_json(ROOT / "outputs/factory_layouts/catalog.json", {}).get("sites", []):
            self.add(row["path"], name=row["name"] + " · 可编辑工厂", source="工厂场景", category="工厂与场景", priority=30,
                     description=row.get("note", ""), tags=["工厂", "场景", "可编辑"])
        # 以资产入口而非所有 USD 分层文件编目，避免 payload、材质层和零件成为重复卡片。
        genie = r / "L2_仿真运行/机器人/GenieSimAssets"
        for name in ["G2_90d", "G2_omnipicker", "G1_120s", "G1_omnipicker", "G2_place_workpiece"]:
            self.add(genie / "robot" / name / "robot.usda", name="智元 " + name, category="机器人", source="智元 Genie", priority=6, license_name="以源资产声明为准")
        for path in sorted((genie / "objects").rglob("Aligned.usda")):
            description = {}
            try:
                description = ast.literal_eval(path.with_name("description.py").read_text(encoding="utf-8"))
            except (OSError, ValueError, SyntaxError):
                pass
            semantic = text(description.get("semantic_name"))
            group = text(description.get("object_category"))
            keywords = " ".join(text(description.get(k)) for k in ["semantic_name", "object_category", "color", "materials", "full_description"])
            self.add(path, name=chinese_name(semantic or path.parent.name, group), category=classify(semantic + " " + group), source="智元 Genie", description=keywords,
                     dimensions=description.get("dimensions") if description.get("unit") == "m" else None,
                     license_name="以源资产声明为准", tags=[path.parent.name, semantic, group])
        cache = ROOT / "outputs/simready_asset_cache"
        for marker in cache.glob("*/*/.usd-entry"):
            entry = marker.parent.parent / marker.read_text().strip()
            self.add(entry, source="NVIDIA SimReady（本地）", name=chinese_name(marker.parent.name), priority=35,
                     description=marker.parent.name, license_name="以资产包声明为准", source_asset=marker.parent.name,
                     source_revision=marker.parent.parent.name)
        self.add_simready_intake(r / SIMREADY_INTAKE)
        # 本地场景与机器人只扫描可编辑根目录；历史、Genie 分层资产和内部配置不重复收录。
        skip = {"_历史归档", "GenieSimAssets", "payloads", "components", "configuration", "SubUSDs", "textures", "materials", ".git", "__pycache__"}
        for base in [r / "L2_仿真运行/场景", r / "L2_仿真运行/机器人"]:
            for current, dirs, files in os.walk(base):
                dirs[:] = [d for d in dirs if d not in skip]
                for file in sorted(files):
                    path = Path(current) / file
                    if path.suffix.lower() not in {".usd", ".usda", ".usdc"} or path.stem in {"gauss", "materials", "instances", "geometries"}:
                        continue
                    if file.startswith(("link_", "material_", "model_")):
                        continue
                    scene = "场景" in str(base)
                    # 旧版整机也自带 50 m 地面，网页仅取已核对过的机器人根。
                    root = "/World/H012Mobile" if (file == "humanoid_robot.usd"
                                                   and path.parent.name == "H012_Full_Right_120mm_20261117") else None
                    self.add(path, source="本地场景" if scene else "本地机器人", category="工厂与场景" if scene else "机器人", priority=80,
                             preview_root_prim=root,
                             preview_mesh_budget=250000 if file == "humanoid_upper_body_v3_ctag2f120_rm65.usda" else None,
                             description=str(path.relative_to(r.resolve())) if path.is_relative_to(r.resolve()) else str(path.relative_to(r)))
        for path in sorted((r / "L3_前端展示/model").glob("*.glb")):
            self.add(path, source="L3 展示模型", layer="L3", priority=50, description="外观展示模型；物理行为以对应运行资产为准")
        self.add_cached_collections(genie, include_unprepared)
        self.add_simready_online()
        self.updated_at = time.strftime("%Y-%m-%d %H:%M:%S")
        return self.summary()

    def add_d3_packages(self, preferred):
        entries = sorted(preferred.parent.glob("*/GGD_D3.usda"))
        preferred_entry = preferred / "GGD_D3.usda"
        releases = []
        variants = []
        for entry in entries:
            folder = entry.parent.name
            # 这些名称来自同一整柜交付目录；其他同名入口可能是独立配置。
            if (entry == preferred_entry or folder in {"D3测试柜_模型包", "GGD_D3_IsaacSim62", "GGD_D3_Item044"}
                    or re.fullmatch(r"GGD_D3_\d{4}(?:_无Overview)?", folder)):
                releases.append(entry)
            else:
                variants.append(entry)
        current = None
        if releases:
            # 主交付路径缺失的旧安装优先用原来的模型包，再退回可用的日期版本。
            fallback = preferred.parent / "D3测试柜_模型包/GGD_D3.usda"
            dated = [p for p in releases if re.fullmatch(r"GGD_D3_\d{4}", p.parent.name)]
            current = next((p for p in (preferred_entry, fallback) if p in releases), max(dated or releases))
        for entry in ([current] if current else []) + variants:
            row = self.add(entry, name="GGD-D3 · " + entry.parent.name, source="D3 测试柜", category="电柜与设备",
                           priority=2 if entry == current else 25, description="D3 电气测试柜 · 按钮、旋钮、指示灯",
                           evidence="验收范围以该版本随包记录为准", tags=["D3", "测试柜", "储能开关", entry.parent.name])
            if row and entry == current:
                for old in releases:
                    old_id = local_asset_id(old)
                    if old_id != row["id"]:
                        self.aliases[old_id] = row["id"]
                        row["search_text"] += " " + normalize(old.parent.name)

    def add_cached_collections(self, genie, include_unprepared):
        from .local_collections import entries
        for path, fields in entries(self.library, genie):
            row = self.add(path, **fields)
            if row is None or row["source"] != fields["source"]:
                continue
            preview = STATE / "previews" / row["id"] / row["version"]
            metadata = read_json(preview / "metadata.json", {})
            if (not metadata or metadata.get("warnings")
                    or not all((preview / name).is_file() for name in ("thumbnail.png", "model.glb"))):
                if not include_unprepared:
                    self.assets.pop(row["id"])
                continue
            if "default_prim" in metadata:
                row["importable"] = bool(metadata["default_prim"])
            row["thumbnail_url"] = self.thumbnail_url(row, preview / "thumbnail.png")

    @staticmethod
    def thumbnail_url(row, path):
        if not current_thumbnail(path):
            return None
        try:
            stamp = path.stat().st_mtime_ns
        except FileNotFoundError:
            return None
        return f"/media/{row['id']}/{row['version']}/thumbnail.png?style={STYLE}&t={stamp}"

    def add_simready_online(self):
        # 官方 slug 含型号、外观等变体信息，可跨下载入口识别同一上游资产。
        local = defaultdict(list)
        for row in self.assets.values():
            if row.get("source_asset") and row["availability"] == "local":
                local[row["source_asset"]].append(row)
        for source in records():
            slug = source["slug"]
            ident = source["id"]
            if slug in local:
                copies = local[slug]
                primary = min(copies, key=lambda a: (a.get("source_revision") != source["revision"], a["priority"], a["id"]))
                self.aliases[ident] = primary["id"]
                for copy in copies:
                    if copy["id"] != primary["id"]:
                        self.aliases[copy["id"]] = primary["id"]
                        self.assets.pop(copy["id"], None)
                continue
            name = chinese_name(slug)
            category = classify(slug)
            self.assets[ident] = dict(
                id=ident, name=name, filename=source["filename"], source=ONLINE_SOURCE, category=category,
                layer="L2", format=Path(source["filename"]).suffix[1:].upper(), path=None, bytes=None,
                version=source["revision"], source_revision=source["revision"], source_url=source["source_url"],
                source_asset=slug, package_url=source["package_url"], thumbnail_url=source["thumbnail_url"],
                description=slug, dimensions_m=None, license="CC-BY-4.0", license_url=LICENSE_URL, publisher="NVIDIA",
                availability="online", priority=200, tags=[slug, "SimReady"],
                importable=False, evidence="官方同版本预览。下载模型和依赖后可导入。",
                search_text=normalize(f"{name} {slug} {category} {ONLINE_SOURCE}"),
            )

    def add_simready_intake(self, root):
        # 逐包验收登记是入库标记，正在下载或预览未通过的目录不显示。
        for receipt in sorted(root.glob("*/*/asset-library.json")):
            try:
                row = read_json(receipt, {})
                source = (receipt.parent / row["entry"]).resolve(strict=True)
                if not source.is_relative_to(receipt.parent.resolve()):
                    raise ValueError("USD 入口不在登记包内")
                if not row["source_url"].startswith("https://huggingface.co/datasets/nvidia/simready-assets/"):
                    raise ValueError("来源地址与登记库不符")
                asset = self.add(
                    source, name=row["name"], category=row["category"], source="NVIDIA SimReady · 工业扩充",
                    priority=32, description=row["asset"], tags=[row["asset"], "工业扩充"],
                    dimensions=row["preview"]["dimensions_m"], license_name=row["license"],
                    source_url=row["source_url"], source_revision=row["revision"],
                    publisher=row["publisher"], license_url=row["license_url"],
                    source_asset=row["asset"],
                    evidence="已核对 USD 组合、网页缩略图及 3D 预览。机构动作和机器人接触待验。",
                )
                if asset is None:
                    raise ValueError("登记格式不是可导入的模型")
                preview = STATE / "previews" / asset["id"] / asset["version"]
                thumbnail = preview / "thumbnail.png"
                if thumbnail.is_file():
                    asset["thumbnail_url"] = self.thumbnail_url(asset, thumbnail)
            except (KeyError, OSError, TypeError, ValueError) as exc:
                self.warnings.append(f"工业扩充资产 {receipt.parent.parent.name} 读取失败：{exc}")

    def summary(self):
        rows = self.assets.values()
        counts = Counter(a["category"] for a in rows)
        availability = Counter(a["availability"] for a in self.assets.values())
        return dict(total=len(self.assets), availability=dict(availability), categories=[dict(name=c, count=counts[c]) for c in CATEGORIES if counts[c]],
                    sources=[dict(name=s, count=n) for s, n in Counter(a["source"] for a in self.assets.values()).most_common()],
                    formats=sorted({a["format"] for a in self.assets.values()}), layers=sorted({a["layer"] for a in self.assets.values()}),
                    updated_at=self.updated_at, library_root=str(self.library.resolve()), warnings=self.warnings)

    def search(self, query="", category="", source="", format="", layer="", availability="", offset=0, limit=36, selected_id=""):
        query = normalize(query)
        expanded = query
        for en, zh in TRANSLATIONS.items():
            if zh in query:
                expanded += " " + en
        for zh, en in {"纸箱": "carton box", "纸盒": "carton", "急停": "e_stop emergency", "电柜": "cabinet electricpanel", "配电": "electricpanel cabinet", "双臂": "robot g2 h012", "机械臂": "robot rm65", "压板": "plate", "示波器": "oscilloscope", "扳手": "wrench"}.items():
            if zh in query:
                expanded += " " + en
        terms = expanded.split()
        rows = [a for a in self.assets.values() if (not source or a["source"] == source) and (not format or a["format"] == format)
                and (not layer or a["layer"] == layer) and (not availability or a["availability"] == availability)]
        if query:
            # 完整中文短语和标识符优先；中文别名展开按“或”匹配，避免用户必须输入英文。
            ranked = [(100 * (query in a["search_text"]) + sum(len(t) for t in terms if t in a["search_text"]), a) for a in rows]
            rows = [a for score, a in sorted(ranked, key=lambda x: (-x[0], x[1]["priority"], x[1]["filename"])) if score]
        else:
            rows.sort(key=lambda a: (a["priority"], a["name"], a["filename"]))
        # 左栏显示在同一搜索和其他筛选下切换各类别能得到的数量。
        category_counts = Counter(a["category"] for a in rows)
        if category:
            rows = [a for a in rows if a["category"] == category]
        result = dict(total=len(rows), offset=offset, limit=limit, category_counts=dict(category_counts),
                      assets=[self.public(a) for a in rows[offset:offset + limit]])
        if selected_id:
            # 深链和已选项可能位于后续页，须先用完整筛选结果确认其归属。
            selected_id = self.aliases.get(selected_id, selected_id)
            selected = next((a for a in rows if a["id"] == selected_id), None)
            result["selected_asset"] = self.public(selected) if selected else None
        return result

    def get(self, ident):
        ident = self.aliases.get(ident, ident)
        if ident not in self.assets:
            raise KeyError("资产不存在，请刷新目录")
        return self.assets[ident]

    @staticmethod
    def public(row):
        data = {k: v for k, v in row.items() if k not in {"search_text", "preview_source", "priority"}}
        if row["availability"] == "local":
            # 只检查本页返回的资产，新生成的图在下次检索即可直接使用。
            path = STATE / "previews" / row["id"] / row["version"] / "thumbnail.png"
            url = Catalog.thumbnail_url(row, path)
            if url:
                data["thumbnail_url"] = url
            elif str(data.get("thumbnail_url", "")).startswith("/media/"):
                data.pop("thumbnail_url", None)
        return data
