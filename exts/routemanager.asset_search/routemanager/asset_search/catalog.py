"""检索来源目录，下载与搜索均可在 Kit 工作线程外完成。"""
import ast
import json
import os
import re
import tempfile
import unicodedata
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[4]
REPOSITORY = "nvidia/simready-assets"
REVISION = "99bb6c7c1247ff3a1f63e484996336e9e35b9cf8"
SOURCES = ("全部来源", "NVIDIA SimReady", "智元 Genie Sim", "Oxford 操作机构")
# 英文目录中的常用物体，同一组是任选的别名；多个中文概念同时命中时优先展示。
WORDS = {
    "示波器": "oscilloscope", "电控面板": "electricpanel", "电气面板": "electricpanel",
    "配电箱": "electricpanel fusebox", "电柜": "electricpanel cabinet", "电气柜": "electricpanel cabinet",
    "面板": "panel", "按钮": "button pushbutton", "按键": "button", "旋钮": "knob dial",
    "急停": "e_stop emergency", "隔离": "isolator", "安全开关": "safety_switch",
    "消防": "firealarm", "插座": "poweroutlet socket", "开关": "switch autoswitch",
    "工具箱": "toolbox tool_chest", "工具柜": "tool_cabinet", "文件柜": "cabinet_file",
    "抽屉": "drawer cabinet_file", "柜门": "cabinet", "扳手": "wrench", "螺丝刀": "screwdriver",
    "钳子": "pliers", "锤子": "hammer", "货架": "shelf rack", "叉车": "forklift",
    "水龙头": "faucet", "纸箱": "carton cardboard", "纸盒": "carton box", "盒子": "box",
    "瓶": "bottle", "杯": "cup mug", "碗": "bowl", "盘子": "plate", "胶带": "tape",
    "鸡蛋": "egg", "苹果": "apple", "香蕉": "banana", "罐": "can jar", "剪刀": "scissors",
    "垃圾桶": "trash bin_waste", "托盘": "tray pallet", "电钻": "drill",
    "键盘": "keyboard", "鼠标": "mouse", "书": "book", "笔": "pen pencil",
    "插头": "plug", "积木": "building_blocks block", "插线板": "powerstrip poweroutlet",
    "饮料": "beverage drink", "桌子": "table desk", "工作台": "workbench", "保险丝": "fuse",
    "灯泡": "light_bulb", "玩具": "toy", "衣服": "clothing", "花瓶": "vase",
    "收纳箱": "storage_box bin", "工具": "hardware_tools handtool tool", "冰柜": "freezer",
    "红色": "red", "蓝色": "blue", "绿色": "green", "黄色": "yellow", "黑色": "black",
    "白色": "white", "棕色": "brown", "金属": "metal steel", "塑料": "plastic",
    "木制": "wood wooden", "玻璃": "glass", "圆形": "round circular", "方形": "square",
}
LABELS = {
    "warehouse_EF_electricPanel_a01": "三键电控面板 三个按钮 配电箱",
    "testingTool_oscilloscope_a01": "示波器 A 按钮和旋钮",
    "testingTool_oscilloscope_b01": "示波器 B 按键",
    "warehouse_fireAlarm_wallSwitch_a01": "消防报警墙面开关",
    "equipment_powerOutlet_autoswitch_a01": "翘板开关插座",
    "fixture_cabinet_single_a01": "单门柜 柜门和抽屉",
    "e_stop_button": "急停按钮", "isolator_switch": "隔离开关", "safety_switch": "安全开关",
}

# 用设备用途补全短文件名的检索文档，避免医疗器械仅因含有“仪器”而排在前面。
USES = {
    "testingTool_oscilloscope_a01": "示波器 检查电路 测量电压信号 显示电信号随时间变化的波形 oscilloscope waveform voltage signal",
    "testingTool_oscilloscope_b01": "示波器 查看电信号波形 测量电路电压变化 oscilloscope electrical waveform",
    "warehouse_EF_electricPanel_a01": "三个独立的短行程按钮 配电柜操作面板 electrical control panel three push buttons",
    "e_stop_button": "遇到危险时拍下按钮紧急停机 扭转释放 emergency stop",
    "equipment_powerOutlet_autoswitch_a01": "电源插座的翘板开关 拨动通断电源 rocker switch power outlet",
}


@dataclass(frozen=True)
class Asset:
    source: str
    name: str
    path: str = ""
    keywords: str = ""
    brand: str = ""

    @property
    def label(self):
        if self.brand == "agibot":
            return "智元 " + self.name.replace("_", " ")
        return LABELS.get(self.name, self.name)


def cache_root():
    return Path(os.environ.get("ROUTEMANAGER_ASSET_CACHE", PROJECT / "outputs" / "simready_asset_cache"))


@lru_cache(maxsize=1)
def simready_catalog():
    cache = cache_root() / REVISION
    index = cache / "folders.json"
    if index.is_file():
        names = json.loads(index.read_text())
    else:
        from huggingface_hub import HfApi
        from huggingface_hub.hf_api import RepoFolder
        names = [item.path for item in HfApi(token=False).list_repo_tree(
            REPOSITORY, repo_type="dataset", revision=REVISION) if isinstance(item, RepoFolder)]
        if not names:
            raise ValueError("NVIDIA 目录为空")
        cache.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode="w", dir=cache, delete=False) as tmp:
            json.dump(names, tmp)
        os.replace(tmp.name, index)
    return [Asset(SOURCES[1], name, keywords=USES.get(name, "")) for name in names]


def genie_root():
    library = Path(os.environ.get("ROUTE_MANAGER_ASSET_ROOT", PROJECT / "third_party" / "vla_assets"))
    return Path(os.environ.get("ROUTE_MANAGER_GENIE_ASSETS", library / "L2_仿真运行/机器人/GenieSimAssets"))


@lru_cache(maxsize=2)
def genie_catalog(root):
    objects = root / "objects"
    if not objects.is_dir():
        raise ValueError("找不到 Genie 物体目录，请设置 ROUTE_MANAGER_GENIE_ASSETS")
    result = []
    for path in sorted(objects.rglob("Aligned.usda")):
        description = path.parent / "description.py"
        tags = [path.parent.parent.name]
        if description.is_file():
            try:
                # Genie 的说明采用 Python 字面量，不执行资产包代码。
                item = ast.literal_eval(description.read_text(encoding="utf-8"))
                if isinstance(item, dict):
                    tags.extend(str(item.get(k, "")) for k in
                                ("semantic_name", "object_category", "color", "materials", "shape", "full_description"))
            except (OSError, ValueError, SyntaxError):
                pass
        result.append(Asset(SOURCES[2], path.parent.name, str(path), " ".join(tags).casefold()))
    # robot/ 也有本地自研模型和 cuRobo 内部依赖，不能给整个目录打上智元品牌。
    for name in ("G1_120s", "G1_omnipicker", "G2_90d", "G2_omnipicker", "G2_place_workpiece"):
        file = root / "robot" / name / "robot.usda"
        if file.is_file():
            result.append(Asset(SOURCES[2], name, str(file), "智元机器人 双臂 agibot genie robot dual arm", "agibot"))
    return result


def oxford_catalog():
    root = PROJECT / "assets/oxford_devices"
    return [Asset(SOURCES[3], item["id"], str(root / item["usd"]), USES.get(item["id"], ""))
            for item in json.loads((root / "catalog.json").read_text()) if (root / item["usd"]).is_file()]


BRAND = re.compile(r"智元(?:创新)?|(?<![a-z])agi[\s_-]*bot(?![a-z])")
MODEL_ID = re.compile(r"(?<![a-z\d])([a-z]{1,3})[ -]?(\d+)(?![a-z\d])")


def _load(sources):
    assets, errors = [], []
    for source in sources:
        try:
            if source == SOURCES[1]:
                assets.extend(simready_catalog())
            elif source == SOURCES[2]:
                assets.extend(genie_catalog(genie_root()))
            elif source == SOURCES[3]:
                assets.extend(oxford_catalog())
            else:
                raise ValueError("未知资产库")
        except Exception as exc:
            errors.append(f"{source} 目录未能读取：{exc}")
    return assets, errors


def _rank(text, assets, errors):
    brand = BRAND.search(text)
    if brand:
        text = BRAND.sub(" ", text).strip()
        # 裸品牌或品牌加机器人型号返回本体；“智元的纸箱”则限定 Genie 库查纸箱。
        remainder = re.sub(r"请帮我|帮我|我想|找一下|搜索|查找|找|的|机器人|人形|双臂|模型|整机|robot[s]?|humanoid|model", "", text).strip()
        if not remainder or MODEL_ID.search(text):
            assets = [a for a in assets if a.brand == "agibot"]
        else:
            assets = [a for a in assets if a.source == SOURCES[2]]
        if not remainder:
            return assets
        text = remainder

    models = MODEL_ID.findall(text)
    if models:
        # 型号的字母和数字整体匹配，G2 不扩展成 G1 或另一个品牌的模型。
        if not brand and ("宇树" in text or "unitree" in text):
            assets = [a for a in assets if "unitree" in (a.name + a.keywords).lower()]
        assets = [a for a in assets if all(prefix + number in
                  {x + y for x, y in MODEL_ID.findall(a.name.casefold())} for prefix, number in models)]
        if not assets:
            return []

    exact = [a for a in assets if text in (a.name.casefold(), a.label.casefold())]
    if exact:
        return exact
    terms = [(word, words.split()) for word, words in WORDS.items() if word in text]
    tokens = re.findall(r"[a-z0-9][a-z0-9_]*", text)
    lexical = []
    for a in assets:
        name, label = a.name.casefold(), a.label.casefold()
        weight = sum(len(w) + 2 for w, choices in terms if w in label or any(t in name for t in choices))
        weight += sum(len(w) for w, choices in terms if any(t in a.keywords.split() or f"'{t}'" in a.keywords for t in choices))
        weight += sum(3 for token in tokens if token in name)
        if text in name or text in label:
            weight += 20
        lexical.append(weight)
    # 精确型号和编号保留严格匹配，描述性问题再加上多语义向量。
    semantic_scores = [0.] * len(assets)
    if assets and not models and "_" not in text:
        try:
            from .semantic import similarities
            semantic_scores = similarities(text, assets, cache_root() / "semantic")
        except Exception as exc:
            errors.append(f"语义检索暂不可用，已按关键词检索：{exc}")
    cutoff = max(0.40, max(semantic_scores, default=0.) - 0.09)
    ranked = [(weight + 9 * sim, a) for a, weight, sim in zip(assets, lexical, semantic_scores)
              if weight or sim >= cutoff or models]
    ranked.sort(key=lambda row: (-row[0], row[1].name))
    return [a for _, a in ranked]


def _find(query, sources, limit):
    text = unicodedata.normalize("NFKC", query).strip().casefold()
    if not text:
        raise ValueError("请输入中文名称、英文名称或资产编号")
    rows, errors = _load(sources)
    ranked = _rank(text, rows, errors)
    return ranked[:limit], len(ranked), errors


def search(query, source, limit=40):
    return _find(query, SOURCES[1:] if source == SOURCES[0] else [source], limit)


def search_with_alternatives(query, source, limit=40):
    rows, total, errors = search(query, source, limit)
    alternatives, other_total = [], 0
    if not rows and source in SOURCES[1:]:
        others = [s for s in SOURCES[1:] if s != source]
        alternatives, other_total, other_errors = _find(query, others, limit)
        errors.extend(other_errors)
    return rows, total, alternatives, other_total, errors


def prepare(asset):
    """只取选定资产的 USD 包，保留目录结构供 USD 解析引用和材质。"""
    if asset.path:
        path = Path(asset.path)
        if not path.is_file():
            raise FileNotFoundError(path)
        return path
    from huggingface_hub import HfApi, hf_hub_download
    from huggingface_hub.hf_api import RepoFile
    cache = cache_root() / REVISION
    folder = f"{asset.name}/simready_usd"
    marker = cache / asset.name / ".usd-entry"
    if marker.is_file():
        entry = cache / marker.read_text()
        if entry.is_file():
            return entry
    files = [f.path for f in HfApi(token=False).list_repo_tree(
        REPOSITORY, path_in_repo=folder, recursive=True, repo_type="dataset", revision=REVISION)
        if isinstance(f, RepoFile)]
    roots = [p for p in files if Path(p).parent.as_posix() == folder and Path(p).suffix in (".usd", ".usda", ".usdc")]
    if len(roots) != 1:
        raise ValueError(f"{asset.name} 的 USD 入口数量为 {len(roots)}，无法自动选定")
    def fetch(filename):
        return hf_hub_download(REPOSITORY, filename, repo_type="dataset", revision=REVISION,
                               local_dir=cache, token=False)
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(fetch, files))
    with tempfile.NamedTemporaryFile(mode="w", dir=marker.parent, delete=False) as tmp:
        tmp.write(roots[0])
    os.replace(tmp.name, marker)
    return cache / roots[0]
