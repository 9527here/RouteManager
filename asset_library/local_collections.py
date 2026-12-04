"""本机漏编资产的模型入口，避开分层文件和已有 Genie 物体编号。"""
import os
import hashlib
from functools import lru_cache
from pathlib import Path

from .catalog import (
    ROOT, SIMPEOPLE_LIBRARY, SIMPEOPLE_ROOT, chinese_name, read_json,
)

GENIE_BACKGROUND = "智元 Genie · 背景与场景"
FACTORY_MODULES = "NVIDIA Isaac · 工厂模块"
PEOPLE = "SimPeople"
PEOPLE_PREFIX = ("https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
                 "Assets/Isaac/6.2/Isaac/People/Characters/")
EXTRA_SOURCES = {GENIE_BACKGROUND, FACTORY_MODULES, PEOPLE, "NVIDIA SimReady（本地）"}

GENIE_SETS = {
    "popcorn": "爆米花零售", "common": "通用", "home": "家居", "kitchen": "厨房",
    "laboratory": "实验室", "market": "市场", "office": "办公室", "restaurant": "餐厅",
    "room": "室内房间", "study_room": "书房", "supermarket": "超市", "warehouse": "仓库",
}

@lru_cache(maxsize=1024)
def payload_digest(path, size, modified):
    # 缓存只绑定该文件的现有大小和修改时刻，目录刷新不反复读同一份网格。
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.digest()


def same_genie_payload(first, second):
    files = [first.with_suffix(".usd"), second.with_suffix(".usd")]
    if not all(path.is_file() for path in files):
        return first.read_bytes() == second.read_bytes()
    first_stat, second_stat = (file.stat() for file in files)
    if first_stat.st_size != second_stat.st_size:
        return False
    return (payload_digest(files[0], first_stat.st_size, first_stat.st_mtime_ns)
            == payload_digest(files[1], second_stat.st_size, second_stat.st_mtime_ns))


def genie_entries(genie):
    backgrounds = genie / "background"
    for entry in sorted(backgrounds.rglob("background.usda")):
        group = entry.relative_to(backgrounds).parts[0]
        name = f"{GENIE_SETS.get(group, group)}背景 · {entry.parent.name}"
        yield entry, dict(name=name, source=GENIE_BACKGROUND, category="工厂与场景",
                          priority=75, tags=[entry.parent.name, "背景", group])
    # Aligned 对应单个物体。背景目录中不少条目复用了 objects 中同编号的资产。
    seen = {path.parent.name: path for path in (genie / "objects").rglob("Aligned.usda")}
    for entry in sorted(backgrounds.rglob("Aligned.usda")):
        ident = entry.parent.name
        original = seen.get(ident)
        if original and same_genie_payload(original, entry):
            continue
        seen.setdefault(ident, entry)
        name = chinese_name(ident) + (" · 背景版" if original else "")
        yield entry, dict(name=name, source=GENIE_BACKGROUND, priority=106, tags=[ident, "背景道具"])
    scenes = {
        "GDK/demo.usda": "Genie GDK 操作场景",
        "GDK_hbot/demo.usda": "Genie GDK 人形操作场景",
        "blank/blank.usda": "Genie 空白场景",
        "blank/blank_chef.usda": "Genie 烹饪工位",
        "blank/blank_cloth.usda": "Genie 布料工位",
        "scene_flat_rm65/scene_empty.usda": "Genie RM65 平台场景",
        "scene_flat_humanoid_upper_body_v3/scene_empty.usda": "Genie 人形平台场景",
    }
    for relative, name in scenes.items():
        yield genie / "scenes" / relative, dict(name=name, source=GENIE_BACKGROUND, category="工厂与场景", priority=75)
    yield genie / "robot/humanoid_upper_body_v3/robot.usda", dict(
        name="Genie 人形上装 v3", source="智元 Genie · 背景与场景", category="机器人", priority=73,
    )


def factory_entries():
    base = ROOT / "outputs/view_randomization/nvidia_factories/assets"
    parts = read_json(base / "manifest.json", {}).get("parts", {})
    prefixes = {
        "wallwire": "墙面线缆", "wall": "墙体", "fusebox": "壁挂电箱", "rackframe": "货架框架",
        "rackshelf": "货架层板", "beam": "厂房横梁", "pillar": "厂房立柱", "cardbox": "物流纸箱",
        "crateplastic": "塑料周转箱", "palette": "工业托盘", "pushcart": "手推车", "sign": "工厂标牌",
        "fireextinguisher": "灭火器", "floor": "地面模块", "conveyorbelt": "输送机",
        "packing_table": "打包工位", "dolly": "搬运小车", "pallet_holder": "托盘支架",
    }
    for filename, row in sorted(parts.items()):
        path = Path(row["path"])
        if not path.resolve().is_relative_to(base.resolve()):
            continue
        code = Path(filename).stem.removeprefix("SM_")
        name = next((name for prefix, name in prefixes.items() if code.casefold().startswith(prefix)), "工厂模块")
        yield path, dict(name=f"{name} · {code}", source=FACTORY_MODULES, category="工厂与场景",
                         priority=68, tags=[code, "工厂模块"], publisher="NVIDIA", source_url=row["source_url"],
                         license_name="按 NVIDIA Isaac Sim 资产条款使用",
                         evidence="项目已制作的静态视觉模块，可用于布景。")


def people_entries(library):
    default = SIMPEOPLE_ROOT / "assets/cache/behavior/Characters/Human/Default.usd"
    yield default, dict(name="SimPeople 默认人物", source=PEOPLE, category="人物与角色", priority=12,
                        tags=["人", "人物", "角色", "巡检", "Human", "SimPeople"],
                        license_name="NVIDIA Behavior 样例资产，本机使用",
                        publisher="NVIDIA", evidence="形体预览使用绑定姿态。巡检、坐下等动作由 SimPeople 运行时控制。")
    installed = Path(os.environ.get("SIMPEOPLE_CHARACTER_DIR", SIMPEOPLE_ROOT / "assets/characters"))
    downloaded = library / SIMPEOPLE_LIBRARY
    for row in read_json(SIMPEOPLE_ROOT / "configs/assets.json", {}).get("assets", []):
        uri = row["source_uri"]
        if not uri.startswith("characters://") or row.get("appearance_id") != "original":
            continue
        relative = Path(uri.removeprefix("characters://"))
        if relative.is_absolute() or ".." in relative.parts:
            continue
        path = installed / relative
        if not path.is_file():
            path = downloaded / relative
        ident = row["asset_id"]
        gender, _, role, number = ident.split("_")
        name = {"female": "女", "male": "男"}.get(gender, gender)
        name += {"business": "商务人员", "medical": "医务人员", "police": "警员", "construction": "工地人员"}.get(role, role)
        yield path, dict(
            name=f"{name} {number}", source=PEOPLE, category="人物与角色", priority=70,
            tags=[ident, "人物", "角色", "SimPeople", "工服" if role == "construction" else name],
            publisher="NVIDIA", source_url=PEOPLE_PREFIX + relative.as_posix(),
            license_name="按 NVIDIA Isaac Sim 资产条款使用，本机使用",
            evidence="形体预览使用绑定姿态。巡检、坐下等动作由 SimPeople 运行时控制。",
        )


def entries(library, genie):
    yield from genie_entries(genie)
    yield from factory_entries()
    yield from people_entries(library)
    # 这两个模型随工厂设计已缓存完整 USD，但旧索引只识别下载器的标记文件。
    cache = ROOT / "outputs/simready_asset_cache"
    for key, title in [("vehicle_forklift_orange_a01", "橙色工业叉车"), ("palletJack_lowProfile_a01", "低位托盘搬运车")]:
        for path in cache.glob(f"*/{key}/simready_usd/*.usd*"):
            if (path.parent.parent / ".usd-entry").is_file():
                continue
            yield path, dict(name=title, source="NVIDIA SimReady（本地）", category="工厂与场景",
                             priority=67, description=key, source_asset=key, source_revision=path.parents[2].name,
                             license_name="以资产包声明为准", publisher="NVIDIA")
