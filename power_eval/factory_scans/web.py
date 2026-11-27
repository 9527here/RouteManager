from .designs import LABELS, LAYOUTS
from .sources import OUTPUT, SITES


def asset(path):
    relative = path.removeprefix("/factory/scans/").split("/")
    if not relative or relative[0] not in LABELS:
        raise ValueError("未知厂房")
    site = relative[0]
    leaf = "/".join(relative[1:])
    allowed = {"assets.json", "validation.json", "map.yaml", "map.pgm", "ros_map.zip"}
    if site in SITES:
        allowed.update("photographs/" + n + ".jpg" for n in ("overview", "aisle"))
    allowed.update("inspection/" + n + ".jpg" for n in ("overview", "aisle", "cabinets"))
    if leaf not in allowed:
        raise ValueError("无效的工厂文件")
    base = ((OUTPUT if leaf.startswith("photographs/") else LAYOUTS) / site).resolve()
    target = (base / leaf).resolve(strict=True)
    if not target.is_relative_to(base) or not target.is_file():
        raise ValueError("无效的工厂文件")
    types = {
        ".json": "application/json; charset=utf-8",
        ".jpg": "image/jpeg",
        ".yaml": "text/yaml; charset=utf-8",
        ".pgm": "image/x-portable-graymap",
        ".zip": "application/zip",
    }
    return target, types[target.suffix]
