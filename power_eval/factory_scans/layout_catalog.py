"""只发布通过资产依赖、地图和原生 RGB 检查的独立模型。"""

import json

from PIL import Image, ImageDraw, ImageFont

from power_eval.protocol import atomic_json

from .designs import DESIGNS, LABELS, LAYOUTS
from .sources import OUTPUT, SITES


def sheet(rows, file, columns=3, tile=380):
    if not rows:
        return
    h = round(tile * 600 / 960)
    caption = 36
    pic = Image.new(
        "RGB", (columns * tile, ((len(rows) + columns - 1) // columns) * (h + caption)), "#f7f5ef"
    )
    font = ImageFont.truetype(
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", max(15, round(tile * 0.046))
    )
    draw = ImageDraw.Draw(pic)
    for i, (label, path) in enumerate(rows):
        x = i % columns * tile
        y = i // columns * (h + caption)
        with Image.open(path) as image:
            pic.paste(image.convert("RGB").resize((tile, h), Image.Resampling.LANCZOS), (x, y))
        draw.text((x + 8, y + h + 2), label, font=font, fill="#252f32")
    pic.save(file, quality=93, subsampling=0)


def publish(complete=True):
    root = LAYOUTS.resolve()
    rows = []
    for key, name in LABELS.items():
        folder = root / key
        v = folder / "validation.json"
        if not v.is_file():
            if complete:
                raise ValueError(f"{name} 缺少原生渲染验收")
            continue
        data = json.loads(v.read_text())
        if not data.get("native_views") or not data["new_asset_layout"]:
            raise ValueError("模型未复核 " + key)
        scan = key in SITES
        rows.append(
            {
                "id": key,
                "name": name,
                "kind": "site" if scan else "designed",
                "parts": data["editable_parts"],
                "path": str(folder / "world.usda"),
                "reference_available": scan,
                "original_path": str((OUTPUT / key / "reference.usda").resolve()) if scan else None,
                "note": data["layout_observation"],
                "sources": DESIGNS[key]["sources"] if not scan else [],
                "size_m": json.loads((folder / "assets.json").read_text())["size_m"][:2],
            }
        )
    if not rows:
        raise ValueError("暂时没有可发布的厂房")
    atomic_json(
        root / "catalog.json",
        {
            "default": "kemira" if any(x["id"] == "kemira" for x in rows) else rows[0]["id"],
            "sites": rows,
        },
    )
    sheet(
        [(r["name"], root / r["id"] / "inspection/overview.jpg") for r in rows],
        root / "editable_overview.jpg",
    )
    examples = ("kemira", "lijia", "pallet_warehouse", "robot_assembly")
    sheet(
        [
            (r["name"], root / r["id"] / "inspection/overview.jpg")
            for k in examples
            for r in rows
            if r["id"] == k
        ],
        root / "layout_preview.jpg",
        2,
        500,
    )
    comparison = []
    for key in ("kemira", "lijia"):
        if key in {r["id"] for r in rows} and (OUTPUT / key / "photographs/overview.jpg").is_file():
            comparison.extend(
                (
                    (LABELS[key] + " · 原始现场参考", OUTPUT / key / "photographs/overview.jpg"),
                    (LABELS[key] + " · 资产搭建", root / key / "inspection/overview.jpg"),
                )
            )
    sheet(comparison, root / "layout_comparison.jpg", 2, 500)


if __name__ == "__main__":
    publish()
