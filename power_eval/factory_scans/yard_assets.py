"""下载固定来源的 CC0 庭院绿化 USD，并统一轴向与米制，不改写发布方文件。"""

import hashlib
import json
import os
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import urlparse

import numpy as np
import requests
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

from power_eval.protocol import atomic_json, digest

from .layout_assets import LIBRARY, entry

NAMES = ("tree_small_02", "shrub_01")


def response(url):
    for attempt in range(5):
        try:
            r = requests.get(
                url
                if attempt == 0
                else url + ("?layout_retry=" if "?" not in url else "&layout_retry=") + str(attempt),
                timeout=(12, 95),
            )
            r.raise_for_status()
            return r
        except requests.RequestException:
            if attempt == 4:
                raise
            time.sleep(attempt + 1)


def obtain():
    catalog = {}
    for name in NAMES:
        folder = LIBRARY / "polyhaven" / name
        folder.mkdir(parents=True, exist_ok=True)
        manifest = folder / "manifest.json"
        if not manifest.exists():
            desc = response("https://api.polyhaven.com/files/" + name).json()["usd"]["1k"]
            record = next(iter(desc.values()))
            atomic_json(manifest, record)
        record = json.loads(manifest.read_text())
        filename = Path(urlparse(record["url"]).path).name
        entries = {filename: record, **record.get("include", {})}

        def download(pair, directory=folder):
            relative, data = pair
            file = directory / relative
            file.parent.mkdir(exist_ok=True, parents=True)
            if file.is_file() and hashlib.md5(file.read_bytes()).hexdigest() == data["md5"]:
                return
            content = response(data["url"]).content
            if hashlib.md5(content).hexdigest() != data["md5"]:
                raise ValueError("来源摘要不符 " + relative)
            temp = file.with_suffix(file.suffix + ".partial")
            temp.write_bytes(content)
            os.replace(temp, file)

        with ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(download, entries.items()))
        src = (folder / filename).resolve()
        s = Usd.Stage.Open(str(src))
        prim = s.GetDefaultPrim() or next(iter(s.GetPseudoRoot().GetChildren()))
        corrected = folder / "meters.usdc"
        world = Usd.Stage.CreateNew(str(corrected))
        UsdGeom.SetStageUpAxis(world, "Z")
        UsdGeom.SetStageMetersPerUnit(world, 1)
        root = UsdGeom.Xform.Define(world, "/Plant")
        world.SetDefaultPrim(root.GetPrim())
        align = UsdGeom.Xform.Define(world, "/Plant/Alignment")
        native = UsdGeom.Xform.Define(world, "/Plant/Alignment/Native")
        native.GetPrim().GetReferences().AddReference(str(src), str(prim.GetPath()))
        # 保留源根的变换，在它的父节点修正轴向和单位。
        if UsdGeom.GetStageUpAxis(s) == "Y":
            align.AddRotateXOp().Set(90.0)
        unit = UsdGeom.GetStageMetersPerUnit(s)
        align.AddScaleOp().Set(Gf.Vec3f(unit, unit, unit))
        variant = root.GetPrim().GetVariantSets().AddVariantSet("detail")
        for option in ("viewport", "original"):
            variant.AddVariant(option)
        variant.SetVariantSelection("viewport")
        proof = {}
        with variant.GetVariantEditContext():
            if name == "tree_small_02":
                from .plant_lod import lightweight_tree

                proof = lightweight_tree(world, s, prim, native)
            else:
                # 发布包把九株并排陈列，只实例化其中一株成熟样本。
                for child in native.GetPrim().GetChildren():
                    if (
                        child.GetName().startswith("shrub_01_")
                        and child.GetName() != "shrub_01_e_LOD0"
                    ):
                        child.SetActive(False)
                # 提供 Kit 可直接显示的双面叶片和镂空纹理。
                material = UsdShade.Material.Define(world, "/Plant/ViewportFoliage")
                shader = UsdShade.Shader.Define(world, str(material.GetPath()) + "/Leaf")
                shader.CreateIdAttr("UsdPreviewSurface")
                shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.73)
                shader.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(0.40)
                shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
                    (0.016, 0.029, 0.006)
                )
                st = UsdShade.Shader.Define(world, str(material.GetPath()) + "/UV")
                st.CreateIdAttr("UsdPrimvarReader_float2")
                st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
                for dest, channel, suffix, kind in (
                    ("diffuseColor", "rgb", "diff_1k.jpg", Sdf.ValueTypeNames.Color3f),
                    ("opacity", "r", "alpha_1k.png", Sdf.ValueTypeNames.Float),
                ):
                    tex = UsdShade.Shader.Define(world, str(material.GetPath()) + "/" + dest)
                    tex.CreateIdAttr("UsdUVTexture")
                    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(
                        Sdf.AssetPath("textures/" + name + "_" + suffix)
                    )
                    tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(
                        "sRGB" if channel == "rgb" else "raw"
                    )
                    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
                        st.ConnectableAPI(), "result"
                    )
                    shader.CreateInput(dest, kind).ConnectToSource(tex.ConnectableAPI(), channel)
                material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
                for item in Usd.PrimRange(native.GetPrim()):
                    if item.IsA(UsdGeom.Mesh):
                        UsdGeom.Mesh(item).CreateDoubleSidedAttr(True)
                        UsdShade.MaterialBindingAPI.Apply(item).Bind(material)
        world.GetRootLayer().Save()
        item = entry(corrected)
        item.update(
            source=str(src),
            source_sha256=digest(src),
            license="CC0",
            source_url="https://polyhaven.com/a/" + name,
        )
        item["lod"] = proof
        catalog[name] = item
        print(name, np.round(np.ptp(item["bounds"], axis=0), 3), flush=True)
    atomic_json(LIBRARY / "yard_assets.json", catalog)


if __name__ == "__main__":
    obtain()
