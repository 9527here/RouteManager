"""为 USD 缩略图读取原始面材质、材质子集与包内贴图。"""
from io import BytesIO
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image


def _texture_image(inp):
    from pxr import Ar

    value = inp.Get() if inp else None
    if not value or not getattr(value, "path", None):
        return None
    resolved = value.resolvedPath
    if not resolved:
        stack = inp.GetAttr().GetPropertyStack()
        if stack:
            resolved = stack[0].layer.ComputeAbsolutePath(value.path)
    if not resolved:
        return None
    try:
        # USDZ 的解析结果是 package.usdz[member.jpg]，不能当普通文件打开。
        if Ar.IsPackageRelativePath(resolved):
            asset = Ar.GetResolver().OpenAsset(Ar.ResolvedPath(resolved))
            if not asset:
                return None
            source = BytesIO(asset.GetBuffer())
        else:
            source = Path(resolved)
        with Image.open(source) as image:
            image = image.convert("RGB")
            image.thumbnail((2048, 2048))
            return image
    except (OSError, RuntimeError, ValueError):
        return None


def _scalar(shader, keys, fallback):
    if shader:
        for key in keys:
            inp = shader.GetInput(key)
            value = inp.Get() if inp else None
            if isinstance(value, (float, int)) and np.isfinite(value):
                return float(np.clip(value, 0, 1))
    return fallback


def _pbr_material(prim, material, has_uv):
    from pxr import UsdShade, UsdGeom

    color, image = None, None
    shader = None
    if material:
        shader = material.ComputeSurfaceSource()[0] or material.ComputeSurfaceSource("mdl")[0]
    if shader:
        for key in ("diffuseColor", "diffuse_color_constant", "base_color", "baseColor"):
            inp = shader.GetInput(key)
            if not inp:
                continue
            value = inp.Get()
            if value is not None and np.shape(value) == (3,):
                color = np.array(value)
            if has_uv and inp.HasConnectedSource():
                src = inp.GetConnectedSource()
                if src:
                    sampler = UsdShade.Shader(src[0].GetPrim())
                    image = _texture_image(sampler.GetInput("file")) if sampler else None
            if color is not None or image is not None:
                break
        if has_uv and image is None:
            for key in ("diffuse_texture", "base_color_texture"):
                image = _texture_image(shader.GetInput(key))
                if image is not None:
                    break
    if image is not None:
        # PreviewSurface 的已连接输入取纹理值，未连接的颜色只是 fallback。
        color = np.ones(3)
    elif color is None:
        display = UsdGeom.Gprim(prim).GetDisplayColorAttr().Get()
        color = display[0] if display else (.62, .65, .68)
    roughness = _scalar(shader, ("roughness", "reflection_roughness_constant"), .65)
    metallic = _scalar(shader, ("metallic", "metallic_constant", "metalness"), 0.)
    opacity = _scalar(shader, ("opacity", "opacity_constant"), 1.)
    rgba = np.rint(255 * np.clip([*color, opacity], 0, 1)).astype(np.uint8)
    return trimesh.visual.material.PBRMaterial(
        baseColorTexture=image, baseColorFactor=rgba, metallicFactor=metallic,
        roughnessFactor=roughness, doubleSided=True,
    )


def apply_usd_material(mesh, prim, uv=None, polygon_ids=None, material_cache=None):
    from pxr import UsdShade

    binding = UsdShade.MaterialBindingAPI(prim)
    default = binding.ComputeBoundMaterial()[0]
    cache = material_cache if material_cache is not None else {}

    def pbr(material):
        # 无绑定材质时仍需按各自 prim 的 displayColor 取值。
        if not material:
            return _pbr_material(prim, material, uv is not None)
        key = (material.GetPath(), uv is not None)
        if key not in cache:
            cache[key] = _pbr_material(prim, material, uv is not None)
        return cache[key]

    base = pbr(default)
    mesh.visual = trimesh.visual.texture.TextureVisuals(uv=uv, material=base)
    subsets = binding.GetMaterialBindSubsets()
    if polygon_ids is None or not subsets:
        return
    # 三角化后按源多边形索引映射，兼容四边面、孔洞与反向绕序。每个面只绘制一次。
    by_polygon = np.zeros(int(polygon_ids.max()) + 1, dtype=np.int32)
    materials = [base]
    for subset in subsets:
        if subset.GetElementTypeAttr().Get() != "face":
            continue
        indices = np.asarray(subset.GetIndicesAttr().Get(), dtype=np.int64)
        if indices.ndim != 1:
            continue
        indices = indices[(0 <= indices) & (indices < len(by_polygon))]
        material = UsdShade.MaterialBindingAPI(subset.GetPrim()).ComputeBoundMaterial()[0]
        if len(indices) and material and material != default:
            by_polygon[indices] = len(materials)
            materials.append(pbr(material))
    if len(materials) > 1:
        # 缩略图材质信息挂在内存网格上。GLB 的节点路径需保持与刚体和碰撞缓存对应。
        mesh._thumbnail_face_materials = (by_polygon[polygon_ids], materials)


def thumbnail_materials(mesh):
    """返回 (面索引或 None, 材质)；None 表示该材质作用于所有三角面。"""
    groups = getattr(mesh, "_thumbnail_face_materials", None)
    if groups is None:
        material = getattr(mesh.visual, "material", None)
        if isinstance(material, trimesh.visual.material.MultiMaterial) and mesh.visual.face_materials is not None:
            groups = (np.asarray(mesh.visual.face_materials), material.materials)
        else:
            yield None, material
            return
    ids, materials = groups
    for i in np.unique(ids):
        yield np.flatnonzero(ids == i), materials[i]
