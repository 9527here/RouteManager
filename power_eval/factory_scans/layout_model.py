"""厂房标准构件，尺寸按米表达。模型文件没有扫描输入。"""

import math
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

from scripts.nvidia_factory_assets import module_matrix, surface_height

from .geometry import new_scene

FACTORY = "/World/Factory"

# 颜色为线性反射率；金属与漆面各有独立粗糙度。
FINISH = {
    "zinc": ((0.49, 0.55, 0.56), 0.68, 0.33),
    "stainless": ((0.65, 0.69, 0.71), 0.80, 0.29),
    "shell": ((0.64, 0.68, 0.66), 0.34, 0.39),
    "pearl": ((0.81, 0.79, 0.72), 0.1, 0.49),
    "steel": ((0.13, 0.20, 0.23), 0.62, 0.42),
    "graphite": ((0.055, 0.071, 0.074), 0.43, 0.45),
    "concrete": ((0.39, 0.40, 0.37), 0.0, 0.81),
    "plaster": ((0.74, 0.73, 0.68), 0, 0.80),
    "teal": ((0.047, 0.29, 0.25), 0.26, 0.47),
    "blue": ((0.045, 0.17, 0.36), 0.25, 0.38),
    "yellow": ((0.84, 0.49, 0.045), 0.09, 0.51),
    "orange": ((0.70, 0.27, 0.065), 0.14, 0.47),
    "red": ((0.49, 0.055, 0.047), 0.18, 0.50),
    "ivory": ((0.81, 0.80, 0.72), 0.0, 0.54),
    "glass": ((0.47, 0.64, 0.72), 0.32, 0.21),
    "light": ((0.89, 0.9, 0.86), 0.02, 0.38),
    "rubber": ((0.048, 0.057, 0.060), 0.01, 0.72),
    "ceramic": ((0.32, 0.24, 0.16), 0.16, 0.24),
    "green": ((0.18, 0.28, 0.12), 0, 0.74),
    "foliage": ((0.10, 0.18, 0.075), 0, 0.76),
    "wood": ((0.39, 0.22, 0.095), 0, 0.65),
    "epoxy": ((0.25, 0.39, 0.32), 0, 0.48),
}


def matrix_np(v):
    return Gf.Matrix4d(*np.asarray(v, dtype=float).reshape(-1).tolist())


class Hall:
    def __init__(self, folder, inventory):
        self.out = folder
        self.stage = new_scene(folder / "environment.usda", "/World/Views/overview")
        UsdGeom.Xform.Define(self.stage, FACTORY)
        self.parts = inventory
        self.used = {}
        self.items = []
        self.supports = []
        self.mats = {}
        self.triangles = {}
        for key, (rgb, metal, rough) in FINISH.items():
            self.material(key, rgb, metal, rough)

    def material(self, key, rgb, metal, rough):
        path = FACTORY + "/Materials/" + key
        mat = UsdShade.Material.Define(self.stage, path)
        sh = UsdShade.Shader.Define(self.stage, path + "/PBR")
        sh.CreateIdAttr("UsdPreviewSurface")
        for name, t, value in (
            ("diffuseColor", Sdf.ValueTypeNames.Color3f, rgb),
            ("metallic", Sdf.ValueTypeNames.Float, metal),
            ("roughness", Sdf.ValueTypeNames.Float, rough),
        ):
            sh.CreateInput(name, t).Set(value)
        if key in ("light", "glass"):
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
                (4.5, 4.35, 3.92) if key == "light" else (0.29, 0.40, 0.46)
            )
        if key == "glass":
            sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(0.55)
            sh.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.50)
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        self.mats[key] = mat
        return sh

    def paint(self, shape, finish):
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(self.mats[finish])
        return shape

    def group(self, path, title, category, xy=(0, 0), yaw=0, z=0):
        path = FACTORY + "/" + path
        xf = UsdGeom.Xform.Define(self.stage, path)
        xf.GetPrim().SetDisplayName(title)
        xf.AddTranslateOp().Set((float(xy[0]), float(xy[1]), float(z)))
        if yaw:
            xf.AddRotateZOp().Set(float(yaw))
        self.items.append({"prim": path, "name": title, "category": category})
        return path

    def box(self, path, center, size, finish, *, collision=False, hidden=False):
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.CreateSizeAttr(1)
        cube.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
        cube.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
        if collision:
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        if hidden:
            cube.MakeInvisible()
        else:
            self.paint(cube, finish)
        return cube

    def block(self, parent, lo, hi):
        lo, hi = np.asarray(lo), np.asarray(hi)
        return self.box(
            parent + "/NavigationCollider",
            (lo + hi) / 2,
            np.maximum(0.03, hi - lo),
            "graphite",
            collision=True,
            hidden=True,
        )

    def rod(self, path, start, end, radius, finish):
        p, q = np.asarray(start), np.asarray(end)
        delta = q - p
        cyl = UsdGeom.Cylinder.Define(self.stage, path)
        cyl.CreateAxisAttr("Z")
        cyl.CreateHeightAttr(float(np.linalg.norm(delta)))
        cyl.CreateRadiusAttr(float(radius))
        cyl.AddTranslateOp().Set(Gf.Vec3d(*((p + q) / 2).tolist()))
        rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*delta.tolist())).GetQuat()
        cyl.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(rotation)
        return self.paint(cyl, finish)

    def beam(self, path, start, end, width, depth, finish):
        p, q = np.asarray(start), np.asarray(end)
        v = q - p
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*((p + q) / 2).tolist()))
        cube.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
            Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*v.tolist())).GetQuat()
        )
        cube.AddScaleOp().Set(Gf.Vec3f(width, depth, float(np.linalg.norm(v))))
        return self.paint(cube, finish)

    def oval(self, path, center, radii, finish):
        el = UsdGeom.Sphere.Define(self.stage, path)
        el.CreateRadiusAttr(1.0)
        el.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
        el.AddScaleOp().Set(Gf.Vec3f(*map(float, radii)))
        return self.paint(el, finish)

    def asset(self, path, key, xyz, yaw=0, collision=False):
        part = self.parts[key]
        m, lo, hi = module_matrix({"position": xyz, "yaw_deg": yaw}, part["bounds"])
        obj = UsdGeom.Xform.Define(self.stage, path)
        model = UsdGeom.Xform.Define(self.stage, path + "/Model")
        model.GetPrim().GetReferences().AddReference(str(Path(part["path"]).resolve()), part["root"])
        model.MakeMatrixXform().Set(matrix_np(m))
        if collision:
            self.block(path, lo, hi)
        self.used[key] = {
            k: part[k]
            for k in (
                "path",
                "root",
                "sha256",
                "source",
                "source_url",
                "publisher",
                "independent_equipment_prim",
                "source_sha256",
                "license",
                "base_color_textures",
            )
            if k in part
        }
        return obj, lo, hi

    def plant(self, path, key, xyz, height, yaw):
        part = self.parts[key]
        lo, hi = np.asarray(part["bounds"])
        factor = float(height / (hi[2] - lo[2]))
        g = UsdGeom.Xform.Define(self.stage, path)
        g.AddTranslateOp().Set(Gf.Vec3d(*map(float, xyz)))
        g.AddRotateZOp().Set(float(yaw))
        g.AddScaleOp().Set(Gf.Vec3f(factor))
        align = UsdGeom.Xform.Define(self.stage, path + "/Placement")
        align.AddTranslateOp().Set(
            (float(-(lo[0] + hi[0]) / 2), float(-(lo[1] + hi[1]) / 2), float(-lo[2]))
        )
        obj = UsdGeom.Xform.Define(self.stage, path + "/Placement/Plant")
        obj.GetPrim().GetReferences().AddReference(part["path"], part["root"])
        obj.GetPrim().SetInstanceable(True)
        self.used[key] = part

    def top(self, key, xyz, offsets):
        # 支撑高度取承载网格，包括穿孔层板和木托盘面板。
        if key not in self.triangles:
            src = Usd.Stage.Open(self.parts[key]["path"])
            cache = UsdGeom.XformCache()
            tri = []
            for prim in Usd.PrimRange(src.GetDefaultPrim(), Usd.TraverseInstanceProxies()):
                if (
                    not prim.IsA(UsdGeom.Mesh)
                    or UsdGeom.Imageable(prim).ComputeVisibility() == "invisible"
                ):
                    continue
                mesh = UsdGeom.Mesh(prim)
                points = np.asarray(mesh.GetPointsAttr().Get())
                m = np.asarray(cache.GetLocalToWorldTransform(prim))
                points = points @ m[:3, :3] + m[3, :3]
                ix = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
                o = 0
                for n in mesh.GetFaceVertexCountsAttr().Get():
                    f = ix[o : o + n]
                    o += n
                    tri.extend(points[[f[0], f[j], f[j + 1]]] for j in range(1, n - 1))
            self.triangles[key] = np.asarray(tri)
        mat, _, _ = module_matrix({"position": xyz, "yaw_deg": 0}, self.parts[key]["bounds"])
        tri = self.triangles[key] + mat[3, :3]
        # 木托盘自身有缝，承托要求箱底跨到多块板上，并不要求每个采样点都命中木料。
        xy = np.asarray(offsets) + np.asarray(xyz)[:2]
        low, high = xy.min(0), xy.max(0)
        found = []
        for x in np.linspace(low[0], high[0], 9):
            for y in np.unique(np.linspace(low[1], high[1], 5)):
                try:
                    found.append((x, y, surface_height(tri, [(x, y)])))
                except ValueError:
                    continue
        if not found:
            raise ValueError("物料底面没有实际支撑 " + key)
        contacts = np.asarray(found)
        top = contacts[:, 2].max()
        bearing = contacts[contacts[:, 2] > top - 0.014]
        if np.any(np.ptp(bearing[:, :2], axis=0) + 0.005 < (high - low) * 0.48):
            raise ValueError("支撑面过窄 " + key)
        return float(top)

    def light(self, path, xyz, w, h, power):
        lt = UsdLux.RectLight.Define(self.stage, path)
        lt.AddTranslateOp().Set(Gf.Vec3d(*map(float, xyz)))
        lt.CreateWidthAttr(float(w))
        lt.CreateHeightAttr(float(h))
        lt.CreateIntensityAttr(float(power))
        lt.CreateSpecularAttr(0.62)
        return lt

    def floor(self, parent, w, d, kind):
        self.box(
            parent + "/Foundation",
            (0, 0, -0.11),
            (w, d, 0.22),
            "concrete",
            collision=True,
            hidden=True,
        )
        # 材质只引用 NVIDIA 的混凝土地坪贴图，着色和拼缝由车间用途决定。
        key = "Floor_" + kind
        tint = {
            "cement": (0.76, 0.78, 0.79),
            "process": (0.38, 0.64, 0.49),
            "tile": (0.63, 0.68, 0.66),
            "road": (0.57, 0.55, 0.51),
            "test": (0.65, 0.68, 0.70),
            "room": (0.55, 0.60, 0.62),
        }[kind]
        sh = self.material(key, tint, 0.04, 0.66 if kind in ("cement", "road") else 0.39)
        material = self.mats[key]
        mp = str(material.GetPath())
        st = UsdShade.Shader.Define(self.stage, mp + "/UV")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tex = UsdShade.Shader.Define(self.stage, mp + "/SurfaceColor")
        tex.CreateIdAttr("UsdUVTexture")
        source = self.parts["SM_floor02.usd"]
        self.used["SM_floor02.usd"] = {
            k: source[k]
            for k in ("path", "source_url", "source_sha256", "sha256", "base_color_textures")
        }
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath(source["base_color_textures"][0]["texture"])
        )
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        tex.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set((*[v * 0.94 for v in tint], 1))
        tex.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set((*[v * 0.23 for v in tint], 0))
        tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
            tex.ConnectableAPI(), "rgb"
        )
        mesh = UsdGeom.Mesh.Define(self.stage, parent + "/Surface")
        mesh.CreatePointsAttr(
            [
                (-w / 2, -d / 2, 0.002),
                (w / 2, -d / 2, 0.002),
                (w / 2, d / 2, 0.002),
                (-w / 2, d / 2, 0.002),
            ]
        )
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateSubdivisionSchemeAttr("none")
        scale = 5.8 if kind in ("road", "cement") else 4.0
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, "vertex"
        ).Set(Vt.Vec2fArray([(0, 0), (w / scale, 0), (w / scale, d / scale), (0, d / scale)]))
        self.paint(mesh, key)
        if kind in ("room", "tile", "test"):
            pitch = 0.78 if kind == "tile" else (1.4 if kind == "room" else 6.0)
            for i, x in enumerate(np.arange(-w / 2 + pitch, w / 2 - 0.1, pitch)):
                self.box(parent + f"/JointX{i}", (x, 0, 0.003), (0.008, d, 0.002), "concrete")
            for i, y in enumerate(np.arange(-d / 2 + pitch, d / 2 - 0.1, pitch)):
                self.box(parent + f"/JointY{i}", (0, y, 0.003), (w, 0.008, 0.002), "concrete")

    def marking(self, parent, name, start, end, width=0.08, finish="yellow"):
        # 绕竖轴定向，斜线也贴着地坪。
        start, end = np.asarray(start), np.asarray(end)
        v = end - start
        c = (start + end) / 2
        box = UsdGeom.Cube.Define(self.stage, parent + "/" + name)
        box.CreateSizeAttr(1)
        box.AddTranslateOp().Set((float(c[0]), float(c[1]), 0.009))
        box.AddRotateZOp().Set(math.degrees(math.atan2(v[1], v[0])))
        box.AddScaleOp().Set((float(np.linalg.norm(v)), float(width), 0.004))
        self.paint(box, finish)
