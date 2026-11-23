"""按H012概念图做视觉近似；在SimulationApp启动后调用build。

仅覆盖可渲染网格的材质/UV，不修改网格、关节或物理材质。
"""
import hashlib
import json
import re
from pathlib import Path


PALETTE = {
    'body': ('#4D5052', .48, .08),
    'chassis': ('#63676A', .55, .10),
    'arm': ('#D9DCDE', .34, .02),
    'red': ('#C92127', .32, .04),
    'white_shell': ('#FFFFFF', .34, .00),
    'finger': ('#000000', .55, .00),
    'finger_pad': ('#000000', .82, .00),
    'rubber': ('#16181A', .82, .00),
    'camera': ('#22262B', .44, .03),
    'glass': ('#101E29', .18, .12),
    'metal': ('#9A9FA3', .36, .72),
}


def build(source_directory, destination_directory, reference_pdf):
    import numpy as np
    from PIL import Image
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

    source_directory, out = Path(source_directory), Path(destination_directory)
    out.mkdir(parents=True, exist_ok=True)
    textures = out / 'textures'
    textures.mkdir(exist_ok=True)
    old_manifest = json.loads((source_directory / 'manifest.json').read_text())
    result = {
        'reference_pdf': str(reference_pdf),
        'reference_sha256': hashlib.sha256(Path(reference_pdf).read_bytes()).hexdigest(),
        'scope': 'H012概念图的大块配色近似，颜色/粗糙度为视觉制作值，非实物测量或标定',
        'user_color_correction': '夹爪仅两指部分纯黑；夹爪本体、腕壳与左右腕相机外壳为白色。',
        'palette': {k: {'srgb_hex': v[0], 'roughness': v[1], 'metallic': v[2]}
                    for k, v in PALETTE.items()},
        'models': {},
    }

    def rgb(hex_color):
        return np.array([int(hex_color[i:i+2], 16) for i in (1, 3, 5)])

    def linear(hex_color):
        s = rgb(hex_color) / 255.
        return Gf.Vec3f(*np.where(s <= .04045, s / 12.92, ((s + .055) / 1.055)**2.4))

    # UV贴图使大三角面上的饰条仍有清晰边界，不必切割或细分碰撞/可视网格。
    n = 1024
    u = (np.arange(n) + .5) / n
    v = 1. - (np.arange(n) + .5) / n
    U, V = np.meshgrid(u, v)
    maps = {}
    for name in ['chest', 'head', 'tower', 'base']:
        color = np.empty((n, n, 3), dtype=np.uint8)
        color[:] = rgb(PALETTE['chassis' if name == 'base' else 'body'][0])
        if name == 'chest':
            red = ((U < .105) | (U > .895)) & (V > .05) & (V < .96)
        elif name == 'head':
            red = ((U < .095) | (U > .905)) & (V > .32)
        elif name == 'tower':
            # 后立柱顶部横条及两侧细边；位置按当前CAD包络示意匹配。
            red = ((V > .948) & (V < .965)) | (((U < .045) | (U > .955)) & (V > .28) & (V < .95))
        else:
            # 底盘上沿一圈；CAD未分离装饰件，因此采用平面投影涂装。
            red = (V > .708) & (V < .754)
        color[red] = rgb(PALETTE['red'][0])
        path = textures / (name + '.png')
        Image.fromarray(color).save(path)
        maps[name] = path

    def digest(value):
        if value is None:
            return None
        if isinstance(value, (str, int, float, bool)):
            return repr(value)
        try:
            a = np.asarray(value)
            if a.dtype.kind not in 'OUS':
                return (str(a.dtype), a.shape, hashlib.sha256(a.tobytes()).hexdigest())
        except Exception:
            pass
        return repr(value)

    for key, old_meta in old_manifest['models'].items():
        source = source_directory / old_meta['file']
        stage = Usd.Stage.Open(Sdf.Layer.OpenAsAnonymous(str(source)))
        root = stage.GetDefaultPrim().GetPath()
        before = {}
        for p in stage.Traverse():
            before[str(p.GetPath())] = {
                'type': p.GetTypeName(), 'api': list(p.GetAppliedSchemas()),
                'attributes': {a.GetName(): (digest(a.Get()), [digest(a.Get(t)) for t in a.GetTimeSamples()])
                               for a in p.GetAttributes()},
                'relations': {r.GetName(): list(map(str, r.GetTargets())) for r in p.GetRelationships()},
            }
        materials = {}
        scope = root.AppendChild('H012VisualMaterials')
        stage.DefinePrim(scope, 'Scope')

        def material(name, palette_name, texture=None):
            if name in materials:
                return materials[name]
            hex_color, rough, metallic = PALETTE[palette_name]
            mat = UsdShade.Material.Define(stage, scope.AppendChild(name))
            shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild('Surface'))
            shader.CreateIdAttr('UsdPreviewSurface')
            shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(linear(hex_color))
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(rough)
            shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
            shader.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(1.)
            mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
            if texture:
                uv = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild('UV'))
                uv.CreateIdAttr('UsdPrimvarReader_float2')
                uv.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('h012_st')
                image = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild('Color'))
                image.CreateIdAttr('UsdUVTexture')
                image.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath('textures/' + texture + '.png'))
                image.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
                image.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('clamp')
                image.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('clamp')
                image.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), 'result')
                shader.GetInput('diffuseColor').ConnectToSource(image.ConnectableAPI(), 'rgb')
            materials[name] = mat
            return mat

        cache = UsdGeom.XformCache()
        mapping = []

        def bind(p, name):
            UsdShade.MaterialBindingAPI.Apply(p).Bind(material(name, name))

        def subset(mesh, name, indices, palette_name):
            if not len(indices):
                return
            s = UsdGeom.Subset.Define(stage, mesh.GetPath().AppendChild('H012_' + name))
            s.CreateElementTypeAttr('face')
            s.CreateFamilyNameAttr('materialBind')
            s.CreateIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(indices, dtype=np.int32)))
            UsdGeom.Subset.SetFamilyType(mesh, 'materialBind', UsdGeom.Tokens.nonOverlapping)
            UsdShade.MaterialBindingAPI.Apply(s.GetPrim()).Bind(material(palette_name, palette_name))

        for p in list(stage.Traverse()):
            if not p.IsA(UsdGeom.Mesh):
                continue
            img = UsdGeom.Imageable(p)
            if img.ComputePurpose() not in ('default', 'render') or img.ComputeVisibility() == 'invisible':
                continue
            owner = p
            while owner and not owner.HasAPI(UsdPhysics.RigidBodyAPI):
                owner = owner.GetParent()
            body = owner.GetName()
            mesh = UsdGeom.Mesh(p)
            vertices = np.asarray(mesh.GetPointsAttr().Get())
            # 以下分区只生成材质索引；原顶点、面、法线和碰撞均不写回。
            m = np.asarray(cache.GetLocalToWorldTransform(p) * cache.GetLocalToWorldTransform(owner).GetInverse())
            local = vertices @ m[:3, :3] + m[3, :3]
            indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
            centers = local[indices].mean(1)
            selected = None
            if '_gripper_' in body:
                # 用户实物纠正：电机本体是白壳，只有两侧活动指机构为黑色。
                selected = ('white_shell' if body.endswith('_gripper_base_link') else
                            'finger_pad' if body.endswith('_pad_link') else 'finger')
            elif re.fullmatch('[YZ][B1-6]', body):
                # 腕相机和腕壳在同一CAD网格内，按用户说明统一白色，不再分出暗色相机区。
                selected = 'white_shell' if body in ('Y6', 'Z6') else 'arm'
            elif body.startswith('CL'):
                selected = 'rubber'
                # 外侧轮毂为灰色；轮胎花纹保留橡胶色。
                radius = np.linalg.norm(centers[:, [0, 2]], axis=1)
                outside = np.abs(centers[:, 1]) > .078
                subset(mesh, 'Hub', np.flatnonzero(outside & (radius < .116)), 'chassis')
            elif body.startswith('ZX'):
                selected = 'chassis'
            elif body in ('TB', 'XBXJ'):
                selected = 'camera'
            elif body == 'SJ':
                selected = 'metal'
            elif body in ('XB', 'TBFY', 'base_link'):
                kind = {'XB': 'chest', 'TBFY': 'head', 'base_link': 'base'}[body]
                w = np.asarray(cache.GetLocalToWorldTransform(p))
                world = vertices @ w[:3, :3] + w[3, :3]
                if body == 'base_link':
                    # 一张UV图按z覆盖底盘；高立柱另用材质子集共享第二张UV。
                    uv = np.column_stack(((world[:, 1] + .31) / .62, (world[:, 2] + .247) / .49))
                    tower = centers[:, 2] > .26
                    tower_faces = np.flatnonzero(tower)
                    s = UsdGeom.Subset.Define(stage, p.GetPath().AppendChild('H012_Tower'))
                    s.CreateElementTypeAttr('face'); s.CreateFamilyNameAttr('materialBind')
                    s.CreateIndicesAttr(Vt.IntArray.FromNumpy(tower_faces.astype(np.int32)))
                    UsdGeom.Subset.SetFamilyType(mesh, 'materialBind', UsdGeom.Tokens.nonOverlapping)
                    UsdShade.MaterialBindingAPI.Apply(s.GetPrim()).Bind(material('paint_tower', 'body', 'tower'))
                    # 塔与底盘顶点并不相接，但按面UV避免共享顶点边界问题。
                    face_uv = uv[indices].copy()
                    tower_uv = np.column_stack(((world[:, 1] + .07) / .14, world[:, 2] / 1.17))
                    face_uv[tower] = tower_uv[indices[tower]]
                    uv_data = face_uv.reshape(-1, 2)
                    interpolation = UsdGeom.Tokens.faceVarying
                else:
                    minimum, maximum = world.min(0), world.max(0)
                    uv_data = np.column_stack(((world[:, 1] - minimum[1]) / (maximum[1] - minimum[1]),
                                               (world[:, 2] - minimum[2]) / (maximum[2] - minimum[2])))
                    interpolation = UsdGeom.Tokens.vertex
                UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('h012_st', Sdf.ValueTypeNames.TexCoord2fArray,
                    interpolation).Set(Vt.Vec2fArray.FromNumpy(uv_data.astype(np.float32)))
                UsdShade.MaterialBindingAPI.Apply(p).Bind(material('paint_' + kind,
                    'chassis' if kind == 'base' else 'body', kind))
                selected = 'paint_' + kind
            else:
                selected = 'chassis'
            if not selected.startswith('paint_'):
                bind(p, selected)
            mapping.append({'mesh': str(p.GetPath()), 'body': body, 'material': selected})

        preserved = 0
        for path, original in before.items():
            p = stage.GetPrimAtPath(path)
            assert p and p.GetTypeName() == original['type']
            assert set(original['api']).issubset(p.GetAppliedSchemas())
            for name, old in original['attributes'].items():
                a = p.GetAttribute(name)
                now = (digest(a.Get()), [digest(a.Get(t)) for t in a.GetTimeSamples()])
                assert now == old, (path, name)
                preserved += 1
            for name, targets in original['relations'].items():
                if name == 'material:binding' and path in {x['mesh'] for x in mapping}:
                    continue
                assert list(map(str, p.GetRelationship(name).GetTargets())) == targets, (path, name)
        dest = out / old_meta['file'].replace('_ctag2f120', '_h012_ctag2f120')
        stage.GetRootLayer().Export(str(dest), args={'format': 'usdc'})
        disk = Usd.Stage.Open(Sdf.Layer.OpenAsAnonymous(str(dest)))
        assert len([p for p in disk.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]) == old_meta['rigid_bodies']
        result['models'][key] = {**old_meta, 'file': dest.name,
            'sha256': hashlib.sha256(dest.read_bytes()).hexdigest(),
            'source_sha256': old_meta['sha256'], 'preserved_original_attributes': preserved,
            'visual_meshes': mapping, 'physics_and_geometry_unchanged': True}
    (out / 'material_manifest.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
    return result
