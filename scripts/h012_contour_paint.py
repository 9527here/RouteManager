"""沿CAD壳体实际边界涂红；纹理按每个原三角面烘焙，不切割几何。"""
import json
from pathlib import Path


def _component_mesh(data, component):
    import numpy as np
    face_indices = np.flatnonzero(data['face_component'] == component)
    triangles = data['vertices'][data['faces'][face_indices]]
    vertices, inverse = np.unique(np.round(triangles.reshape(-1, 3), 6), axis=0, return_inverse=True)
    faces = inverse.reshape(-1, 3)
    normal = np.cross(vertices[faces[:, 1]]-vertices[faces[:, 0]], vertices[faces[:, 2]]-vertices[faces[:, 0]])
    area = np.linalg.norm(normal, axis=1)*.5
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-15)
    return face_indices, vertices, faces, normal, area


def _largest_edge_loop(vertices, edges, axes=(0, 2)):
    import numpy as np
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    assert len(edges), '未找到壳体轮廓边'
    graph = coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])), shape=(len(vertices), len(vertices))).tocsr()
    _, labels = connected_components(graph, directed=False)
    groups = []
    for label in np.unique(labels[edges[:, 0]]):
        selected = edges[labels[edges[:, 0]] == label]
        length = np.linalg.norm(vertices[selected[:, 1]]-vertices[selected[:, 0]], axis=1).sum()
        span = np.ptp(vertices[selected].reshape(-1, 3), axis=0)
        groups.append((float(span[axes[0]]*span[axes[1]]), length, selected))
    _, length, selected = max(groups, key=lambda x: (x[0], x[1]))
    return length, selected


def _cap_rims(vertices, faces, normal, area, inset):
    import numpy as np
    import cv2
    from PIL import Image, ImageDraw
    from scipy.ndimage import binary_fill_holes, distance_transform_edt
    # STL薄壳可能存在T形连接；以完整三角面投影的外轮廓排除内部网格边。
    # 再向真实曲面求交，得到三维CAD轮廓，后续颜料距离在三维表面中计算。
    triangles = vertices[faces]; projected = triangles[:, :, [0, 2]]
    minimum = projected.reshape(-1, 2).min(0); span = np.ptp(projected.reshape(-1, 2), axis=0)
    step = max(span)/1400.; size = np.ceil(span/step).astype(int)+9
    mask_image = Image.new('L', tuple(size), 0); draw = ImageDraw.Draw(mask_image)
    for triangle in projected:
        pixels = (triangle-minimum)/step+4
        draw.polygon([tuple(p) for p in pixels], fill=255)
    mask = binary_fill_holes(np.asarray(mask_image) > 0)
    distance = distance_transform_edt(mask)*step
    contours, _ = cv2.findContours((distance >= inset).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    assert contours, '未取得壳体外轮廓'
    contour = max(contours, key=cv2.contourArea).reshape(-1, 2)
    queries = (contour-4)*step+minimum
    a = projected[:, 1]-projected[:, 0]; b = projected[:, 2]-projected[:, 0]
    determinant = a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]
    valid_plane = np.abs(determinant) > 1e-14
    denom = np.where(valid_plane, determinant, 1.)
    sides = {-1: [], 1: []}
    for q in queries:
        c = q-projected[:, 0]
        u = (c[:, 0]*b[:, 1]-c[:, 1]*b[:, 0])/denom
        v = (a[:, 0]*c[:, 1]-a[:, 1]*c[:, 0])/denom
        valid = valid_plane & (u >= -1e-5) & (v >= -1e-5) & (u+v <= 1.00001)
        if not np.any(valid): continue
        y = triangles[:, 0, 1]+u*(triangles[:, 1, 1]-triangles[:, 0, 1])+v*(triangles[:, 2, 1]-triangles[:, 0, 1])
        sides[-1].append([q[0], float(y[valid].min()), q[1]])
        sides[1].append([q[0], float(y[valid].max()), q[1]])
    segments = []; details = []
    for side, values in sides.items():
        p = np.array(values); assert len(p) > 20
        s = np.stack([p, np.roll(p, -1, axis=0)], axis=1)
        segments.append(s)
        details.append({'side': side, 'method': 'CAD三角面真实外轮廓与侧曲面求交',
            'outline_inset_m': inset, 'perimeter_m': float(np.linalg.norm(s[:, 1]-s[:, 0], axis=1).sum()),
            'bbox': [p.min(0).tolist(), p.max(0).tolist()], 'edges': len(s)})
    return np.concatenate(segments), details


def _chassis_rim(vertices, faces, normal):
    import numpy as np
    # 底盘红腰线取实际外壳截面：各转角的位置由真实三角面决定。
    height = .108; segments = []
    for triangle in vertices[faces]:
        intersections = []
        for a, b in ((triangle[0], triangle[1]), (triangle[1], triangle[2]), (triangle[2], triangle[0])):
            if (a[2]-height)*(b[2]-height) < 0:
                intersections.append(a+(height-a[2])/(b[2]-a[2])*(b-a))
        if len(intersections) == 2: segments.append(intersections)
    segments = np.array(segments); assert len(segments) > 20
    points, inverse = np.unique(np.round(segments.reshape(-1, 3), 6), axis=0, return_inverse=True)
    length, edges = _largest_edge_loop(points, inverse.reshape(-1, 2), axes=(0, 1))
    selected = points[edges]
    return selected, [{'z_m': height, 'length_m': float(length),
        'bbox': [selected.reshape(-1, 3).min(0).tolist(), selected.reshape(-1, 3).max(0).tolist()]}], height


def prepare(directory):
    import numpy as np
    from PIL import Image
    from scipy.spatial import cKDTree
    out = Path(directory); texture_dir = out/'contour_textures'; texture_dir.mkdir(exist_ok=True)
    definitions = [('chest', 'XB', 0, .012, .009, '#686B6E'),
                   ('head', 'TBFY', 1, .007, .004, '#686B6E'),
                   ('tower', 'base_link', 142, .002, .006, '#686B6E'),
                   ('chassis', 'base_link', 0, .004, 0., '#7A7D80')]
    manifest = {'method': '壳体实际面片边界/折边的三维距离，逐原三角面烘焙；无矩形投影色带', 'parts': {}}
    for name, body, component, width, inset, gray in definitions:
        data = np.load(out/(body+'_components.npz'))
        ids, vertices, faces, normals, area = _component_mesh(data, component)
        if name == 'chassis':
            segments, details, level = _chassis_rim(vertices, faces, normals)
        else:
            segments, details = _cap_rims(vertices, faces, normals, area, inset); level = None
        samples = []
        for a, b in segments:
            count = max(2, int(np.ceil(np.linalg.norm(b-a)/.0007))+1)
            samples.append(a[None]+np.linspace(0, 1, count)[:, None]*(b-a)[None])
        tree = cKDTree(np.concatenate(samples))
        original_triangles = data['vertices'][data['faces'][ids]]
        longest = np.maximum.reduce([np.linalg.norm(original_triangles[:, a]-original_triangles[:, b], axis=1)
                                     for a, b in ((0, 1), (1, 2), (2, 0))])
        cells = np.clip(2.**np.ceil(np.log2(longest/.0012+4)), 16, 512).astype(int)
        width_px = 2048; placements = {}; x = y = row_height = 0
        for index in np.argsort(cells)[::-1]:
            cell = int(cells[index])
            if x+cell > width_px: x = 0; y += row_height; row_height = 0
            placements[int(index)] = (x, y, cell); x += cell; row_height = max(row_height, cell)
        height_px = y+row_height
        image = np.empty((height_px, width_px, 3), np.uint8)
        gray_rgb = np.array([int(gray[i:i+2], 16) for i in (1, 3, 5)], np.uint8)
        image[:] = gray_rgb
        roughness = np.full((height_px, width_px), round(.43*255), np.uint8)
        coat = np.full((height_px, width_px), round(.12*255), np.uint8)
        # 2像素边缘留白用同一面的延拓色填充，避免过滤时出现接缝。
        st = np.empty((len(faces), 3, 2), np.float32); red_texels = 0
        bary_cache = {}
        for i, triangle in enumerate(original_triangles):
            x, y, cell = placements[i]
            if cell not in bary_cache:
                yy, xx = np.meshgrid(np.arange(cell)+.5, np.arange(cell)+.5, indexing='ij')
                u = np.clip((xx-2)/(cell-4), 0, 1); v = np.clip((yy-2)/(cell-4), 0, 1)
                total = np.maximum(u+v, 1.); u /= total; v /= total; bary_cache[cell] = u, v
            u, v = bary_cache[cell]
            points = triangle[0]+u[:, :, None]*(triangle[1]-triangle[0])+v[:, :, None]*(triangle[2]-triangle[0])
            distance = tree.query(points.reshape(-1, 3), workers=1)[0].reshape(cell, cell)
            red = distance < width
            red_texels += int(red.sum())
            tile = image[y:y+cell, x:x+cell]; tile[:] = gray_rgb; tile[red] = (227, 35, 38)
            roughness[y:y+cell, x:x+cell][red] = round(.19*255)
            coat[y:y+cell, x:x+cell][red] = round(.65*255)
            pixels = np.array([[x+2, y+2], [x+cell-2, y+2], [x+2, y+cell-2]])
            st[i, :, 0] = pixels[:, 0]/width_px; st[i, :, 1] = 1.-pixels[:, 1]/height_px
        files = {}
        for channel, a in [('color', image), ('roughness', roughness), ('coat', coat)]:
            p = texture_dir/(name+'_'+channel+'.png'); Image.fromarray(a).save(p); files[channel] = str(p.resolve())
        uv_file = texture_dir/(name+'_uv.npz'); np.savez_compressed(uv_file, face_indices=ids, st=st, edges=segments)
        manifest['parts'][name] = {'body': body, 'component': component, 'width_m': width, 'inset_m': inset,
            'rim_details': details, 'chosen_level_m': level, 'files': files, 'uv_file': str(uv_file.resolve()),
            'faces': len(faces), 'atlas_size': [width_px, height_px], 'red_texels': red_texels}
        (out/'contour_paint.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
        print('CONTOUR PAINT', name, len(faces), details, flush=True)
    return manifest


def apply(executor, directory):
    """把沿真实边界制作的颜料层挂到暂停的服务，不保存模型文件。"""
    import hashlib
    import numpy as np
    import omni.usd
    from pxr import Sdf, Usd, UsdGeom, UsdShade, UsdPhysics, Vt, Gf
    out = Path(directory); manifest = json.loads((out/'contour_paint.json').read_text())
    stage = omni.usd.get_context().get_stage(); assert not executor.world.is_playing()
    root = stage.GetPrimAtPath('/World/H012Preview'); assert root
    stage.SetEditTarget(stage.GetSessionLayer())

    def physical_signature():
        h = hashlib.sha256(); count = 0
        for p in Usd.PrimRange(root):
            if p.IsA(UsdGeom.Subset) or p.IsA(UsdShade.Material) or p.IsA(UsdShade.Shader): continue
            for a in p.GetAttributes():
                n = a.GetName()
                if not (n.startswith(('physics:', 'physx', 'newton:', 'drive:', 'state:', 'xformOp')) or n in (
                    'points', 'normals', 'faceVertexCounts', 'faceVertexIndices', 'extent', 'subdivisionScheme',
                    'primvars:normal', 'primvars:normals')): continue
                value = a.Get(); arr = np.asarray(value)
                h.update((str(p.GetPath())+'|'+n+'|'+str(a.GetTypeName())).encode())
                h.update(arr.tobytes() if arr.dtype.kind not in 'OUS' else repr(value).encode()); count += 1
        return {'sha256': h.hexdigest(), 'attributes': count}

    before = physical_signature(); scope = str(root.GetPath())+'/ContourPaintMaterials'
    stage.DefinePrim(scope, 'Scope'); materials = {}
    for name, part in manifest['parts'].items():
        mat = UsdShade.Material.Define(stage, scope+'/'+name)
        surface = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild('Surface'))
        surface.CreateIdAttr('UsdPreviewSurface')
        surface.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(.03)
        surface.CreateInput('clearcoatRoughness', Sdf.ValueTypeNames.Float).Set(.12)
        mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')
        uv = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild('UV'))
        uv.CreateIdAttr('UsdPrimvarReader_float2'); uv.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('contour_st')
        for channel, field, kind in [('color', 'diffuseColor', Sdf.ValueTypeNames.Color3f),
                                      ('roughness', 'roughness', Sdf.ValueTypeNames.Float),
                                      ('coat', 'clearcoat', Sdf.ValueTypeNames.Float)]:
            texture = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild(channel))
            texture.CreateIdAttr('UsdUVTexture')
            texture.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(part['files'][channel]))
            texture.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB' if channel == 'color' else 'raw')
            texture.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('clamp')
            texture.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('clamp')
            texture.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), 'result')
            surface.CreateInput(field, kind).ConnectToSource(texture.ConnectableAPI(), 'rgb' if channel == 'color' else 'r')
        materials['contour_'+name] = mat

    report = {}
    for body in ('XB', 'TBFY', 'base_link'):
        inventory = json.loads((out/'components.json').read_text())[body]
        mesh = UsdGeom.Mesh(stage.GetPrimAtPath(inventory['mesh']))
        data = np.load(out/(body+'_components.npz'))
        assert np.array_equal(np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3), data['faces'])
        count = len(data['faces']); labels = np.full(count, 'chassis' if body == 'base_link' else 'body', dtype=object)
        components = data['face_component']; uv = np.zeros((count, 3, 2), np.float32)
        if body == 'XB': labels[np.isin(components, (1, 2, 3, 4, 5))] = 'dark_trim'
        elif body == 'TBFY':
            labels[np.isin(components, (32, 33, 34))] = 'dark_trim'
            labels[np.isin(components, (65, 62, 106, 13, 18, 0))] = 'camera'
        else:
            labels[np.isin(components, (34, 101, 193))] = 'dark_trim'
            labels[components == 206] = 'metal'
        for name, part in manifest['parts'].items():
            if part['body'] != body: continue
            atlas = np.load(part['uv_file']); ids = atlas['face_indices']
            assert np.all(components[ids] == part['component'])
            labels[ids] = 'contour_'+name; uv[ids] = atlas['st']
        for child in UsdGeom.Subset.GetGeomSubsets(mesh, 'face', 'materialBind'): child.GetPrim().SetActive(False)
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('contour_st', Sdf.ValueTypeNames.TexCoord2fArray,
            UsdGeom.Tokens.faceVarying).Set(Vt.Vec2fArray.FromNumpy(uv.reshape(-1, 2)))
        for name in np.unique(labels):
            part = UsdGeom.Subset.Define(stage, mesh.GetPath().AppendChild('ContourPaint_'+name))
            part.GetPrim().SetActive(True)
            part.CreateElementTypeAttr('face'); part.CreateFamilyNameAttr('materialBind')
            part.CreateIndicesAttr(Vt.IntArray.FromNumpy(np.flatnonzero(labels == name).astype(np.int32)))
            mat = materials.get(name) or UsdShade.Material(stage.GetPrimAtPath(str(root.GetPath())+'/SideLookdevMaterials/'+name))
            assert mat, name
            UsdShade.MaterialBindingAPI.Apply(part.GetPrim()).Bind(mat)
        UsdGeom.Subset.SetFamilyType(mesh, 'materialBind', UsdGeom.Tokens.partition)
        report[body] = {'mesh': str(mesh.GetPath()), 'faces': count,
                        'materials': {str(k): int((labels == k).sum()) for k in np.unique(labels)}}
    after = physical_signature(); assert after == before
    executor._h012_contour_paint = {'before': before, 'after': after, 'meshes': report, 'manifest': manifest}
    (out/'contour_validation.json').write_text(json.dumps(executor._h012_contour_paint, ensure_ascii=False, indent=2))
    executor._h012_preview_view_pending = '胸部近景'
    return report
