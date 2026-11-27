"""给公开的 Poly Haven 园林模型制作视口 LOD。保留分材质、UV 和原版切换。"""

import numpy as np
from pxr import Sdf, Usd, UsdGeom, Vt


def lightweight_tree(model, source, source_root, occurrence):
    src = next(p for p in source.Traverse() if p.IsA(UsdGeom.Mesh))
    orig = UsdGeom.Mesh(src)
    path = src.GetPath().ReplacePrefix(source_root.GetPath(), occurrence.GetPath())
    mesh = UsdGeom.Mesh.Get(model, path)
    p = np.asarray(orig.GetPointsAttr().Get())
    counts = np.asarray(orig.GetFaceVertexCountsAttr().Get())
    indices = np.asarray(orig.GetFaceVertexIndicesAttr().Get())
    start = np.cumsum(counts, dtype=np.int64) - counts
    face = []
    corner = []
    for j in range(1, int(counts.max()) - 1):
        valid = np.flatnonzero(counts > j + 1)
        o = start[valid]
        face.append(valid)
        corner.append(np.column_stack((o, o + j, o + j + 1)))
    face = np.concatenate(face)
    corner = np.concatenate(corner)
    grid = np.floor((p - p.min(0)) / 0.038).astype("int64")
    key = (grid[:, 0] * (grid[:, 1].max() + 1) + grid[:, 1]) * (grid[:, 2].max() + 1) + grid[:, 2]
    _, cluster = np.unique(key, return_inverse=True)
    mass = np.bincount(cluster)
    xyz = np.column_stack([np.bincount(cluster, weights=p[:, j]) / mass for j in range(3)]).astype("f")
    tris = cluster[indices[corner]]
    norm = np.cross(xyz[tris[:, 1]] - xyz[tris[:, 0]], xyz[tris[:, 2]] - xyz[tris[:, 0]])
    area = np.linalg.norm(norm, axis=1)
    valid = np.flatnonzero(area > 1.0e-7)
    subsets = [UsdGeom.Subset(x) for x in src.GetChildren() if x.IsA(UsdGeom.Subset)]
    mat = np.zeros(len(counts), dtype=int)
    for i, sub in enumerate(subsets):
        mat[np.asarray(sub.GetIndicesAttr().Get())] = i
    identity = np.column_stack((np.sort(tris[valid], axis=1), mat[face[valid]]))
    _, first = np.unique(identity, axis=0, return_index=True)
    valid = valid[np.sort(first)]
    face, corner, tris = face[valid], corner[valid], tris[valid]
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(xyz))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(tris.astype("i").reshape(-1)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tris), 3, "i")))
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy((norm[valid] / area[valid, None]).astype("f")))
    mesh.SetNormalsInterpolation("uniform")
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateExtentAttr([tuple(xyz.min(0).tolist()), tuple(xyz.max(0).tolist())])
    for pv in UsdGeom.PrimvarsAPI(orig).GetPrimvars():
        if not pv.GetAttr().HasAuthoredValueOpinion() or pv.GetInterpolation() == "constant":
            continue
        dst = UsdGeom.PrimvarsAPI(mesh).GetPrimvar(pv.GetPrimvarName())
        if pv.GetTypeName() not in (
            Sdf.ValueTypeNames.TexCoord2fArray,
            Sdf.ValueTypeNames.Float2Array,
        ):
            dst.GetAttr().Block()
            continue
        vals = np.asarray(pv.ComputeFlattened(Usd.TimeCode.Default()))
        ix = corner if pv.GetInterpolation() == "faceVarying" else indices[corner]
        uv = vals[ix].reshape(-1, 2).astype("f")
        dst.BlockIndices()
        dst.SetInterpolation("faceVarying")
        dst.Set(Vt.Vec2fArray.FromNumpy(uv))
    for i, sub in enumerate(subsets):
        out = UsdGeom.Subset.Get(
            model, sub.GetPath().ReplacePrefix(source_root.GetPath(), occurrence.GetPath())
        )
        out.CreateIndicesAttr(Vt.IntArray.FromNumpy(np.flatnonzero(mat[face] == i).astype("i")))
    return {
        "source_faces": len(counts),
        "viewport_triangles": len(tris),
        "viewport_vertices": len(xyz),
    }
