"""压力容器、管架、试验装置、货架和物流工位的独立模型。"""

import math

import numpy as np
from pxr import UsdGeom

from power_eval.factory.conveyor import roller_line
from power_eval.factory.scene import sign


def tube(h, path, vertices, r, material, corner=0.22):
    pts = np.asarray(vertices, dtype=float)
    pathpts = [pts[0]]
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        left = a - b
        right = c - b
        dist = min(corner, np.linalg.norm(left) * 0.44, np.linalg.norm(right) * 0.44)
        e = b + left * dist / np.linalg.norm(left)
        f = b + right * dist / np.linalg.norm(right)
        for t in np.linspace(0, 1, 9):
            pathpts.append((1 - t) ** 2 * e + 2 * t * (1 - t) * b + t * t * f)
    pathpts.append(pts[-1])
    p = np.asarray(pathpts)
    tangent = np.gradient(p, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    # 平行输运截面使连续弯头不扭曲。
    basis = np.eye(3)[np.argmin(abs(tangent[0]))]
    verts = []
    norms = []
    faces = []
    n = 20
    for i, (center, axis) in enumerate(zip(p, tangent)):
        basis = basis - axis * np.dot(axis, basis)
        basis /= np.linalg.norm(basis)
        side = np.cross(axis, basis)
        for j, angle in enumerate(np.arange(n) * 2 * np.pi / n):
            normal = math.cos(angle) * basis + math.sin(angle) * side
            verts.append((center + r * normal).tolist())
            norms.append(normal.tolist())
            if i:
                faces.extend(
                    [(i - 1) * n + j, (i - 1) * n + (j + 1) % n, i * n + (j + 1) % n, i * n + j]
                )
    mesh = UsdGeom.Mesh.Define(h.stage, path)
    mesh.CreatePointsAttr(verts)
    mesh.CreateFaceVertexCountsAttr([4] * ((len(p) - 1) * n))
    mesh.CreateFaceVertexIndicesAttr(faces)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateNormalsAttr(norms)
    mesh.SetNormalsInterpolation("vertex")
    mesh.CreateDoubleSidedAttr(True)
    return h.paint(mesh, material)


def ring(h, path, center, major, minor, finish, axis="z"):
    # 圆环保留真实中空，避免把手轮或均压环做成圆盘。
    na, nb = 44, 12
    verts = []
    normals = []
    ids = []
    for i in range(na):
        a = i * 2 * math.pi / na
        for j in range(nb):
            b = j * 2 * math.pi / nb
            radial = np.array([math.cos(a), math.sin(a), 0])
            normal = math.cos(b) * radial + [0, 0, math.sin(b)]
            pt = major * radial + minor * normal
            if axis == "x":
                pt = pt[[2, 0, 1]]
                normal = normal[[2, 0, 1]]
            if axis == "y":
                pt = pt[[1, 2, 0]]
                normal = normal[[1, 2, 0]]
            verts.append((pt + center).tolist())
            normals.append(normal.tolist())
            ids.extend(
                [
                    i * nb + j,
                    ((i + 1) % na) * nb + j,
                    ((i + 1) % na) * nb + (j + 1) % nb,
                    i * nb + (j + 1) % nb,
                ]
            )
    mesh = UsdGeom.Mesh.Define(h.stage, path)
    mesh.CreatePointsAttr(verts)
    mesh.CreateFaceVertexCountsAttr([4] * (na * nb))
    mesh.CreateFaceVertexIndicesAttr(ids)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateNormalsAttr(normals)
    mesh.SetNormalsInterpolation("vertex")
    return h.paint(mesh, finish)


def tank(
    h, name, xy, length, radius, *, yaw=0, vertical=False, finish="shell", base="teal", tag="工艺储罐"
):
    g = h.group(name, tag, "工艺容器", xy, yaw)
    r = radius
    l = length
    if vertical:
        z = 0.52
        h.rod(g + "/Body", (0, 0, z), (0, 0, z + l), r, finish)
        for j, k in enumerate((z, z + l)):
            h.oval(g + f"/Head{j}", (0, 0, k), (r, r, r * 0.36), finish)
        for i, q in enumerate(np.arange(z + 0.5, z + l, 0.8)):
            ring(h, g + f"/Weld{i}", [0, 0, q], r, 0.014, "zinc")
        for i, angle in enumerate(np.arange(4) * math.pi / 2 + math.pi / 4):
            x, y = r * 0.77 * math.cos(angle), r * 0.77 * math.sin(angle)
            h.box(g + f"/Foot{i}", (x, y, 0.10), (0.42, 0.42, 0.20), "concrete")
            h.beam(g + f"/Leg{i}", (x, y, 0.18), (x, y, z + 0.22), 0.12, 0.14, base)
        h.rod(g + "/Manway", (0, 0, z + l + 0.10), (0, 0, z + l + r * 0.38), r * 0.27, "zinc")
        h.rod(
            g + "/Cap", (0, 0, z + l + r * 0.37), (0, 0, z + l + r * 0.37 + 0.035), r * 0.33, "steel"
        )
        for x in (-0.19, 0.19):
            h.rod(
                g + ("/LadderLeft" if x < 0 else "/LadderRight"),
                (x, -r - 0.13, 0.34),
                (x, -r - 0.13, z + l + 0.20),
                0.025,
                "zinc",
            )
        for i, q in enumerate(np.arange(0.47, z + l + 0.13, 0.31)):
            h.rod(g + f"/Rung{i}", (-0.19, -r - 0.13, q), (0.19, -r - 0.13, q), 0.019, "zinc")
        tube(
            h,
            g + "/Outlet",
            [(r, 0, z + 0.38), (r + 0.43, 0, z + 0.38), (r + 0.43, 0, 0.32), (r + 0.43, 0.61, 0.32)],
            0.075,
            "zinc",
        )
        h.block(g, (-r, -r - 0.16, 0), (r + 0.14, r, z + l + r * 0.35))
    else:
        z = r + 0.65
        h.rod(g + "/Body", (-l / 2, 0, z), (l / 2, 0, z), r, finish)
        for j, side in enumerate((-1, 1)):
            h.oval(g + f"/DishedHead{j}", (side * l / 2, 0, z), (r * 0.44, r, r), finish)
            ring(h, g + f"/HeadSeam{j}", [side * l / 2, 0, z], r, 0.018, "zinc", "x")
            x = side * l * 0.31
            h.box(g + f"/Plinth{j}", (x, 0, 0.21), (0.51, r * 1.65, 0.42), base, collision=True)
            h.box(g + f"/Saddle{j}", (x, 0, 0.51), (0.31, r * 1.38, 0.56), "steel")
        for i, x in enumerate(np.arange(-l / 2 + 0.90, l / 2 - 0.18, 1.16)):
            ring(h, g + f"/ShellSeam{i}", [x, 0, z], r, 0.011, "zinc", "x")
        for j, x in enumerate((-0.28 * l, 0.22 * l)):
            h.rod(g + f"/Neck{j}", (x, 0, z + r - 0.05), (x, 0, z + r + 0.18), 0.12, "zinc")
            h.rod(g + f"/Nozzle{j}", (x, 0, z + r + 0.15), (x, 0, z + r + 0.19), 0.18, "graphite")
        tube(
            h,
            g + "/Drain",
            [(l * 0.22, -r * 0.02, z - r + 0.1), (l * 0.22, 0, 0.32), (l * 0.22, -r - 0.27, 0.32)],
            0.072,
            "zinc",
        )
        tip = -l / 2 - r * 0.44
        number = sum(item["category"] == "工艺容器" for item in h.items)
        sign(
            h.stage,
            h.out,
            f"Vessel{number:02d}",
            "工艺储罐",
            f"TK-{100 + number}   /   PROCESS",
            (tip - 0.010, 0.12 * r, z + 0.29 * r),
            r * 0.90,
            r * 0.30,
            parent=g,
            background="#214d83",
        )
        tube(
            h,
            g + "/GaugeStem",
            [
                (tip + 0.10, -0.34 * r, z - 0.19 * r),
                (tip - 0.16, -0.34 * r, z - 0.19 * r),
                (tip - 0.16, -0.34 * r, z - 0.045 * r),
            ],
            0.023,
            "zinc",
            0.045,
        )
        h.rod(
            g + "/GaugeCase",
            (tip - 0.125, -0.34 * r, z + 0.025 * r),
            (tip - 0.201, -0.34 * r, z + 0.025 * r),
            0.107,
            "graphite",
        )
        h.rod(
            g + "/Dial",
            (tip - 0.196, -0.34 * r, z + 0.025 * r),
            (tip - 0.205, -0.34 * r, z + 0.025 * r),
            0.092,
            "ivory",
        )
        h.beam(
            g + "/Needle",
            (tip - 0.209, -0.34 * r, z + 0.025 * r),
            (tip - 0.209, -0.34 * r - 0.040, z + 0.025 * r + 0.052),
            0.008,
            0.008,
            "red",
        )
        h.block(g, (-l / 2 - r * 0.44, -r, 0), (l / 2 + r * 0.44, r, z + r))
    return g


def pipeway(h, name, xy, length, width, height, yaw=0, *, count=4, steel="steel", frames=None):
    g = h.group(name, "架空管廊", "管廊", xy, yaw)
    spans = (
        frames
        if frames is not None
        else np.linspace(-length / 2 + 0.35, length / 2 - 0.35, max(2, math.ceil(length / 5.5) + 1))
    )
    for i, x in enumerate(spans):
        for j, y in enumerate((-width / 2, width / 2)):
            h.box(
                g + f"/Portal{i}/Foot{j}", (x, y, 0.11), (0.49, 0.49, 0.22), "concrete", collision=True
            )
            h.box(
                g + f"/Portal{i}/Post{j}",
                (x, y, height / 2),
                (0.15, 0.18, height),
                steel,
                collision=True,
            )
            h.beam(
                g + f"/Portal{i}/Knee{j}",
                (x, y, height - 0.49),
                (x, y - (0.40 if y > 0 else -0.40), height - 0.08),
                0.08,
                0.10,
                steel,
            )
        h.box(g + f"/Portal{i}/Crossarm", (x, 0, height - 0.09), (0.17, width + 0.25, 0.18), steel)
    for j, y in enumerate(np.linspace(-width * 0.37, width * 0.37, count)):
        r = (0.15, 0.11, 0.085, 0.125, 0.07)[j % 5]
        tube(
            h,
            g + f"/Pipe{j}",
            [(-length / 2, y, height + r), (length / 2, y, height + r)],
            r,
            "teal" if j == count - 1 else "zinc",
        )
        for i, x in enumerate(np.arange(-length / 2 + 0.8, length / 2, 3.8)):
            ring(h, g + f"/Sleeve{j}_{i}", [x, y, height + r], r + 0.012, 0.022, "steel", "x")
    return g


def pump(h, name, xy, yaw=0):
    g = h.group(name, "循环泵与阀组", "机泵", xy, yaw)
    h.box(g + "/Pad", (0, 0, 0.11), (2.34, 1.55, 0.22), "concrete", collision=True)
    h.asset(g + "/Skid", "pump_skid", (-0.16, 0.10, 0.22), 0, True)
    h.asset(g + "/Branch", "branch_valve", (0.69, 0.0, 0.22))
    return g


def rack(h, name, xy, bays=2, yaw=0, variant=0):
    g = h.group(name, "托盘货架", "货架", xy, yaw)
    frame = "SM_RackFrame_03.usd"
    shelf = "SM_RackShelf_01.usd"
    pallet = "SM_PaletteA_02.usd"
    base = -(bays * 4) / 2
    for i in range(bays + 1):
        h.asset(g + f"/Frame{i}", frame, (base + 4 * i, 0, 0))
    shelves = (0.12, 1.37, 2.60)
    boxes = (
        "SM_CardBoxA_02.usd",
        "SM_CratePlastic_A_01.usd",
        "SM_CardBoxA_01.usd",
        "SM_CratePlastic_C_01.usd",
    )
    for i in range(bays):
        x = base + 2 + i * 4
        for j, level in enumerate(shelves):
            ss = (x, 0, level)
            h.asset(g + f"/Bay{i}/Shelf{j}", shelf, ss)
            for k, off in enumerate((-1.22, 0, 1.22)):
                if (i + 3 * j + k + variant) % 9 == 0:
                    continue
                pos = x + off
                pz = h.top(shelf, ss, [(off - 0.34, -0.24), (off + 0.34, 0.24), (off, 0.0)])
                h.asset(g + f"/Bay{i}/Load{j}_{k}/Pallet", pallet, (pos, 0, pz))
                key = boxes[(variant + j + i + k) % len(boxes)]
                z = h.top(pallet, (pos, 0, pz), [(-0.29, -0.20), (0.29, 0.20), (0.0, 0.0)])
                h.asset(g + f"/Bay{i}/Load{j}_{k}/Goods", key, (pos, 0, z))
                h.supports.append(
                    {
                        "group": name,
                        "shelf_z": round(pz, 5),
                        "cargo_z": round(z, 5),
                        "support": "货架网格→托盘上表面→货物底部",
                    }
                )
    h.block(g, (base - 0.08, -0.56, 0), (-base + 0.08, 0.56, 2.99))
    return g


def dock(h, name, xy, kind, yaw=0):
    g = h.group(
        name,
        {
            "packing_table.usd": "打包工作台",
            "vehicle_forklift_orange_a01": "叉车",
            "palletJack_lowProfile_a01": "手动托盘车",
            "equipment_airCompressor_a01": "空气压缩机",
            "ibcTank_steel_stainless_a01": "周转吨桶",
            "pallet_holder.usd": "托盘转运架",
        }.get(kind, "周转设备"),
        "独立设备",
        xy,
        yaw,
    )
    h.asset(g + "/Equipment", kind, (0, 0, 0), 0, True)
    return g


def pallet_load(h, name, xy, variant=0):
    g = h.group(name, "待收发托盘", "周转物料", xy)
    pal = "SM_PaletteA_01.usd"
    h.asset(g + "/Pallet", pal, (0, 0, 0), 0, True)
    z = h.top(pal, (0, 0, 0), [(0, 0), (-0.33, -0.2), (0.33, 0.2)])
    if variant % 2:
        h.asset(g + "/Carton", "SM_CardBoxA_02.usd", (0, 0, z), 0, True)
    else:
        for i, x in enumerate((-0.24, 0.24)):
            h.asset(g + f"/Tote{i}", "SM_CratePlastic_B_01.usd", (x, 0, z), 0, True)
    return g


def rollers(h, name, xy):
    g = h.group(name, "滚筒输送段", "输送设备", xy)
    rows = roller_line(h.parts)
    dx = rows[0]["origin_m"][0]
    dy = rows[0]["origin_m"][1]
    for i, row in enumerate(rows):
        xyz = np.array(row["placement_m"]) - [dx, dy, 0]
        h.asset(g + f"/Belt{i}", row["asset"], xyz.tolist(), 0, True)
    for i in (0, 1):
        join = np.subtract(rows[i]["exit_m"], rows[i + 1]["origin_m"])
        if np.linalg.norm(join) > 1e-5:
            raise ValueError("滚筒接头间隙")
    return g
