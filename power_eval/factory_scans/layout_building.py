"""可编辑的柱网、连续围护、屋架、检修平台和通行区。"""

import math

import numpy as np


def rail(h, p, a, b, *, height=1.05, color="yellow", foot=0.0):
    start, end = np.array(a), np.array(b)
    length = np.linalg.norm(end - start)
    for z in (0.48 * height, height):
        h.rod(p + ("/Top" if z == height else "/Middle"), (*a, foot + z), (*b, foot + z), 0.026, color)
    for i, t in enumerate(np.linspace(0, 1, math.ceil(length / 1.45) + 1)):
        xy = start + t * (end - start)
        h.rod(p + f"/Post{i}", (*xy, foot), (*xy, foot + height), 0.030, color)
        h.box(p + f"/Base{i}", (*xy, foot + 0.025), (0.15, 0.15, 0.05), "graphite")


def stair(h, p, xy, yaw=0, run=3.0, width=1.2, rise=1.9):
    g = h.group(p, "检修钢梯", "平台", xy, yaw)
    steps = max(4, math.ceil(rise / 0.18))
    for i in range(steps):
        x = (i + 0.5) * run / steps
        z = (i + 1) * rise / steps
        h.box(
            g + f"/Tread{i}",
            (x, 0, z - 0.024),
            (run / steps + 0.025, width, 0.048),
            "graphite",
            collision=True,
        )
        h.box(
            g + f"/Nosing{i}", (i * run / steps + 0.016, 0, z + 0.002), (0.035, width, 0.008), "yellow"
        )
    for j, y in enumerate((-width / 2, width / 2)):
        h.beam(g + f"/Stringer{j}", (0, y, 0.02), (run, y, rise - 0.06), 0.09, 0.12, "steel")
        h.rod(g + f"/Railing{j}", (0, y, 0.96), (run, y, rise + 0.96), 0.030, "yellow")
        for k, t in enumerate((0, 0.5, 1)):
            h.rod(
                g + f"/Support{j}_{k}",
                (t * run, y, t * rise),
                (t * run, y, t * rise + 0.96),
                0.029,
                "yellow",
            )
    return g


def gallery(h, name, xy, length, width, height=2.4, yaw=0):
    g = h.group(name, "检修平台", "平台", xy, yaw)
    h.box(g + "/Deck", (0, 0, height - 0.09), (length, width, 0.18), "graphite", collision=True)
    for i, x in enumerate(
        np.linspace(-length / 2 + 0.12, length / 2 - 0.12, max(2, math.ceil(length / 4) + 1))
    ):
        for j, y in enumerate((-width / 2 + 0.10, width / 2 - 0.10)):
            h.box(
                g + f"/Column{i}_{j}",
                (x, y, height / 2),
                (0.13, 0.13, height),
                "steel",
                collision=True,
            )
            h.box(g + f"/Foot{i}_{j}", (x, y, 0.055), (0.31, 0.31, 0.11), "concrete")
    for j, y in enumerate((-width / 2, width / 2)):
        rail(h, g + f"/Rail{j}", (-length / 2, y), (length / 2, y), foot=height)
    return g


def _window(h, p, x, w, d, sill, header):
    span = header - sill
    h.box(p + "/Glazing", (x, 0, sill + span / 2), (0.06, w, span), "glass")
    for n, t in enumerate(np.linspace(-w / 2, w / 2, max(2, round(w / 1.45) + 1))):
        h.box(p + f"/Mullion{n}", (x, t, (sill + header) / 2), (0.12, 0.077, span + 0.08), "steel")
    for n, z in enumerate((sill, (sill + header) * 0.5, header)):
        h.box(p + f"/Transom{n}", (x, 0, z), (0.13, w + 0.06, 0.072), "steel")


def boundary(h, name, xy, length, yaw, height, style):
    p = h.group("Shell/" + name, "厂房外围", "建筑围护", xy, yaw)
    # 门洞直接留在围护中，窗、侧柱和过梁共用同一条建筑边界。
    n = max(1, round(length / 5.8))
    span = length / n
    for i in range(n):
        y = -length / 2 + span * (i + 0.5)
        g = p + f"/Bay{i}"
        if style == "open":
            continue
        if style in ("door", "personnel") and i == n // 2:
            opening = min(span - 0.42, 1.22 if style == "personnel" else 3.8)
            top = min(height - 0.3, 2.28 if style == "personnel" else 3.45)
            for j, sg in enumerate((-1, 1)):
                edge = (span - opening) / 2
                h.box(
                    g + f"/Jamb{j}",
                    (0, y + sg * (opening / 2 + edge / 2), height / 2),
                    (0.23, edge, height),
                    "plaster",
                    collision=True,
                )
                h.box(
                    g + f"/Track{j}",
                    (0.045, y + sg * (opening / 2 - 0.035), top / 2),
                    (0.16, 0.10, top),
                    "steel",
                )
            h.box(
                g + "/Lintel",
                (0, y, (top + height) / 2),
                (0.23, opening, height - top),
                "plaster",
                collision=True,
            )
            if style == "personnel":
                h.box(
                    g + "/Door",
                    (0, y, top / 2),
                    (0.085, opening - 0.065, top - 0.04),
                    "shell",
                    collision=True,
                )
                h.box(g + "/Vision", (0.055, y, top * 0.71), (0.023, 0.48, 0.37), "glass")
                h.box(g + "/Pushbar", (0.075, y, 1.03), (0.085, opening * 0.66, 0.055), "steel")
            else:
                h.box(g + "/RolledDoor", (0, y, top - 0.14), (0.38, opening, 0.34), "zinc")
                for k, z in enumerate(np.arange(0.10, top - 0.24, 0.144)):
                    h.box(g + f"/ShutterSlat{k}", (0, y, z), (0.075, opening - 0.06, 0.14), "zinc")
                h.block(
                    g + "/Shutter", (-0.045, y - opening / 2, 0), (0.045, y + opening / 2, top - 0.22)
                )
                for j, yy in enumerate((y - opening / 2 - 0.28, y + opening / 2 + 0.28)):
                    h.rod(g + f"/Bollard{j}", (0.36, yy, 0), (0.36, yy, 0.89), 0.065, "yellow")
            continue
        if style in ("windows", "room"):
            sill = 1.30 if style == "room" else min(2.65, height * 0.36)
            top = height - 0.39 if style == "room" else min(height - 0.50, sill + 2.65)
            frame = local_frame(h, g + "/Unit", (0, y, 0))
            h.box(frame + "/Lower", (0, 0, sill / 2), (0.22, span, sill), "plaster", collision=True)
            h.box(frame + "/Header", (0, 0, (height + top) / 2), (0.23, span, height - top), "plaster")
            window_width = span * 0.62 if style == "room" else span - 0.08
            _window(h, frame, 0.0, window_width, 0.13, sill, top)
            if style == "room":
                flank = (span - window_width) / 2
                for side in (-1, 1):
                    h.box(
                        frame + f"/Reveal{side + 1}",
                        (0, side * (window_width + flank) / 2, (top + sill) / 2),
                        (0.22, flank, top - sill),
                        "plaster",
                        collision=True,
                    )
            h.box(frame + "/Baseboard", (-0.120, 0, 0.11), (0.032, span, 0.22), "concrete")
        else:
            if style == "warehouse" and abs(span - 6) < 0.02:
                h.asset(g + "/Lower", "SM_WallA_6M.usd", (0, y, 0), yaw=0)
                h.box(
                    g + "/Upper", (0, y, (height + 3.04) / 2), (0.15, span, height - 3.04), "plaster"
                )
            else:
                h.box(g + "/Cladding", (0, y, height / 2), (0.19, span, height), "plaster")
                for k, z in enumerate(np.arange(0.35, height, 0.46)):
                    h.box(g + f"/Seam{k}", (-0.1, y, z), (0.016, span, 0.016), "concrete")
            h.block(g, (-0.12, y - span / 2, 0), (0.12, y + span / 2, height))
    return p


def local_frame(h, path, translation):
    from pxr import UsdGeom

    x = UsdGeom.Xform.Define(h.stage, path)
    x.AddTranslateOp().Set(translation)
    return path


def service_building(h, name, position, yaw, width, depth, height):
    # 端部是一栋有完整进深、散水、门廊和屋面的辅助厂房。
    g = h.group(name, "辅助厂房", "建筑围护", position, yaw)
    h.box(g + "/Slab", (0, 0, 0.09), (width + 0.48, depth + 0.48, 0.18), "concrete", collision=True)
    h.box(g + "/Rear", (0, depth / 2, height / 2), (width, 0.20, height), "plaster", collision=True)
    for j, x in enumerate((-width / 2, width / 2)):
        h.box(g + f"/Side{j}", (x, 0, height / 2), (0.21, depth, height), "plaster", collision=True)
    fy = -depth / 2
    door_width = 3.1
    opening = 2.98
    for j, sg in enumerate((-1, 1)):
        flank = (width - door_width) / 2
        h.box(
            g + f"/Front{j}",
            (sg * (door_width + flank) / 2, fy, height / 2),
            (flank, 0.20, height),
            "plaster",
            collision=True,
        )
        x = sg * width * 0.33
        h.box(g + f"/Glazing{j}", (x, fy - 0.117, height * 0.57), (flank * 0.57, 0.07, 1.04), "glass")
        for k, offset in enumerate((-0.52, 0, 0.52)):
            h.box(
                g + f"/WindowBar{j}_{k}",
                (x + offset, fy - 0.16, height * 0.57),
                (0.045, 0.055, 1.12),
                "steel",
            )
        h.rod(
            g + f"/Downpipe{j}",
            (sg * (width / 2 - 0.20), fy - 0.16, 0.16),
            (sg * (width / 2 - 0.20), fy - 0.16, height),
            0.062,
            "zinc",
        )
    h.box(
        g + "/Header", (0, fy, (height + opening) / 2), (door_width, 0.20, height - opening), "plaster"
    )
    for k, z in enumerate(np.arange(0.09, opening, 0.148)):
        h.box(g + f"/Shutter{k}", (0, fy, z), (door_width, 0.10, 0.143), "zinc")
    h.block(g + "/Door", (-door_width / 2, fy - 0.06, 0), (door_width / 2, fy + 0.06, opening))
    h.box(g + "/Roof", (0, 0, height + 0.065), (width + 0.64, depth + 0.64, 0.14), "shell")
    for j, x in enumerate((-width * 0.30, width * 0.27)):
        h.box(g + f"/Curb{j}", (x, 0, height + 0.27), (0.94, 0.96, 0.40), "steel")
        h.rod(g + f"/Vent{j}", (x, 0, height + 0.4), (x, 0, height + 0.85), 0.34, "zinc")
        h.oval(g + f"/VentCap{j}", (x, 0, height + 0.86), (0.48, 0.48, 0.14), "shell")
    return g


def concrete_annex(h, w, d):
    # 飞华首层对照里可见露天通道和两层混凝土结构，覆盖范围止于北侧设备带。
    deck = h.group("Shell/NorthAnnex", "两层混凝土生产侧楼", "建筑围护", (0, 10.65))
    for i, x in enumerate(np.linspace(-24, 24, 9)):
        for j, y in enumerate((-3.30, 3.30)):
            h.box(
                deck + f"/Column{i}_{j}", (x, y, 4.48), (0.48, 0.52, 8.96), "concrete", collision=True
            )
            h.box(deck + f"/Foot{i}_{j}", (x, y, 0.12), (0.82, 0.82, 0.24), "concrete", collision=True)
        h.box(deck + f"/CrossBeam{i}", (x, 0, 4.77), (0.44, 7.14, 0.38), "concrete")
    for i, z in enumerate((5.06, 8.83)):
        h.box(deck + f"/Floor{i}", (0, 0, z), (48.7, 7.35, 0.28), "plaster", collision=True)
    for i, x in enumerate((-15.8, 0.5, 15.7)):
        rail(h, deck + f"/Rail{i}", (x - 7.8, -3.56), (x + 7.8, -3.56), foot=5.20)
    h.box(deck + "/RearLower", (0, 3.51, 2.5), (48.4, 0.22, 5.0), "plaster", collision=True)
    h.box(deck + "/RearUpper", (0, 3.51, 6.96), (48.4, 0.20, 3.79), "shell")
    for i, x in enumerate(np.arange(-20, 22, 6.0)):
        h.light(deck + f"/DeckLight{i}", (x, -1.2, 4.52), 3.7, 2.0, 8900)
    # 独立雨棚固定到两排立柱，厂房两翼之间露天。
    canopy = h.group("Shell/SouthCanopy", "南侧钢结构雨棚", "建筑屋盖", (1, -11.5))
    for i, x in enumerate(np.linspace(-21, 21, 8)):
        for j, y in enumerate((-2.2, 2.2)):
            h.box(canopy + f"/Post{i}_{j}", (x, y, 2.34), (0.17, 0.18, 4.68), "steel", collision=True)
            h.box(canopy + f"/Pad{i}_{j}", (x, y, 0.09), (0.40, 0.42, 0.18), "concrete")
        h.box(canopy + f"/Beam{i}", (x, 0, 4.68), (0.16, 4.72, 0.18), "steel")
    h.box(canopy + "/Roof", (0, 0, 4.82), (42.7, 5.1, 0.13), "shell")
    return deck


def building(h, w, d, z, kind, floor, site):
    ground = h.group("Ground", "地坪", "建筑地面")
    h.floor(ground, w, d, floor)
    if kind == "yard":
        return
    if kind == "open":
        h.box(ground + "/ExteriorApron", (0, 0, -0.22), (w + 42, d + 28, 0.34), "concrete")
    if site == "feihua_1f":
        concrete_annex(h, w, d)
        return
    room = kind == "room"
    flat = room or site == "jialihe_b"
    endstyle = "room" if room else "windows"
    sides = (
        ("West", (-w / 2, 0), d, 0, "personnel" if room else "door"),
        ("East", (w / 2, 0), d, 180, endstyle),
        ("South", (0, -d / 2), w, 90, "open" if kind == "open" else ("room" if room else "warehouse")),
        (
            "North",
            (0, d / 2),
            w,
            -90,
            "open" if kind == "open" else ("warehouse" if site == "lijia" else endstyle),
        ),
    )
    for n, xy, sz, yaw, style in sides:
        boundary(h, n, xy, sz, yaw, z, style)
    p = h.group("Roof", "屋架和照明", "建筑屋盖")
    nx = max(2, round(w / 6) + 1)
    xs = np.linspace(-w / 2 + 0.18, w / 2 - 0.18, nx)
    for i, x in enumerate(xs):
        for j, y in enumerate((-d / 2 + 0.16, d / 2 - 0.16)):
            post = p + f"/Portal{i}/Leg{j}"
            h.box(post + "/Foot", (x, y, 0.10), (0.56, 0.55, 0.20), "concrete", collision=True)
            h.box(post + "/Web", (x, y, z / 2), (0.18, 0.095, z), "steel", collision=True)
            for k, off in enumerate((-0.11, 0.11)):
                h.box(post + f"/Flange{k}", (x + off, y, z / 2), (0.048, 0.29, z), "steel")
        if flat:
            h.box(p + f"/Joist{i}", (x, 0, z - 0.09), (0.21, d, 0.18), "plaster")
        else:
            ridge = z + 1.15
            beam = p + f"/Portal{i}"
            h.beam(
                beam + "/LowerChord", (x, -d / 2, z - 0.46), (x, d / 2, z - 0.46), 0.14, 0.14, "steel"
            )
            for j, sg in enumerate((-1, 1)):
                h.beam(beam + f"/Rafter{j}", (x, sg * d / 2, z), (x, 0, ridge), 0.16, 0.25, "steel")
            ys = np.linspace(-d / 2, d / 2, max(5, round(d / 2.3) + 1))
            for k, y in enumerate(ys[:-1]):
                y2 = ys[k + 1]
                high = z + (1 - abs(y2) / (d / 2)) * 1.15
                h.beam(
                    beam + f"/Brace{k}", (x, y, z - 0.46), (x, y2, high - 0.07), 0.075, 0.075, "steel"
                )
    if flat:
        h.box(p + "/Ceiling", (0, 0, z + 0.06), (w + 0.2, d + 0.2, 0.12), "plaster")
    else:
        for sg in (-1, 1):
            steps = max(3, round(d / 3))
            for k in range(steps):
                y1 = sg * d / 2 * k / steps
                y2 = sg * d / 2 * (k + 1) / steps
                z1 = z + (1 - abs(y1) / (d / 2)) * 1.15
                z2 = z + (1 - abs(y2) / (d / 2)) * 1.15
                panel = h.box(
                    p + f"/RoofPanel{sg + 1}_{k}",
                    (0, (y1 + y2) / 2, (z1 + z2) / 2 + 0.12),
                    (w + 0.55, math.hypot(y2 - y1, z2 - z1) + 0.02, 0.10),
                    "glass" if k == steps // 2 else "shell",
                )
                from pxr import UsdGeom

                xf = UsdGeom.Xformable(panel)
                ops = xf.GetOrderedXformOps()
                angle = math.degrees(math.atan((z2 - z1) / (y2 - y1)))
                rotation = xf.AddRotateXOp()
                rotation.Set(angle)
                xf.SetXformOpOrder([ops[0], rotation, ops[1]])
                h.box(p + f"/Purlin{sg + 1}_{k}", (0, y1, z1 - 0.03), (w, 0.09, 0.13), "steel")
    # 两侧高窗和屋面采光带提供大面积自然光。补足封闭室内的漫反射，并保留设备投影。
    nfill = max(2, round(w / 11.0))
    for i, x in enumerate(np.linspace(-w / 2 + w / (2 * nfill), w / 2 - w / (2 * nfill), nfill)):
        for j, side in enumerate((-1.0, 1.0)):
            sky = h.light(
                p + f"/Daylight{i}_{j}",
                (x, side * (d / 2 - 0.32), z * 0.68),
                w / nfill * 0.83,
                z * 0.52,
                4300 if room else 7400,
            )
            sky.AddRotateXOp().Set(-side * 74.0)
            sky.CreateColorAttr((0.91, 0.96, 1.0))
        bounce = h.light(
            p + f"/Skylight{i}",
            (x, 0, z - 0.61),
            w / nfill * 0.74,
            max(1.4, d * 0.34),
            1400 if room else 2700,
        )
        bounce.CreateColorAttr((1.0, 0.958, 0.88))
    for i, x in enumerate(
        np.linspace(-w / 2 + w / (2 * (nx - 1)), w / 2 - w / (2 * (nx - 1)), nx - 1)
    ):
        for j, y in enumerate((0.0,) if d < 13 else (-d * 0.245, d * 0.245)):
            lamp = p + f"/Lamp{i}_{j}"
            height = z - (0.31 if room else 0.76)
            h.box(lamp + "/Housing", (x, y, height), (0.29, 1.8, 0.09), "zinc")
            h.box(lamp + "/Diffuser", (x, y, height - 0.053), (0.23, 1.71, 0.024), "light")
            h.light(lamp + "/Emitter", (x, y, height - 0.09), 1.15, 2.7, 6500 if room else 25400)
            if not room:
                for k, dy in enumerate((-0.60, 0.60)):
                    h.rod(
                        lamp + f"/Suspension{k}",
                        (x, y + dy, height),
                        (x, y + dy, z - 0.43),
                        0.014,
                        "graphite",
                    )
