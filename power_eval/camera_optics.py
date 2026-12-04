"""把传感器标定换算到原生渲染产品的像素尺寸。"""


def configure_camera_resolution(camera, resolution):
    from pxr import Gf, Sdf

    prim = camera.GetPrim()
    pinhole = "omni:lensdistortion:opencvPinhole:"
    ftheta = "omni:lensdistortion:ftheta:"
    nominal_width = prim.GetAttribute(ftheta + "nominalWidth")
    image_size = prim.GetAttribute(pinhole + "imageSize")
    native_size = prim.GetAttribute("routeManager:resolution")
    if nominal_width:
        nominal_height = prim.GetAttribute(ftheta + "nominalHeight")
        old_w, old_h = nominal_width.Get(), nominal_height.Get()
    else:
        size = (image_size.Get() if image_size else None)
        size = size or (native_size.Get() if native_size else None) or (640, 480)
        old_w, old_h = map(int, size)

    width, height = resolution
    scale = height / old_h
    offset_x = (width - old_w * scale) / 2
    horizontal = camera.GetHorizontalApertureAttr()
    # 保持纵向视野。宽高比相同时两个方向的视野都保持原值。
    horizontal.Set(horizontal.Get() * width / (old_w * scale))

    size = Gf.Vec2i(width, height)
    if nominal_width:
        center = prim.GetAttribute(ftheta + "opticalCenter")
        cx, cy = center.Get()
        center.Set(Gf.Vec2f(cx * scale + offset_x, cy * scale))
        # 半径从 r 变为 scale·r，k_i 除以 scale^i 才保持同一入射角。
        for i in range(1, 5):
            attr = prim.GetAttribute(ftheta + f"k{i}")
            attr.Set(attr.Get() / scale**i)
        nominal_width.Set(float(width))
        nominal_height.Set(float(height))
    else:
        for name, offset in (("fx", 0), ("fy", 0), ("cx", offset_x), ("cy", 0)):
            attr = prim.GetAttribute(pinhole + name)
            if attr and attr.Get() is not None:
                attr.Set(attr.Get() * scale + offset)
        if image_size:
            image_size.Set(size)
    prim.CreateAttribute("routeManager:resolution", Sdf.ValueTypeNames.Int2).Set(size)
