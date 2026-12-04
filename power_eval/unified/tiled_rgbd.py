"""三路 RGB-D 在 CUDA 上融合深度并一次读回，可使用一个图集或三个独立产品。"""

import numpy as np
import warp as wp


@wp.kernel
def _pack_tile(
    rgba: wp.array3d(dtype=wp.uint8),
    native: wp.array2d(dtype=wp.float32),
    surveyed: wp.array(dtype=wp.float32),
    x0: int,
    y0: int,
    width: int,
    colors: wp.array2d(dtype=wp.uint32),
    depths: wp.array2d(dtype=wp.float32),
):
    y, x = wp.tid()
    red = wp.uint32(rgba[y0 + y, x0 + x, 0])
    green = wp.uint32(rgba[y0 + y, x0 + x, 1])
    blue = wp.uint32(rgba[y0 + y, x0 + x, 2])
    colors[y, x] = red | (green << wp.uint32(8)) | (blue << wp.uint32(16))
    z = native[y0 + y, x0 + x]
    if not wp.isfinite(z) or z <= 0.0 or z >= 1.0e8:
        z = wp.nan
    static_z = surveyed[y * width + x]
    if static_z > 0.0 and (wp.isnan(z) or static_z < z):
        z = static_z
    depths[y, x] = z


class RgbdReadback:
    roles = ("chest", "left_wrist", "right_wrist")

    def __init__(self, rep, paths, calibration, survey, *, tiled):
        sizes = {(calibration[r]["width"], calibration[r]["height"]) for r in self.roles}
        if sizes != {(640, 480)} or survey is None:
            raise ValueError("礼嘉三路批量取景需要三路 640×480 标定及实扫深度")
        self.width, self.height = sizes.pop()
        self.survey = survey
        self.device = survey.device
        if not self.device.is_cuda:
            raise RuntimeError("批量渲染的集中读回需要 CUDA 设备")
        self.tiled = tiled
        self.products = []
        self.annotators = []
        try:
            if tiled:
                self.products.append(rep.create.render_product_tiled(
                    cameras=[paths[r] for r in self.roles],
                    tile_resolution=(self.width, self.height),
                    name="H012ChestAndWrists",
                ))
            else:
                for role in self.roles:
                    self.products.append(rep.create.render_product(paths[role], (self.width, self.height)))
            for product in self.products:
                channels = {}
                self.annotators.append(channels)
                for kind in ("rgb", "distance_to_image_plane"):
                    annot = rep.AnnotatorRegistry.get_annotator(kind, device=str(self.device), do_array_copy=False)
                    annot.attach(product.path)
                    channels[kind] = annot
                product.hydra_texture.set_updates_enabled(False)
            shape = (2, len(self.roles), self.height, self.width)
            self.gpu = wp.empty(shape, dtype=wp.uint32, device=self.device)
            self.host = wp.empty(shape, dtype=wp.uint32, device="cpu", pinned=True)
            self.colors = [self.gpu[0, i] for i in range(len(self.roles))]
            self.depths = [self.gpu[1, i].view(wp.float32) for i in range(len(self.roles))]
        except Exception:
            self.close()
            raise

    def _device_images(self, channels):
        scale = 2 if self.tiled else 1
        shape = (scale * self.height, scale * self.width)
        arrays = []
        for kind, count in (("rgb", 4), ("distance_to_image_plane", 1)):
            raw = channels[kind].get_data(device=str(self.device))
            data = raw["data"] if isinstance(raw, dict) else raw
            if data is None or not data.size:
                return None
            if data.device != self.device or data.size != shape[0] * shape[1] * count:
                raise RuntimeError(f"{kind} 渲染输出与预期不符：{data.device}, {data.shape}, 预期 {shape}")
            arrays.append(data.reshape((*shape, 4) if count == 4 else shape))
        return arrays

    def read(self, optics):
        height, width = self.height, self.width
        sources = [self._device_images(channels) for channels in self.annotators]
        if any(images is None for images in sources):
            return None
        # 与 Isaac 6.2 的 tiled camera 相同：三台相机按传给产品的顺序行优先排列。
        # 同一个流先完成实扫射线查询、裁切和深度取近，再一次读回六张图。
        for i, role in enumerate(self.roles):
            static = self.survey.query_device(role, optics[role])
            images = sources[0] if self.tiled else sources[i]
            tile = i if self.tiled else 0
            wp.launch(
                _pack_tile, dim=(height, width),
                inputs=[*images, static, (tile % 2) * width, (tile // 2) * height, width],
                outputs=[self.colors[i], self.depths[i]], device=self.device,
            )
        wp.copy(self.host, self.gpu)
        wp.synchronize_stream(self.device)
        packed = self.host.numpy()
        rgb = packed[0].view(np.uint8).reshape(len(self.roles), height, width, 4)
        depth = packed[1].view(np.float32)
        return {r: {"rgb": rgb[i, :, :, :3], "depth": depth[i]} for i, r in enumerate(self.roles)}

    def close(self):
        for product, channels in zip(self.products, self.annotators):
            for annot in channels.values():
                annot.detach(product.path)
        for product in self.products:
            product.destroy()
