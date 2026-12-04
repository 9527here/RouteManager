"""覆盖三路图块的行列顺序、RGB 通道及深度取近；实际 RTX 出图另做工位复验。"""

import unittest

import numpy as np

try:
    import warp as wp
except ImportError:
    wp = None


@unittest.skipIf(wp is None, "请使用带 Warp 的 Isaac Sim 环境")
class TestTiledRgbd(unittest.TestCase):
    def test_unpack_tiles_and_merge_optical_depth(self):
        from power_eval.unified.tiled_rgbd import _pack_tile

        w, h = 6, 4
        color = np.full((2 * h, 2 * w, 4), 255, dtype=np.uint8)
        native = np.full((2 * h, 2 * w), np.inf, dtype=np.float32)
        static = np.zeros((h, w), dtype=np.float32)
        static[:, ::2] = 2.0
        for i in range(3):
            x, y = (i % 2) * w, (i // 2) * h
            color[y:y+h, x:x+w] = [17+i, 53+i, 251-i, 255]
            native[y, x:x+3] = [1, 3, -1]
        rgba = wp.array(color, device="cpu")
        depth = wp.array(native, device="cpu")
        survey = wp.array(static.ravel(), device="cpu")
        packed = wp.empty((2, 3, h, w), dtype=wp.uint32, device="cpu")
        for i in range(3):
            wp.launch(
                _pack_tile, dim=(h, w), device="cpu",
                inputs=[rgba, depth, survey, (i % 2) * w, (i // 2) * h, w],
                outputs=[packed[0, i], packed[1, i].view(wp.float32)],
            )
        host = packed.numpy()
        for i in range(3):
            rgb = host[0, i].view(np.uint8).reshape(h, w, 4)[:, :, :3]
            self.assertTrue((rgb == [17+i, 53+i, 251-i]).all())
            z = host[1, i].view(np.float32)
            np.testing.assert_allclose(z[0, :4], [1, 3, 2, np.nan])
            np.testing.assert_allclose(z[1, :4], [2, np.nan, 2, np.nan])
