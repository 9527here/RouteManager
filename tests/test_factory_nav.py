import tempfile
import unittest
from itertools import pairwise
from pathlib import Path

import numpy as np
from PIL import Image

from power_eval.factory.grid import Grid


class TestFactoryGrid(unittest.TestCase):
    def test_ros_image_has_north_at_the_top(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            image = np.full((4, 6), 254, np.uint8)
            image[0, 5] = 0
            Image.fromarray(image).save(root / "map.pgm")
            (root / "map.yaml").write_text("image: map.pgm\nresolution: 0.5\norigin: [-1, -2, 0]\n")
            grid = Grid.load(root)
            self.assertTrue(grid.occupied[grid.cell((1.75, -0.25))])
            self.assertFalse(grid.occupied[grid.cell((-0.75, -1.75))])
            np.testing.assert_allclose(grid.center((3, 5)), (1.75, -0.25))

    def test_route_and_footprint_respect_an_aisle_block(self):
        occupancy = np.zeros((24, 40), bool)
        occupancy[10:15, 15:24] = True
        grid = Grid(occupancy, 0.1, (-2.0, -1.0))
        blocked = grid.blocked((0.16, 0.12))
        start, end = grid.center((12, 4)), grid.center((12, 35))
        path = grid.plan(start, end, blocked)
        self.assertGreater(len(path), 2)
        for a, b in pairwise(path):
            for p in np.linspace(a, b, 200):
                self.assertFalse(blocked[grid.cell(p)])
        with self.assertRaises(ValueError):
            grid.plan(start, grid.center((12, 14)), blocked)
