import math

import numpy as np
from PIL import Image
import yaml

from training_mapping.grid import SurveyGrid, save_map


def test_rotated_returns_free_rays_and_persistent_obstacle(tmp_path):
    grid = SurveyGrid()
    q = [0, 0, math.sqrt(0.5), math.sqrt(0.5)]
    pose = [0.25, 0.25, 1.0]
    assert grid.update(pose, q, [[1, 0, 0], [0, -1, -1.15], [0, 1, 4]])
    assert grid.update(pose, q, [[1, 0, -1.15]])

    def at(x, y):
        col, row = grid.cell(x, y)
        return grid.cells[row, col]

    assert at(0.25, 1.25) == 100
    assert at(0.25, 0.75) == 0
    assert at(1.25, 0.25) == 0
    assert at(-0.75, 0.25) == -1
    prefix = tmp_path / 'my.survey'
    save_map(prefix, grid.cells, grid.resolution, [grid.origin_x, grid.origin_y, 0.0])
    meta = yaml.safe_load((tmp_path / 'my.survey.yaml').read_text())
    with Image.open(tmp_path / meta['image']) as image:
        pixels = np.asarray(image)
        np.testing.assert_array_equal(pixels[::-1],
                                      np.where(grid.cells < 0, 205,
                                               np.where(grid.cells == 0, 254, 0)))
    assert meta['origin'] == [-2.0, -3.0, 0.0]


def test_invalid_pose_and_out_of_bounds_scan_leave_map_unknown():
    grid = SurveyGrid()
    assert not grid.update([0, 0, 0], [0, 0, 0, 0], [[1, 0, 0.5]])
    assert not grid.update([100, 0, 0], [0, 0, 0, 1], [[1, 0, 0.5]])
    assert not grid.update([0, 0, 0], [0, 0, 0, 1], [[float('nan'), 0, 0.5]])
    assert np.all(grid.cells == -1)
