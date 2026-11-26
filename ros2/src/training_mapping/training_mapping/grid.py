"""Two-dimensional occupancy projection of synchronized body-frame lidar scans."""
import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml


def raster_line(x, y, end_x, end_y):
    """Bresenham traversal from radar_exploration/occupancy_grid.py."""
    dx, dy = abs(end_x - x), -abs(end_y - y)
    sx, sy = (1 if x < end_x else -1), (1 if y < end_y else -1)
    error = dx + dy
    while True:
        yield x, y
        if (x, y) == (end_x, end_y):
            return
        twice = 2 * error
        if twice >= dy:
            error += dy
            x += sx
        if twice <= dx:
            error += dx
            y += sy


class SurveyGrid:
    def __init__(self, width=70, height=60, resolution=0.1, origin_x=-2.0, origin_y=-3.0,
                 ground_z=-0.15, min_height=0.12, max_height=2.0, min_range=0.2,
                 max_range=15.0, ray_origin=(0., 0., 0.)):
        if width <= 0 or height <= 0 or not math.isfinite(resolution) or resolution <= 0:
            raise ValueError('Map dimensions and resolution must be positive')
        self.cells = np.full((height, width), -1, dtype=np.int8)
        self.resolution = resolution
        self.origin_x, self.origin_y = origin_x, origin_y
        self.ground = ground_z
        self.min_height, self.max_height = min_height, max_height
        self.min_range, self.max_range = min_range, max_range
        self.ray_origin = np.asarray(ray_origin, dtype=float)
        if self.ray_origin.shape != (3,) or not np.isfinite(self.ray_origin).all():
            raise ValueError('ray_origin must contain three finite coordinates')

    def cell(self, x, y):
        return (math.floor((x - self.origin_x) / self.resolution + 1e-9),
                math.floor((y - self.origin_y) / self.resolution + 1e-9))

    def inside(self, x, y):
        height, width = self.cells.shape
        return 0 <= x < width and 0 <= y < height

    def update(self, position, quaternion, points):
        position = np.asarray(position, dtype=float)
        q = np.asarray(quaternion, dtype=float)
        if not np.isfinite(np.r_[position, q]).all() or np.linalg.norm(q) < 1e-6:
            return False
        x, y, z, w = q / np.linalg.norm(q)
        rotation = np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
        ])
        origin = position + rotation @ self.ray_origin
        start = self.cell(*origin[:2])
        if not self.inside(*start):
            return False
        body = np.asarray(points, dtype=float).reshape(-1, 3)
        body = body[np.isfinite(body).all(axis=1)]
        distances = np.linalg.norm(body - self.ray_origin, axis=1)
        body = body[(distances >= self.min_range) & (distances <= self.max_range)]
        world = body @ rotation.T + position
        height = world[:, 2] - self.ground
        hits = world[(height >= self.min_height) & (height <= self.max_height)]
        floor = world[(height >= -0.08) & (height < self.min_height)]
        # A floor return observes only its endpoint; rays can pass above a low box.
        floor_cells = {self.cell(x, y) for x, y in floor[:, :2]}
        hit_cells = {self.cell(x, y) for x, y in hits[:, :2]}
        for x, y in floor_cells:
            if self.inside(x, y) and self.cells[y, x] < 0:
                self.cells[y, x] = 0
        for x, y in hit_cells:
            if self.inside(x, y):
                self.cells[y, x] = 100
        for end in hit_cells:
            for x, y in raster_line(*start, *end):
                if not self.inside(x, y) or self.cells[y, x] == 100:
                    break
                self.cells[y, x] = 0
        return bool(hit_cells or floor_cells)


def save_map(prefix, cells, resolution, origin):
    prefix = Path(prefix).expanduser()
    image_path = prefix.parent / (prefix.name + '.pgm')
    yaml_path = prefix.parent / (prefix.name + '.yaml')
    pixels = np.full(cells.shape, 205, dtype=np.uint8)
    pixels[cells == 0] = 254
    pixels[cells == 100] = 0
    Image.fromarray(pixels[::-1]).save(image_path)
    yaml_path.write_text(yaml.safe_dump({
        'image': image_path.name, 'resolution': float(resolution), 'origin': list(origin),
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196,
    }, sort_keys=False))
