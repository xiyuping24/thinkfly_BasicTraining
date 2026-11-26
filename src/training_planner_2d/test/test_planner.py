import math
from pathlib import Path

import numpy as np
import pytest

from training_planner_2d.planner import load_map, plan


def test_default_route_clears_box():
    source = Path(__file__).resolve().parents[1] / 'maps' / 'classroom.yaml'
    cells, resolution, origin = load_map(source)
    assert cells.shape == (60, 70)
    assert cells[30, 35] == 100
    route = plan(cells, resolution, origin, (0, 0), (3, 0), 0.4)
    assert route[0] == (0, 0)
    assert route[-1] == (3, 0)
    for (x0, y0), (x1, y1) in zip(route, route[1:]):
        for fraction in np.linspace(0, 1, 101):
            x, y = x0 + fraction*(x1-x0), y0 + fraction*(y1-y0)
            assert math.hypot(max(1.2-x, x-1.8, 0), max(-0.5-y, y-0.5, 0)) >= 0.4


@pytest.mark.parametrize('barrier', [100, -1])
def test_closed_corner_and_unknown_are_blocked(barrier):
    with pytest.raises(ValueError, match='No connected free route'):
        plan(np.array([[0, barrier], [barrier, 0]]), 1., (0, 0, 0),
             (0.5, 0.5), (1.5, 1.5), 0.)


def test_rotated_grid_keeps_requested_endpoints():
    endpoints = [(4.75, 6.25), (4.75, 8.75)]
    route = plan(np.zeros((1, 3)), 1., (5, 6, math.pi/2), *endpoints, 0.)
    assert [route[0], route[-1]] == endpoints
