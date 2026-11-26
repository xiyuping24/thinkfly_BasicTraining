#!/usr/bin/env python3
"""Metric waypoints from the eight-neighbour A* used in radar_exploration/planner.py."""
import heapq
import math

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from scipy.ndimage import maximum_filter


def astar(blocked, start, goal):
    height, width = blocked.shape

    def free(x, y):
        return 0 <= x < width and 0 <= y < height and not blocked[y, x]

    if not free(*start) or not free(*goal):
        raise ValueError('Start or goal outside known free space after inflation')
    queue = [(0.0, 0.0, start)]
    parent = {start: None}
    distance = {start: 0.0}
    steps = [(dx, dy, math.hypot(dx, dy)) for dx in (-1, 0, 1)
             for dy in (-1, 0, 1) if dx or dy]
    while queue:
        _, cost, cell = heapq.heappop(queue)
        if cost > distance[cell]:
            continue
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return path[::-1]
        x, y = cell
        for dx, dy, step in steps:
            nx, ny = x + dx, y + dy
            if not free(nx, ny):
                continue
            if dx and dy and not (free(nx, y) and free(x, ny)):
                continue
            candidate = cost + step
            if candidate < distance.get((nx, ny), math.inf):
                distance[nx, ny] = candidate
                parent[nx, ny] = cell
                estimate = math.hypot(goal[0] - nx, goal[1] - ny)
                heapq.heappush(queue, (candidate + estimate, candidate, (nx, ny)))
    raise ValueError('No connected free route between start and goal')


def visible(blocked, a, b):
    """Supercover traversal between centres, including both sides of a corner."""
    x, y = a
    nx, ny = abs(b[0] - x), abs(b[1] - y)
    sx, sy = (1 if b[0] > x else -1), (1 if b[1] > y else -1)
    ix = iy = 0
    while ix < nx or iy < ny:
        decision = (1 + 2*ix)*ny - (1 + 2*iy)*nx
        if decision == 0 and (blocked[y, x+sx] or blocked[y+sy, x]):
            return False
        if decision <= 0:
            x, ix = x + sx, ix + 1
        if decision >= 0:
            y, iy = y + sy, iy + 1
        if blocked[y, x]:
            return False
    return True


def plan(msg, start, goal, inflation):
    info = msg.info
    ox, oy = info.origin.position.x, info.origin.position.y
    q = info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    co, si = math.cos(yaw), math.sin(yaw)
    res = info.resolution
    if not math.isfinite(inflation) or inflation < 0:
        raise ValueError('inflation_m must be finite and nonnegative')
    if not all(math.isfinite(v) for v in (*start, *goal)):
        raise ValueError('Start and goal must be finite')

    def cell(point):
        x, y = point[0] - ox, point[1] - oy
        return math.floor((co*x + si*y)/res), math.floor((-si*x + co*y)/res)

    def center(pair):
        x, y = (pair[0] + 0.5)*res, (pair[1] + 0.5)*res
        return ox + co*x - si*y, oy + si*x + co*y

    raw = np.asarray(msg.data).reshape(info.height, info.width)
    radius = math.ceil(inflation / res)
    blocked = maximum_filter(raw != 0, size=2*radius+1, mode='constant', cval=1)
    path = astar(blocked, cell(start), cell(goal))
    if len(path) == 1:
        return [start] if start == goal else [start, goal]
    # Keep exact requested endpoints. Centre-to-centre shortcuts are checked
    # on the inflated grid; each endpoint connects to its own free cell centre.
    turns = [path[0]]
    anchor = 0
    while anchor < len(path) - 1:
        last = anchor + 1
        while last + 1 < len(path) and visible(blocked, path[anchor], path[last+1]):
            last += 1
        turns.append(path[last])
        anchor = last
    result = []
    for point in [start] + [center(pair) for pair in turns] + [goal]:
        if not result or math.hypot(point[0]-result[-1][0], point[1]-result[-1][1]) > 1e-9:
            result.append(point)
    return result


def main():
    rospy.init_node('training_planner')
    pub = rospy.Publisher('/training/path', Path, queue_size=1, latch=True)
    grid = rospy.wait_for_message('/training/map_static', OccupancyGrid)
    start = (rospy.get_param('~start_x'), rospy.get_param('~start_y'))
    goal = (rospy.get_param('~goal_x'), rospy.get_param('~goal_y'))
    try:
        points = plan(grid, start, goal, rospy.get_param('~inflation_m', 0.4))
    except ValueError as error:
        rospy.logerr('Planning failed: %s', error)
        raise SystemExit(1)
    path = Path()
    path.header.frame_id = grid.header.frame_id
    path.header.stamp = rospy.Time.now()
    for x, y in points:
        p = PoseStamped(header=path.header)
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation.w = 1
        path.poses.append(p)
    pub.publish(path)
    rospy.loginfo('Planned %d waypoints from %s to %s', len(points), start, goal)
    rospy.spin()


if __name__ == '__main__':
    main()
