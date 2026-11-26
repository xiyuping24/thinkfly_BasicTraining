"""Map-frame path tracking with the per-axis position PID used in fly/PID_Controller.cpp."""

import math


ZERO = (0., 0., 0.)


def body_to_map(quaternion, vector):
    """Rotate a FAST-LIO child-frame velocity by its body-to-map orientation."""
    norm = math.sqrt(sum(value * value for value in quaternion))
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError("invalid odometry quaternion")
    x, y, z, w = (value / norm for value in quaternion)
    a, b, c = vector
    tx, ty, tz = 2 * (y*c - z*b), 2 * (z*a - x*c), 2 * (x*b - y*a)
    return (a + w*tx + y*tz - z*ty, b + w*ty + z*tx - x*tz,
            c + w*tz + x*ty - y*tx)


class Tracker:
    def __init__(self, height=1.2, kp=(1., 1., 1.2), ki=(.025, .025, .04),
                 kd=(.3, .3, .35), max_xy=.8, max_z=.55, tolerance=.14):
        if any(len(gain) != 3 for gain in (kp, ki, kd)):
            raise ValueError("kp, ki, kd must each contain three values")
        if not all(math.isfinite(v) and v >= 0 for gain in (kp, ki, kd) for v in gain):
            raise ValueError("PID gains must be finite and nonnegative")
        if not all(math.isfinite(v) and v > 0 for v in (height, max_xy, max_z, tolerance)):
            raise ValueError("height, speed limits and tolerance must be positive")
        self.height, self.max_xy, self.max_z, self.tolerance = height, max_xy, max_z, tolerance
        self.kp, self.ki, self.kd = kp, ki, kd
        self.path = ()
        self.home = None
        self.target = ZERO
        self.terms = (ZERO, ZERO, ZERO)
        self.index = -1  # First climb at the start position.
        self.integral = [0., 0., 0.]
        self.last_time = None
        self.settled_since = None

    def set_path(self, points):
        points = tuple(tuple(point) for point in points)
        if not all(len(p) == 2 and all(math.isfinite(v) for v in p) for p in points):
            points = ()
        if points != self.path:
            self.path = points
            self.index = -1 if self.home is None or self.index < 0 else 0
            self._reset()

    def _reset(self):
        self.integral = [0., 0., 0.]
        self.last_time = None
        self.settled_since = None

    def update(self, now, stamp, position, velocity):
        self.terms = (ZERO, ZERO, ZERO)
        if not self.path:
            return "WAITING_PATH", ZERO
        if not (0 < stamp and 0 <= now - stamp <= .6 and
                all(math.isfinite(v) for v in (*position, *velocity))):
            self._reset()
            return "WAITING_ODOM", ZERO
        if self.home is None:
            self.home = tuple(position)
        if self.index == len(self.path):
            return "COMPLETE", ZERO
        xy = self.home[:2] if self.index < 0 else self.path[self.index]
        self.target = (*xy, self.home[2] + self.height)
        error = [goal - measured for goal, measured in zip(self.target, position)]
        if math.hypot(*error) <= self.tolerance:
            if self.index < len(self.path) - 1:
                self.index += 1
                self._reset()
                return "TRACKING", ZERO
            if math.hypot(*velocity) < .18:
                if self.settled_since is None:
                    self.settled_since = now
                if now - self.settled_since >= .4:
                    self.index += 1
                    return "COMPLETE", ZERO
            else:
                self.settled_since = None
        else:
            self.settled_since = None

        dt = 0. if self.last_time is None else min(.1, max(0., now - self.last_time))
        self.last_time = now
        for axis in range(3):
            # Fly PID clamps the error integral to ±1 m·s and damps measured velocity.
            self.integral[axis] = max(-1., min(1., self.integral[axis] + error[axis] * dt))
        p = tuple(g * e for g, e in zip(self.kp, error))
        i = tuple(g * v for g, v in zip(self.ki, self.integral))
        d = tuple(-g * v for g, v in zip(self.kd, velocity))
        self.terms = (p, i, d)
        command = tuple(sum(terms) for terms in zip(p, i, d))
        scale = max(1., math.hypot(*command[:2]) / self.max_xy)
        return "TRACKING", (command[0] / scale, command[1] / scale,
                            max(-self.max_z, min(self.max_z, command[2])))
