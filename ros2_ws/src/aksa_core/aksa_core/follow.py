"""Geometry of FOLLOW: where to aim to circle a (moving) target, and how fast the target moves.

Pure functions and a small class, no ROS, tested offline (test/test_follow.py).
Coordinates are NED metres (x north, y east); angles run clockwise seen from above (north to east).
"""
import math
from collections import deque


def orbit_aim_point(plane, centre, radius, direction, lead):
    """The point to fly to so that the plane circles `centre` at `radius`.

    plane, centre: (north, east). direction: +1 clockwise (north to east), -1 counter-clockwise.
    lead: metres along the circle ahead of the plane's angular position. The aim point is a pursuit
    point: the plane flies toward it, and since it moves with the plane the track settles on a circle
    close to `radius`. Far from the circle the plane simply flies toward the circle.
    """
    phi = math.atan2(plane[1] - centre[1], plane[0] - centre[0])
    phi += direction * lead / radius
    return centre[0] + radius * math.cos(phi), centre[1] + radius * math.sin(phi)


def orbit_direction(plane, centre, velocity):
    """+1 or -1: the way round that agrees with the plane's velocity (+1 if it is not moving)."""
    phi = math.atan2(plane[1] - centre[1], plane[0] - centre[0])
    tangent = (-math.sin(phi), math.cos(phi))  # direction of increasing angle
    return 1 if tangent[0] * velocity[0] + tangent[1] * velocity[1] >= 0 else -1


class TargetTracker:
    """Recent positions of one target; gives its position now and its velocity.

    Positions come a few seconds apart and carry about 1.4 m of error, so the velocity is a least-squares
    line through the last `window` seconds (needs `min_samples` and `min_span` seconds of spread,
    otherwise the target counts as not moving: the estimate would be noise).
    """

    def __init__(self, window=20.0, min_samples=3, min_span=4.0):
        self.window, self.min_samples, self.min_span = window, min_samples, min_span
        self.samples = deque()  # (time, north, east)

    def add(self, t, north, east):
        if self.samples and t <= self.samples[-1][0]:
            return
        self.samples.append((t, north, east))
        while self.samples and t - self.samples[0][0] > self.window:
            self.samples.popleft()

    def age(self, now):
        return now - self.samples[-1][0] if self.samples else math.inf

    def velocity(self):
        n = len(self.samples)
        if n < self.min_samples or self.samples[-1][0] - self.samples[0][0] < self.min_span:
            return 0.0, 0.0
        mt = sum(s[0] for s in self.samples) / n
        var = sum((s[0] - mt) ** 2 for s in self.samples)
        if var < 1e-9:
            return 0.0, 0.0
        return tuple(sum((s[0] - mt) * s[k] for s in self.samples) / var for k in (1, 2))

    def speed(self):
        return math.hypot(*self.velocity())

    def position(self, now, max_extrapolation=10.0):
        """Estimated (north, east) at `now`: the newest position moved on with the velocity, for at
        most max_extrapolation seconds (after that the target is assumed to have stopped)."""
        if not self.samples:
            return None
        t, north, east = self.samples[-1]
        ahead = max(0.0, min(now - t, max_extrapolation))
        vn, ve = self.velocity()
        return north + vn * ahead, east + ve * ahead
