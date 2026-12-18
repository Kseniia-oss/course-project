from math import dist, hypot


def targets(start, offsets):
    if len(offsets) < 4:
        raise ValueError("At least four waypoints required")
    return [(start[0] - x, start[1] - y) for x, y in offsets]


def reached(p, g, tolerance):
    return dist(p, g) <= tolerance + 1e-10


class Follower:
    def __init__(self, c):
        self.c = c

    def command(self, p, path, limit=None):
        dx, dy = path[0][0] - p[0], path[0][1] - p[1]
        d = hypot(dx, dy)
        speed = self.c["speed"] if limit is None else min(self.c["speed"], limit)
        gain = self.c["gain"] if limit is None else self.c["demo"]["turn_gain"]
        scale = min(gain, speed / max(d, 1e-9))
        return dx * scale, dy * scale


def stale(now, received, c):
    return [
        name
        for name in ("scan", "odom", "tf", "map", "status")
        if now - received.get(name, float("-inf"))
        > c["timeouts"]["status" if name == "status" else "data"]
    ]
