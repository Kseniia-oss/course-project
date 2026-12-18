from math import dist, ceil
from random import SystemRandom
from .world import distance


def locations(p, path, goals, walls, cfg):
    side = cfg["side_m"]
    lo, hi = cfg["ahead_m"]
    step = cfg["step_m"]
    a = p
    candidates = []
    for b in path:
        length = dist(a, b)
        n = max(1, ceil(length / step))
        for i in range(1, n + 1):
            x, y = center = tuple(u + (v - u) * i / n for u, v in zip(a, b))
            if not lo <= dist(p, center) <= hi:
                continue
            box = [x, y, side, side]
            if any(distance(q, box) < cfg["goal_gap_m"] for q in goals):
                continue
            if any(distance(center, w) < cfg["wall_gap_m"] + side / 2**0.5 for w in walls):
                continue
            candidates.append(box)
        a = b
    return candidates


class Demo:
    def __init__(self, c, walls, emit):
        self.cfg = c["demo"]
        self.walls = walls + [c["box"]]
        self.emit = emit
        self.box = None
        self.detected = self.stopped = self.resumed = False
        self.grid_r = c["resolution"]

    def choose(self, m, p):
        if self.box or m.index + 1 != self.cfg["leg"] or m.state != "FOLLOW":
            return
        options = locations(p, m.path, m.goals, self.walls, self.cfg)
        if not options:
            raise RuntimeError("No admissible location on active path")
        self.box = SystemRandom().choice(options)
        self.emit("RANDOM_BOX", box=self.box, candidates=len(options), position=p, point=m.index+1, path=[p,*m.path])
        return self.box

    def observe(self, m, grid, old, speed):
        if not self.box or m.index + 1 != self.cfg["leg"]:
            return
        x, y, w, h = self.box
        if not self.detected:
            x0,y0 = grid.cell((x-w/2-self.grid_r,y-h/2-self.grid_r))
            x1,y1 = grid.cell((x+w/2+self.grid_r,y+h/2+self.grid_r))
            if (grid.data[y0:y1+1,x0:x1+1] >= grid.c["occupied_threshold"]).any():
                self.detected = True
                self.emit("MAP_HIT",box=self.box)
        if self.detected and old == "HOLD" and m.state == "PLAN":
            self.stopped = True
            self.emit("STOP_CONFIRMED",speed=speed)
        if self.stopped and old == "PLAN" and m.state == "FOLLOW" and not self.resumed:
            self.resumed = True
            self.emit("DETOUR",point=m.index+1)
