from math import floor, inf
import numpy as np
from scipy.ndimage import distance_transform_edt


class Grid:
    def __init__(self, c):
        self.origin = c["origin"]
        self.r = c["resolution"]
        self.data = np.full(c["shape"], -1, dtype=np.int8)
        self.c = c
        self.inflate()

    def cell(self, p):
        return tuple(floor((v - o) / self.r) for v, o in zip(p, self.origin))

    def center(self, k):
        return tuple(o + (i + 0.5) * self.r for i, o in zip(k, self.origin))

    def inside(self, k):
        x, y = k
        h, w = self.data.shape
        return 0 <= x < w and 0 <= y < h

    def inflate(self):
        solid = self.data >= self.c["occupied_threshold"]
        d = (
            distance_transform_edt(~solid) * self.r
            if solid.any()
            else np.full(solid.shape, inf)
        )
        self.blocked = d <= self.c["clearance"] + self.r * 2**0.5 + 1e-9

    def free(self, k):
        return self.inside(k) and not self.blocked[k[1], k[0]]

    def observe(self, pos, angles, ranges, lo, hi):
        ranges = np.asarray(ranges)
        valid = np.isfinite(ranges) & (ranges >= lo) & (ranges <= hi)
        if not valid.any():
            return None
        angles = np.asarray(angles)[valid]
        ranges = ranges[valid]
        u = np.cos(angles)
        v = np.sin(angles)
        d = np.arange(0, min(hi, ranges.max()), self.r * 0.75)
        rows, cols = np.nonzero(d[None, :] < ranges[:, None] - self.r)

        def mark(x, y, value):
            ix = np.floor((pos[0] + x - self.origin[0]) / self.r).astype(int)
            iy = np.floor((pos[1] + y - self.origin[1]) / self.r).astype(int)
            h, w = self.data.shape
            ok = (ix >= 0) & (iy >= 0) & (ix < w) & (iy < h)
            self.data[iy[ok], ix[ok]] = value

        mark(u[rows] * d[cols], v[rows] * d[cols], 0)
        hit = ranges < hi - 1e-5
        mark((u * ranges)[hit], (v * ranges)[hit], 100)
        self.inflate()
        return float(ranges.min())

    def visible(self, a, b):
        x, y = self.cell(a)
        X, Y = self.cell(b)
        if not self.free((x, y)) or not self.free((X, Y)):
            return False
        dx, dy = b[0] - a[0], b[1] - a[1]
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        while (x, y) != (X, Y):
            tx = (
                (self.origin[0] + (x + (sx > 0)) * self.r - a[0]) / dx
                if x != X
                else inf
            )
            ty = (
                (self.origin[1] + (y + (sy > 0)) * self.r - a[1]) / dy
                if y != Y
                else inf
            )
            if abs(tx - ty) < 1e-9:
                if not self.free((x + sx, y)) or not self.free((x, y + sy)):
                    return False
                x, y = x + sx, y + sy
            elif tx < ty:
                x += sx
            else:
                y += sy
            if not self.free((x, y)):
                return False
        return True
