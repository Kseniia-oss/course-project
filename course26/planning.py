from dataclasses import dataclass
from heapq import heappop, heappush
from math import dist, inf, sqrt
from itertools import pairwise
from typing import Protocol


def octile(a, b):
    m, n = sorted(abs(x - y) for x, y in zip(a, b))
    return n + (sqrt(2) - 1) * m


def length(path):
    return sum(dist(a, b) for a, b in pairwise(path))


def turns(path):
    count = 0
    for a, b, c in zip(path, path[1:], path[2:]):
        u, v = b[0] - a[0], b[1] - a[1]
        x, y = c[0] - b[0], c[1] - b[1]
        count += int(abs(u * y - v * x) > 1e-8 or u * x + v * y < 0)
    return count


def compress(path):
    out = []
    for p in path:
        if out and dist(out[-1], p) < 1e-9:
            continue
        if len(out) > 1 and not turns([*out[-2:], p]):
            out.pop()
        out.append(p)
    return out


def smooth(path, grid, mode):
    if mode not in ("off", "once", "stable"):
        raise ValueError(mode)
    path = compress(path)
    while mode != "off" and len(path) > 2:
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            i += 2 if i + 2 < len(path) and grid.visible(path[i], path[i + 2]) else 1
            out.append(path[i])
        if len(out) == len(path) or mode == "once":
            return out
        path = out
    return path


@dataclass
class Plan:
    points: list
    expanded: int
    axial: int
    diagonal: int


class Planner(Protocol):
    def plan(self, grid, start, goal, mode) -> Plan: ...


class WeightedAStar:
    def __init__(self, c):
        self.weight = c["weight"]
        self.unknown = c["unknown_cost"]

    def plan(self, grid, start, goal, mode):
        s, t = grid.cell(start), grid.cell(goal)
        expanded = 0
        if not grid.free(s) or not grid.free(t):
            return Plan([], 0, 0, 0)
        heap = [(self.weight * octile(s, t), 0, s)]
        costs = {s: 0}
        parent = {}
        while heap:
            _, g, p = heappop(heap)
            if g > costs[p]:
                continue
            expanded += 1
            if p == t:
                cells = [t]
                while cells[-1] != s:
                    cells.append(parent[cells[-1]])
                cells.reverse()
                diagonal = sum(x != u and y != v for (x, y), (u, v) in pairwise(cells))
                raw = [start, *map(grid.center, cells), goal]
                pts = smooth(raw, grid, mode)
                if not all(grid.visible(a, b) for a, b in pairwise(pts)):
                    return Plan([], expanded, 0, 0)
                return Plan(pts, expanded, len(cells) - 1 - diagonal, diagonal)
            x, y = p
            for dx, dy in (
                (0, 1),
                (1, 0),
                (0, -1),
                (-1, 0),
                (1, 1),
                (-1, 1),
                (1, -1),
                (-1, -1),
            ):
                q = x + dx, y + dy
                if not grid.free(q):
                    continue
                if (
                    dx
                    and dy
                    and (not grid.free((x + dx, y)) or not grid.free((x, y + dy)))
                ):
                    continue
                penalty = self.unknown if grid.data[q[1], q[0]] < 0 else 1
                new = g + penalty * (sqrt(2) if dx and dy else 1)
                if new + 1e-10 < costs.get(q, inf):
                    costs[q] = new
                    parent[q] = p
                    heappush(heap, (new + self.weight * octile(q, t), new, q))
        return Plan([], expanded, 0, 0)
