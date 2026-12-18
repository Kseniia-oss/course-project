from math import dist
from itertools import pairwise
from time import perf_counter
from .motion import targets, reached, Follower
from .planning import length, turns

STOP = (0.0, 0.0)


class Mission:
    def __init__(self, c, planner, start, now, emit, publish):
        self.c, self.planner, self.emit, self.publish = c, planner, emit, publish
        self.follower = Follower(c)
        self.goals = targets(start, c["offsets"])
        self.index = 0
        self.path = []
        self.state = "PLAN"
        self.since = self.leg = now
        self.replacing = False
        self.metrics = dict(
            planned_m=0.0,
            plan_ms=0.0,
            expanded=0,
            axial=0,
            diagonal=0,
            turns=0,
            replans=0,
            attempts=0,
            errors_m=[],
        )
        self.emit("GOALS", goals=self.goals)

    def change(self, state, now, **details):
        self.state, self.since = state, now
        self.emit(state, point=min(len(self.goals), self.index + 1), **details)

    def step(self, now, p, grid, nearest, velocity=0.0):
        if self.state in ("DONE", "ABORT"):
            return STOP
        if (
            nearest <= self.c["critical"]
            or now - self.leg > self.c["timeouts"]["segment"]
        ):
            self.change("ABORT", now, reason="critical range or leg timeout")
            return STOP
        goal = self.goals[self.index]
        if reached(p, goal, self.c["tolerance"]):
            err = dist(p, goal)
            self.metrics["errors_m"].append(err)
            self.emit("POINT", point=self.index + 1, position=p, error_m=err)
            self.index += 1
            self.path = []
            self.publish([])
            self.leg = now
            self.change("DONE" if self.index == len(self.goals) else "PLAN", now)
            return STOP
        if self.state == "HOLD":
            if now - self.since > self.c["timeouts"]["retry"]:
                self.change("ABORT", now, reason="no stop confirmation")
            elif now - self.since >= self.c["settle"] and velocity < 0.13:
                self.change("PLAN", now)
            return STOP
        if self.state == "PLAN":
            if now - self.since > self.c["timeouts"]["retry"]:
                self.change("ABORT", now, reason="no valid path")
                return STOP
            if now < getattr(self, "next_try", -1):
                return STOP
            self.next_try = now + 0.35
            t = perf_counter()
            result = self.planner.plan(grid, p, goal, self.c["smoothing"])
            m = self.metrics
            m["attempts"] += 1
            m["expanded"] += result.expanded
            if not result.points:
                self.emit("NO_PATH", point=self.index + 1)
                return STOP
            self.publish(result.points)
            ms = (perf_counter() - t) * 1000
            for key in ("axial", "diagonal"):
                m[key] += getattr(result, key)
            m["plan_ms"] += ms
            m["turns"] += turns(result.points)
            m["planned_m"] += length(result.points)
            m["replans"] += int(self.replacing)
            self.replacing = False
            self.path = result.points[1:]
            self.change(
                "FOLLOW", now, points=result.points, ms=ms, expanded=result.expanded
            )
            return STOP
        while (
            len(self.path) > 1
            and dist(p, self.path[0]) < self.c["subgoal"]
            and grid.visible(p, self.path[1])
        ):
            self.path.pop(0)
        if nearest < self.c["stop_range"] or not all(
            grid.visible(a, b) for a, b in pairwise([p] + self.path)
        ):
            self.path = []
            self.publish([])
            self.replacing = True
            self.change("HOLD", now, range_m=nearest, position=p)
            return STOP
        if "demo" in self.c and self.index + 1 == self.c["demo"]["leg"]:
            return self.follower.command(p, self.path, self.c["demo"]["turn_speed_mps"])
        return self.follower.command(p, self.path)
