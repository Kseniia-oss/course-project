
import json
from pathlib import Path
from math import dist, hypot
import numpy as np
from .grid import Grid
from .mission import Mission
from .planning import WeightedAStar
from .records import Record
from .world import raycast

CASES = json.loads(Path("config/scenarios.json").read_text())


def run(case, out):
    c = json.loads(Path("config/r12.json").read_text())
    c["smoothing"] = CASES[case]
    walls = json.loads(Path("config/geometry.json").read_text())
    if case == "T3" or case.startswith("T5"):
        walls.append(c["box"])
    rec = Record(out, c, "PLANAR_TEST", case)
    rec.start = 0.0
    p = tuple(c["spawn"])
    v = (0.0, 0.0)
    grid = Grid(c)
    m = Mission(c, WeightedAStar(c), p, 0.0, rec.event, lambda pts: None)
    angles = np.linspace(-np.pi, np.pi, 640)
    dt = c["period"]
    added = False
    for i in range(int(c["timeouts"]["mission"] / dt)):
        rec.t = i * dt
        if case == "T4" and not added and dist(p, c["spawn"]) >= c["insert_after_m"]:
            walls.append(c["box"])
            added = True
            rec.event("INSERT", box=c["box"])
        if i % 2 == 0:
            r = grid.observe(p, angles, raycast(p, angles, walls), 0.08, 10.0)
        cmd = m.step(rec.t, p, grid, r, hypot(*v))
        rec.sample(p, 2.0, v, cmd, r, m.state)
        if m.state in ("DONE", "ABORT"):
            break
        v = tuple(0.68 * a + 0.32 * b for a, b in zip(v, cmd))
        p = tuple(a + dt * b for a, b in zip(p, v))
    return rec.finish(m, m.state == "DONE", "" if m.state == "DONE" else m.state)


if __name__ == "__main__":
    import sys

    for case in sys.argv[2:] or CASES:
        run(case, Path(sys.argv[1]) / case)
