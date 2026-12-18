import json, unittest, tempfile, contextlib, io
from pathlib import Path
from math import sqrt, hypot, dist, nan, inf
from xml.etree import ElementTree
import numpy as np
from course26.grid import Grid
from course26.planning import WeightedAStar, octile, turns, length, smooth, compress
from course26.motion import targets, stale, reached, Follower
from course26.mission import Mission, STOP
from course26.world import raycast, distance, obstacle
from course26.bench import run


class Navigation(unittest.TestCase):
    def setUp(self):
        self.c = json.loads(Path("config/r12.json").read_text())
        self.g = Grid(self.c)
        self.g.data.fill(0)
        self.planner = WeightedAStar(self.c)
        self.start = tuple(self.c["spawn"])
        self.events = []
        self.m = Mission(
            self.c,
            self.planner,
            self.start,
            0,
            lambda e, **d: self.events.append(e),
            lambda pts: None,
        )

    def test_01_variant(self):
        self.assertEqual(self.c["weight"], 1.5)
        self.assertEqual(self.c["clearance"], 0.6)
        self.assertEqual(self.c["tolerance"], 0.2)
        self.assertEqual(self.c["speed"], 0.8)
        np.testing.assert_allclose(
            targets(self.start, self.c["offsets"]),
            [(2.3, 2.6), (-0.1, 1.6), (1.1, 0.1), (2.9, 1), (4.1, 1.9)],
        )

    def test_02_short_route(self):
        with self.assertRaises(ValueError):
            targets((0, 0), [(1, 2)])

    def test_03_floor(self):
        self.assertEqual(self.g.cell((-11.06, -11.04)), (-1, 0))
        for cell in [(100, 101), (220, 220), (0, 0)]:
            self.assertEqual(self.g.cell(self.g.center(cell)), cell)

    def test_04_clearance(self):
        self.g.data[100, 100] = 100
        self.g.inflate()
        self.assertFalse(self.g.free((106, 100)))
        self.assertTrue(self.g.free((108, 100)))
        self.assertFalse(self.g.free((-1, 0)))

    def test_05_corner(self):
        self.g.blocked[10, 11] = True
        a, b = map(self.g.center, [(10, 10), (11, 11)])
        self.assertFalse(self.g.visible(a, b))
        self.assertFalse(self.g.visible(b, a))
        p = self.planner.plan(self.g, a, b, "stable")
        self.assertEqual((p.axial, p.diagonal), (2, 0))

    def test_06_octile(self):
        self.assertAlmostEqual(octile((1, 1), (4, 3)), 1 + 2 * sqrt(2))
        self.assertEqual(octile((3, 2), (3, 2)), 0)

    def test_07_open(self):
        a, b = map(self.g.center, [(10, 10), (14, 13)])
        plan = self.planner.plan(self.g, a, b, "stable")
        self.assertEqual((plan.axial, plan.diagonal), (1, 3))
        self.assertAlmostEqual(length(plan.points), 0.5)

    def test_08_blocked_or_outside(self):
        self.g.blocked[10, 10] = True
        for p in [self.g.center((10, 10)), (99, 1)]:
            self.assertFalse(self.planner.plan(self.g, (0, 0), p, "off").points)
            self.assertFalse(self.g.visible(p, (0, 0)))

    def test_09_isolated(self):
        self.g.blocked[9:12, 9:12] = True
        self.g.blocked[10, 10] = False
        self.assertFalse(
            self.planner.plan(self.g, self.g.center((10, 10)), (1, 1), "stable").points
        )

    def test_10_smoothing(self):
        line = [(0, 0), (1, 1), (2, 0), (3, 1), (4, 0)]
        self.assertEqual(
            [len(smooth(line, self.g, m)) for m in ["off", "once", "stable"]], [5, 3, 2]
        )
        self.assertEqual(turns(line), 3)
        self.assertEqual(compress([(0, 0), (0, 0), (1, 0), (2, 0)]), [(0, 0), (2, 0)])
        with self.assertRaises(ValueError):
            smooth(line, self.g, "bad")

    def test_11_preserve_obstacle(self):
        self.g.blocked[110, 110] = True
        line = [(-1, 0), (0, 1), (1, 0)]
        self.assertEqual(smooth(line, self.g, "stable"), line)

    def test_12_bound(self):
        f = Follower(self.c)
        self.assertAlmostEqual(hypot(*f.command((0, 0), [(4, 4)])), 0.8)
        self.assertLess(hypot(*f.command((0, 0), [(0.1, 0)])), 0.8)
        self.assertTrue(reached((0, 0), (0.2, 0), 0.2))
        self.assertFalse(reached((0, 0), (0.201, 0), 0.2))

    def test_13_stale(self):
        self.assertEqual(
            stale(5, dict(odom=5, map=5, scan=2, status=3), self.c), ["scan", "tf"]
        )

    def test_14_stop_replan(self):
        for t, r in [(0, 2), (0.2, 0.61), (0.3, 2), (1.3, 2), (1.4, 2)]:
            self.assertEqual(self.m.step(t, self.start, self.g, r), STOP)
        self.assertEqual(self.m.metrics["replans"], 1)
        self.assertEqual(self.events[-3:], ["HOLD", "PLAN", "FOLLOW"])

    def test_15_abort(self):
        self.m.step(0, self.start, self.g, 0.3)
        self.assertEqual(self.m.state, "ABORT")
        self.assertEqual(self.m.step(1, self.start, self.g, 1), STOP)

    def test_16_no_path_timeout(self):
        self.g.blocked[:] = True
        for t in [0, 0.2, 1, 11]:
            self.m.step(t, self.start, self.g, 2)
        self.assertIn("NO_PATH", self.events)
        self.assertEqual(self.m.state, "ABORT")

    def test_17_hold_timeout(self):
        self.m.step(0, self.start, self.g, 2)
        self.m.step(1, self.start, self.g, 0.6)
        self.m.step(12, self.start, self.g, 2, 0.4)
        self.assertEqual(self.m.state, "ABORT")

    def test_18_invalid_scan(self):
        self.assertIsNone(self.g.observe((0, 0), [0] * 3, [nan, inf, -1], 0.08, 10))
        self.assertEqual(self.g.observe((0, 0), [0], [1.0], 0.08, 10), 1.0)
        self.assertFalse(self.g.visible((0, 0), (1, 0)))

    def test_19_spawn(self):
        boxes = json.loads(Path("config/geometry.json").read_text())
        for p in [self.start] + self.m.goals:
            self.assertGreater(min(distance(p, b) for b in boxes), 0.74)
        self.assertEqual(
            ElementTree.fromstring(obstacle(self.c["box"])).find("model").get("name"),
            "r12_box",
        )
        self.assertAlmostEqual(raycast([0, 0], np.array([0.0]), [[2, 0, 1, 1]])[0], 1.5)

    def test_20_arrival(self):
        for i, p in enumerate(self.m.goals):
            self.assertEqual(self.m.step(i, p, self.g, 2), STOP)
        self.assertEqual(self.m.state, "DONE")
        self.assertEqual(self.m.metrics["errors_m"], [0] * 5)

    def test_21_dynamic_integration(self):
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(
            io.StringIO()
        ):
            data = run("T4", Path(d) / "T4")
            self.assertTrue(data["success"])
            self.assertGreater(data["replans"], 0)
            self.assertLessEqual(max(data["errors_m"]), 0.2)
            self.assertGreater(data["min_m"], 0.6)
