import contextlib, importlib, io, json, sys, tempfile, unittest
from pathlib import Path
from types import SimpleNamespace as Box
from unittest.mock import MagicMock, patch
import numpy as np
from course26.records import Record
from course26.grid import Grid
from course26.bench import run
from course26.report import build


class DummyNode:
    services = property(lambda self: iter(()))
    def __init__(self, *args):
        for attr in (
            "create_subscription",
            "create_publisher",
            "create_client",
            "get_clock",
        ):
            setattr(self, attr, MagicMock())


def load_ros_double():
    modules = {
        name: MagicMock()
        for name in [
            "rclpy",
            "rclpy.node",
            "rclpy.qos",
            "rclpy.time",
            "rclpy.signals",
            "nav_msgs.msg",
            "sensor_msgs.msg",
            "geometry_msgs.msg",
            "ardupilot_msgs.msg",
            "ardupilot_msgs.srv",
            "std_srvs.srv",
            "tf2_ros",
        ]
    }
    modules["rclpy.node"].Node = DummyNode
    modules["tf2_ros"].TransformException = LookupError
    with patch.dict(sys.modules, modules):
        return importlib.import_module("course26.flight"), importlib.import_module(
            "course26.ros_io"
        )


flight, adapter = load_ros_double()


class Stand:
    def __init__(self, c):
        self.c = c
        self.p = c["spawn"]
        self.grid = Grid(c)
        self.grid.data.fill(0)
        self.z = self.t = 0.0
        self.nearest = 1.5
        self.status = Box(armed=False, flying=False)
        self.velocity = Box(get_subscription_count=lambda: 1)
        self.ap_service_clients = {}
        self.v = (0.0, 0.0)
        self.modes = []
        self.reject = ""
        self.publish = MagicMock()

    def now(self):
        return self.t

    def update(self, *args, **kwargs):
        self.t += 0.1
        self.received = dict.fromkeys(["tf", "odom", "map", "status", "scan"], self.t)
        self.p = tuple(a + 0.1 * b for a, b in zip(self.p, self.v))
        if self.status.flying:
            self.z = min(self.z + 0.25, 2.0)

    def mode(self, k):
        self.modes.append(k)
        if k == 9:
            if self.reject == "land":
                raise RuntimeError("LAND refused")
            self.status = Box(armed=False, flying=False)

    def request(self, k, req):
        ok = self.reject != k
        if k == "arm_motors":
            self.status.armed = ok
        if k == "experimental/takeoff":
            self.status.flying = ok
        return Box(result=ok, success=ok, status=ok)

    def send(self, v):
        self.v = v


class Components(unittest.TestCase):
    def setUp(self):
        self.c = json.loads(Path("config/r12.json").read_text())
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.stand = Stand(self.c)
        flight.rclpy.spin_once.side_effect = self.stand.update

    def trial(self, case):
        rec = Record(self.root / case, self.c, "DOUBLE", case)
        t = flight.Trial(self.stand, case, rec)
        with contextlib.redirect_stdout(io.StringIO()):
            return t.run()

    def test_22_readiness(self):
        self.assertTrue(self.trial("T1"))
        self.assertEqual(self.stand.modes, [])

    def test_23_normal_lifecycle(self):
        self.assertTrue(self.trial("T2"))
        self.assertEqual(self.stand.modes, [4, 9])
        self.assertEqual(self.stand.v, (0.0, 0.0))

    def test_24_rejected_takeoff(self):
        self.stand.reject = "experimental/takeoff"
        self.assertFalse(self.trial("T2"))
        self.assertEqual(self.stand.modes[-1], 9)

    def test_25_rejected_arm(self):
        self.stand.reject = "arm_motors"
        self.assertFalse(self.trial("T2"))
        self.assertFalse(self.stand.status.flying)

    def test_26_landing_error(self):
        self.stand.reject = "land"
        self.assertFalse(self.trial("T2"))
        self.assertEqual(self.stand.modes.count(9), 3)

    def test_27_spawn_offset_mismatch(self):
        self.stand.p = [0.0, 0.0]
        self.assertFalse(self.trial("T1"))

    def test_28_unseen_obstacle_fails(self):
        with patch.object(
            flight,
            "spawn",
            return_value=Box(
                poll=lambda: 0, returncode=0, communicate=lambda: ["data: true"]
            ),
        ):
            self.assertFalse(self.trial("T4"))

    def test_29_static_refused(self):
        with patch.object(
            flight,
            "spawn",
            return_value=Box(
                poll=lambda: 0, returncode=0, communicate=lambda: ["data: false"]
            ),
        ):
            self.assertFalse(self.trial("T3"))

    def test_30_message_adapter(self):
        n = adapter.Interface(self.c)
        n.now = lambda: 2.0
        n.update_status(Box(armed=False))
        pt = Box(x=1.0, y=2.0, z=2.0)
        q = Box(x=0.0, y=0.0, z=0.0, w=1.0)
        header = Box(frame_id="odom", stamp=2)
        n.odom(
            Box(
                header=header,
                pose=Box(pose=Box(position=pt, orientation=q)),
                twist=Box(twist=Box(linear=pt)),
            )
        )
        self.assertEqual(n.p, (1.0, 2.0))
        adapter.Time.from_msg.return_value = Box(nanoseconds=2000000000)
        n.buffer.lookup_transform.return_value = Box(
            header=header, transform=Box(rotation=q, translation=pt)
        )
        scan = Box(
            header=Box(frame_id="base_scan", stamp=2),
            angle_min=0.0,
            angle_increment=0.01,
            ranges=[1.0, float("inf"), 0.7],
            range_min=0.08,
            range_max=10.0,
        )
        n.scan(scan)
        self.assertAlmostEqual(n.nearest, 0.7)
        self.assertEqual(n.received["map"], 2.0)
        n.publish([(1.0, 2.0)])
        n.send((0.2, 0.3))
        scan.ranges = [float("nan")]
        n.scan(scan)
        self.assertIn("valid", n.scan_error)
        scan.header.frame_id = "wrong"
        n.scan(scan)
        self.assertIn("frame", n.scan_error)

    def test_31_service_timeout(self):
        n = adapter.Interface(self.c)
        f = n.ap_service_clients["mode_switch"].call_async.return_value
        f.done.return_value = False
        with self.assertRaises(TimeoutError):
            n.mode(4)
        f.cancel.assert_called_once()
        f.done.return_value = True
        f.result.return_value = Box(status=False, curr_mode=0)
        with self.assertRaises(RuntimeError):
            n.mode(4)

    def test_32_report_and_integrity(self):
        with contextlib.redirect_stdout(io.StringIO()):
            for case in ("T4", "T5_off", "T5_once", "T5_stable"):
                data = run(case, self.root / case)
                self.assertTrue(data["success"])
        build(self.root)
        for f in ("summary.csv", "T4.png", "stops.png", "compare.png"):
            self.assertGreater((self.root / f).stat().st_size, 100)
        path = self.root / "T5_off" / "config.json"
        cfg = json.loads(path.read_text())
        cfg["speed"] = 0.65
        path.write_text(json.dumps(cfg))
        with self.assertRaises(ValueError):
            build(self.root)

    def test_33_combined_demo(self):
        from course26.world import raycast
        self.c["demo"] = json.loads(Path("config/demo.json").read_text())
        walls = json.loads(Path("config/geometry.json").read_text())
        angles = np.linspace(-np.pi,np.pi,640)
        def update(*args,**kwargs):
            self.stand.update()
            r = raycast(self.stand.p,angles,walls)
            self.stand.nearest = self.stand.grid.observe(self.stand.p,angles,r,0.08,10)
        def create(box,dynamic=False):
            walls.append(box)
            return Box(poll=lambda:0,returncode=0,communicate=lambda:["data: true"])
        flight.rclpy.spin_once.side_effect = update
        with patch.object(flight,"spawn",side_effect=create), patch("course26.demo.SystemRandom.choice",side_effect=lambda opts:opts[len(opts)//2]):
            self.assertTrue(self.trial("DEMO"))
        data = self.root / "DEMO"
        e = [json.loads(line) for line in (data/"events.jsonl").read_text().splitlines()]
        names = [a["event"] for a in e]
        self.assertEqual(names.count("INSERTED"),2)
        self.assertLess(names.index("INSERTED"),names.index("TAKEOFF"))
        self.assertLess(names.index("POINT"),names.index("RANDOM_BOX"))
        self.assertLess(names.index("MAP_HIT"),names.index("DETOUR"))
        self.assertLess(names.index("STOP_CONFIRMED"),names.index("DETOUR"))
        self.assertEqual(names.count("POINT"),5)
        self.assertIn("LANDED",names)
        build(self.root)
        self.assertTrue((self.root/"DEMO.png").is_file())

    def test_34_demo_requires_observation(self):
        self.c["demo"] = json.loads(Path("config/demo.json").read_text())
        with patch.object(flight,"spawn",return_value=Box(poll=lambda:0,returncode=0,communicate=lambda:["data: true"])):
            self.assertFalse(self.trial("DEMO"))

    def test_35_demo_candidates(self):
        from course26.demo import locations
        from course26.world import distance
        from course26.motion import targets
        cfg = json.loads(Path("config/demo.json").read_text())
        goals = targets(self.c["spawn"],self.c["offsets"])
        p=(2.4,2.5)
        walls=json.loads(Path("config/geometry.json").read_text())+[self.c["box"]]
        choices=locations(p,[goals[1]],goals,walls,cfg)
        self.assertGreater(len(choices),1)
        for box in choices:
            self.assertGreater(distance(p,box),1.1)
            self.assertGreaterEqual(min(distance(q,box) for q in goals),cfg["goal_gap_m"])
            a,b=np.subtract(goals[1],p)
            u,v=np.subtract(box[:2],p)
            self.assertAlmostEqual(a*v-b*u,0.)
        self.assertEqual(locations(p,[goals[1]],goals,[[1.,2.,4.,4.]],cfg),[])

    def test_36_separate_models(self):
        from course26.world import obstacle
        from xml.etree import ElementTree as ET
        for state,name in [(False,"r12_box"),(True,"r12_dynamic")]:
            model=ET.fromstring(obstacle(self.c["box"],state)).find("model")
            self.assertEqual(model.get("name"),name)
            self.assertIsNotNone(model.find(".//collision/geometry/box"))
