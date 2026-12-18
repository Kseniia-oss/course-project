import argparse
import json
import os
import signal
from pathlib import Path
from math import hypot, dist
from time import monotonic
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from .ros_io import Interface, spawn, Trigger, ArmMotors, Takeoff
from .motion import stale
from .mission import Mission, STOP
from .planning import WeightedAStar
from .records import Record
from .bench import CASES
from .demo import Demo


class Trial:
    def __init__(self, io, case, rec):
        self.io, self.case, self.rec = io, case, rec
        self.c = io.c
        self.limit = io.c["timeouts"]
        self.m = None
        self.armed = False
        self.pending = None
        self.inserted = False
        self.blocked_after_insert = False
        self.last_sim = 0.0
        self.last_wall = monotonic()
        self.cancel = False
        self.demo = Demo(self.c, json.loads(Path("config/geometry.json").read_text()), rec.event) if case == "DEMO" else None

    def tick(self):
        rclpy.spin_once(self.io, timeout_sec=0.1)
        now = self.io.now()
        if self.cancel:
            self.cancel = False
            raise KeyboardInterrupt
        if now != self.last_sim:
            self.last_wall = monotonic()
            self.last_sim = now
        elif monotonic() - self.last_wall > 12 and self.armed:
            raise TimeoutError("paused clock")
        self.rec.t = now
        return now

    def check(self):
        n = self.io
        end = monotonic() + self.limit["ready"]
        announce = 0.0
        prearm = 0.0
        while monotonic() < end:
            now = self.tick()
            missing = stale(now, n.received, self.c)
            missing.extend(k for k, v in n.ap_service_clients.items() if not v.service_is_ready())
            if not n.velocity.get_subscription_count():
                missing.append("cmd_vel reader")
            if not missing and now > 0 and monotonic() > prearm:
                if n.status.armed:
                    raise RuntimeError("expected fresh unarmed SITL")
                if dist(n.p, self.c["spawn"]) > 0.18:
                    raise RuntimeError(f"Check spawn and /odometry: {n.p}")
                r = n.request("prearm_check", Trigger.Request())
                if r.success:
                    self.rec.event("READY", position=n.p, range_m=n.nearest)
                    return
                self.rec.event("PREARM_WAIT", reason=r.message)
                prearm = monotonic() + 3
            if monotonic() > announce:
                print("Waiting", missing, n.scan_error, flush=True)
                announce = monotonic() + 5
        raise TimeoutError("T1 readiness")

    def insert(self, extra=None):
        self.current_box = extra or self.c["box"]
        self.pending = spawn(extra, True) if extra else spawn(self.current_box)
        self.inserted = False
        self.rec.event("INSERT_REQUEST", box=self.current_box)
        self.insert_wall = monotonic()

    def poll_box(self):
        if self.pending is None:
            return
        if self.pending.poll() is not None:
            output = self.pending.communicate()[0]
            if self.pending.returncode or "true" not in output.lower():
                raise RuntimeError("Gazebo create: " + output)
            self.inserted = True
            self.pending = None
            self.rec.event("INSERTED", box=self.current_box)
        elif monotonic() - self.insert_wall > 8:
            self.pending.kill()
            self.pending.wait()
            raise TimeoutError("Gazebo create")

    def fly(self):
        n, c = self.io, self.c
        if self.case in ("T3", "DEMO") or self.case.startswith("T5"):
            self.insert()
            while self.pending:
                self.tick()
                self.poll_box()
        start, z0 = n.p, n.z
        self.rec.event("GUIDED")
        n.mode(4)
        self.armed = True
        if not n.request("arm_motors", ArmMotors.Request(arm=True)).result:
            raise RuntimeError("Arm rejected")
        end = monotonic() + self.limit["service"]
        while not n.status.armed:
            self.tick()
            if monotonic() > end:
                raise TimeoutError("arming confirmation")
        self.rec.start = self.rec.t = n.now()
        self.rec.event("TAKEOFF", height=c["altitude"])
        if not n.request(
            "experimental/takeoff", Takeoff.Request(alt=float(c["altitude"]))
        ).status:
            raise RuntimeError("Takeoff rejected")
        due = 0.0
        high = None
        while True:
            now = self.tick()
            if now < due:
                continue
            due = now + c["period"] - 0.001
            missing = stale(now, n.received, c)
            if (
                missing
                or not n.status.armed
                or now - self.rec.start > self.limit["mission"]
            ):
                raise RuntimeError(
                    f"Stale={missing}, armed={n.status.armed}, elapsed={now-self.rec.start}"
                )
            if self.m is None:
                self.rec.sample(n.p, n.z, n.v, STOP, n.nearest, "TAKEOFF")
                if now - self.rec.start > self.limit["takeoff"]:
                    raise TimeoutError("takeoff")
                if n.z - z0 < c["altitude"] - 0.18:
                    high = None
                    continue
                if high is None:
                    high = now
                if now - high < c["settle"]:
                    continue
                self.m = Mission(
                    c, WeightedAStar(c), start, now, self.rec.event, n.publish
                )
                self.rec.event("CRUISE", alt=n.z - z0)
            if (
                self.case == "T4"
                and not self.inserted
                and not self.pending
                and dist(n.p, start) >= c["insert_after_m"]
            ):
                self.insert()
            if self.demo:
                extra = self.demo.choose(self.m, n.p)
                if extra:
                    self.insert(extra)
            self.poll_box()
            old = self.m.state
            cmd = self.m.step(now, n.p, n.grid, n.nearest, hypot(*n.v))
            if (
                self.case == "T4"
                and (self.pending or self.inserted)
                and old == "FOLLOW"
                and self.m.state == "HOLD"
            ):
                self.blocked_after_insert = True
            if self.demo:
                self.demo.observe(self.m, n.grid, old, hypot(*n.v))
            n.send(cmd)
            self.rec.sample(n.p, n.z, n.v, cmd, n.nearest, self.m.state)
            if self.m.state != old:
                np.savez_compressed(
                    self.rec.path / f"{now:.2f}_{self.m.state}.npz", grid=n.grid.data
                )
            if self.m.state == "ABORT":
                raise RuntimeError("Navigation aborted")
            if self.m.state == "DONE":
                return

    def land(self):
        n = self.io
        self.rec.event("LAND")
        n.send(STOP)
        for attempt in range(3):
            try:
                n.mode(9)
                break
            except Exception as exc:
                self.rec.event("LAND_RETRY", reason=str(exc))
        else:
            raise RuntimeError("LAND not acknowledged")
        end = monotonic() + self.limit["landing"]
        due = 0.0
        while monotonic() < end:
            now = self.tick()
            if now < due:
                continue
            due = now + 0.05
            self.rec.sample(n.p, n.z, n.v, STOP, n.nearest, "LAND")
            if not n.status.armed and not n.status.flying:
                self.rec.event("LANDED", position=n.p)
                return True
        raise TimeoutError("landing confirmation")

    def run(self):
        reason = ""
        landed = False
        try:
            self.check()
            if self.case != "T1":
                self.fly()
        except (Exception, KeyboardInterrupt) as exc:
            reason = repr(exc)
            self.rec.event("ERROR", reason=reason)
        finally:
            if self.armed:
                try:
                    landed = self.land()
                except (Exception, KeyboardInterrupt) as exc:
                    reason += " " + repr(exc)
                    self.rec.event("LAND_ERROR", reason=reason)
        if self.case == "T1":
            self.rec.base["ready"] = not reason
        if self.case == "T4" and (
            not self.inserted
            or not self.blocked_after_insert
            or not self.m
            or not self.m.metrics["replans"]
        ):
            reason += " T4 not demonstrated"
        if self.demo and not (self.demo.resumed and self.inserted):
            reason += " Combined demo incomplete"
        res = self.rec.finish(self.m, landed, reason)
        return res.get("ready") or res["success"]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("case", choices=["T1", "DEMO", *CASES])
    parser.add_argument("out")
    args, ros = parser.parse_known_args()
    if os.environ.get("R12_SIM") != "maze" or not os.environ.get("GZ_PARTITION"):
        raise SystemExit("Use scripts/run.sh for isolated simulation")
    c = json.loads(Path("config/r12.json").read_text())
    c["smoothing"] = CASES.get(args.case, c["smoothing"])
    if args.case == "DEMO":
        c["demo"] = json.loads(Path("config/demo.json").read_text())
    rclpy.init(args=ros, signal_handler_options=SignalHandlerOptions.NO)
    io = Interface(c)
    try:
        if not io.get_parameter("use_sim_time").value:
            raise RuntimeError("Simulation clock required")
        trial = Trial(io, args.case, Record(args.out, c, "GAZEBO_SITL", args.case))
        signal.signal(signal.SIGINT, lambda *_: setattr(trial, "cancel", True))
        raise SystemExit(0 if trial.run() else 1)
    finally:
        io.destroy_node()
        rclpy.shutdown()
