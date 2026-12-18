
import json
import subprocess

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor
from rclpy.time import Time
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, TwistStamped, TransformStamped
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ModeSwitch, ArmMotors, Takeoff
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from .grid import Grid
from .world import obstacle


def spawn(box, dynamic=False):
    return subprocess.Popen(
        [
            "gz",
            "service",
            "-s",
            "/world/maze/create",
            "--reqtype",
            "gz.msgs.EntityFactory",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "4000",
            "--req",
            "sdf: " + json.dumps(obstacle(box, dynamic)),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )


class Interface(Node):
    def __init__(self, c):
        super().__init__("mission_r12")
        self.c = c
        self.received = {}
        self.grid = Grid(c)
        self.status = None
        self.p = None
        self.nearest = None
        self.scan_error = "waiting for scan"
        self.v = (0.0, 0.0)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.tf = TransformBroadcaster(self)
        t = c["topics"]
        self.create_subscription(Odometry, t["odom"], self.odom, sensor)
        self.create_subscription(Status, t["status"], self.update_status, sensor)
        self.create_subscription(LaserScan, t["scan"], self.scan, sensor)
        self.velocity = self.create_publisher(TwistStamped, t["velocity"], 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/r12/map", 2)
        self.path_pub = self.create_publisher(Path, "/r12/path", 5)
        self.ap_service_clients = {
            name: self.create_client(cls, "/ap/v1/" + name)
            for name, cls in [
                ("mode_switch", ModeSwitch),
                ("prearm_check", Trigger),
                ("arm_motors", ArmMotors),
                ("experimental/takeoff", Takeoff),
            ]
        }

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def update_status(self, msg):
        self.status = msg
        self.received["status"] = self.now()

    def odom(self, msg):
        if msg.header.frame_id.strip("/") != self.c["frame"]:
            return
        pose = msg.pose.pose
        pt = pose.position
        vel = msg.twist.twist.linear
        if not np.isfinite([pt.x, pt.y, pt.z, vel.x, vel.y]).all():
            return
        self.p = (pt.x, pt.y)
        self.z = pt.z
        self.v = vel.x, vel.y
        self.received["odom"] = self.now()
        tr = TransformStamped()
        tr.header = msg.header
        tr.child_frame_id = "r12_laser"
        tr.transform.translation.x = pt.x
        tr.transform.translation.y = pt.y
        tr.transform.translation.z = pt.z + 0.075077
        tr.transform.rotation = pose.orientation
        self.tf.sendTransform(tr)

    def scan(self, msg):
        if msg.header.frame_id.split("/")[-1] != self.c["sensor"]:
            self.scan_error = "unexpected frame " + msg.header.frame_id
            return
        try:
            stamped = self.buffer.lookup_transform(self.c["frame"], "r12_laser", Time())
        except TransformException as ex:
            self.scan_error = str(ex)
            return
        ts = Time.from_msg(stamped.header.stamp).nanoseconds / 1e9
        tm = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        if abs(ts - tm) > 0.25 or abs(self.now() - tm) > self.c["timeouts"]["data"]:
            self.scan_error = "stale TF or scan"
            return
        transform = stamped.transform
        q = transform.rotation
        a = transform.translation
        angles = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
        ca, sa = np.cos(angles), np.sin(angles)
        dx = (1 - 2 * (q.y * q.y + q.z * q.z)) * ca + 2 * (q.x * q.y - q.w * q.z) * sa
        dy = 2 * (q.x * q.y + q.w * q.z) * ca + (1 - 2 * (q.x * q.x + q.z * q.z)) * sa
        dz = 2 * (q.x * q.z - q.w * q.y) * ca + 2 * (q.y * q.z + q.w * q.x) * sa
        raw = np.asarray(msg.ranges, dtype=float)
        valid = np.isfinite(raw) & (raw >= msg.range_min) & (raw <= msg.range_max)
        if not valid.any():
            self.scan_error = "no valid ranges"
            return
        self.nearest = float(raw[valid].min())
        safe = np.where(valid, raw, 0.0)
        xy = np.where(valid & (a.z + dz * safe > 0.10), safe * np.hypot(dx, dy), np.nan)
        if (
            self.grid.observe((a.x, a.y), np.arctan2(dy, dx), xy, 0.01, msg.range_max)
            is None
        ):
            return
        self.received.update(tf=ts, scan=tm, map=self.now())
        self.scan_error = ""
        grid = OccupancyGrid()
        grid.header.frame_id = self.c["frame"]
        grid.header.stamp = msg.header.stamp
        grid.info.height, grid.info.width = self.grid.data.shape
        grid.info.resolution = self.grid.r
        grid.info.origin.position.x, grid.info.origin.position.y = self.grid.origin
        grid.info.origin.orientation.w = 1.0
        from array import array

        grid.data = array("b", self.grid.data.tobytes())
        self.map_pub.publish(grid)

    def publish(self, points):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.c["frame"]
        for x, y in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.position.z = self.z
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

    def send(self, v):
        msg = TwistStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y = map(float, v)
        self.velocity.publish(msg)

    def request(self, name, req):
        client = self.ap_service_clients[name]
        future = client.call_async(req)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=self.c["timeouts"]["service"]
        )
        if not future.done():
            future.cancel()
            raise TimeoutError(name)
        return future.result()

    def mode(self, number):
        r = self.request("mode_switch", ModeSwitch.Request(mode=number))
        if not r.status or r.curr_mode != number:
            raise RuntimeError("Mode rejected " + str(number))
