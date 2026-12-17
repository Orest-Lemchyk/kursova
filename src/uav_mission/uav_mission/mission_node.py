import math
import time

import rclpy
from ardupilot_msgs.msg import Status
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .ardupilot import GUIDED, LAND, ArduPilot
from .follower import PathFollower, front_clearance, route_targets, yaw_from_quaternion
from .grid import Grid
from .metrics import Metrics
from .path_tools import smooth
from .planner import AStarPlanner

PARAMETERS = {
    "route_dx": [5.8, 8.2, 6.1, 5.2, 4.9],
    "route_dy": [1.4, 0.5, -0.4, -1.1, -0.1],
    "takeoff_altitude": 1.5,
    "safe_margin": 0.6,
    "max_speed": 0.7,
    "braking": 0.3,
    "min_speed": 0.1,
    "goal_tolerance": 0.2,
    "waypoint_tolerance": 0.3,
    "hold_time": 2.0,
    "smoothing_iterations": -1,
    "heuristic_weight": 1.0,
    "stop_distance": 0.5,
    "critical_distance": 0.3,
    "sensor_timeout": 3.0,
    "no_path_timeout": 30.0,
    "climb_timeout": 60.0,
    "segment_timeout": 300.0,
    "service_retries": 5,
    "mission_timeout": 1500.0,
    "world_origin": -11.0,
    "world_size": 22.0,
    "results_dir": "results",
    "label": "run",
}
FLYING = ("CLIMB", "PLAN", "FOLLOW", "HOLD")


class MissionNode(Node):

    def __init__(self):
        super().__init__("mission_node")
        for name, value in PARAMETERS.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in PARAMETERS}
        self.ap = ArduPilot(self)
        self.planner = AStarPlanner(self.p["heuristic_weight"])
        self.follower = PathFollower(self.p["max_speed"], self.p["braking"],
                                     self.p["min_speed"], self.p["waypoint_tolerance"])
        self.metrics = Metrics(self.p["label"], self.p)
        self.state, self.state_since, self.retry_at = "WAIT", 0.0, 0.0
        self.segment_since = 0.0
        self.status = self.pose = self.altitude = self.ground = self.scan = None
        self.yaw, self.was_armed = 0.0, False
        self.targets, self.index = [], 0
        self.grid, self.inflated, self.map_changed = None, None, False
        self.no_path_since = None
        self.failures = 0
        self.last_seen = {}
        self.cmd_pub = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        self.path_pub = self.create_publisher(Path, "/planned_path", 10)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Status, "/ap/v1/status", self.on_status, 10)
        self.create_subscription(Odometry, "/odometry", self.on_odometry, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_timer(0.1, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        self.get_logger().info(f"{self.state} -> {state}")
        self.state, self.state_since = state, self.now()

    def on_status(self, msg):
        self.status = msg
        self.was_armed = self.was_armed or msg.armed

    def on_odometry(self, msg):
        p = msg.pose.pose.position
        self.pose, self.altitude = (p.x, p.y), p.z
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.last_seen["odometry"] = self.now()
        if self.state in FLYING:
            self.metrics.add_pose(self.pose)

    def on_scan(self, msg):
        self.scan = msg
        self.last_seen["scan"] = self.now()
        if self.state in FLYING:
            valid = [r for r in msg.ranges if math.isfinite(r) and r > msg.range_min]
            if valid:
                self.metrics.add_scan(min(valid))

    def on_map(self, msg):
        workspace = Grid.blank((self.p["world_origin"],) * 2, self.p["world_size"],
                               msg.info.resolution)
        workspace.paste(Grid.from_msg(msg))
        self.grid = workspace
        self.inflated = workspace.inflate(self.p["safe_margin"])
        self.map_changed = True

    def send(self, vx, vy):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x, msg.twist.linear.y = vx, vy
        self.cmd_pub.publish(msg)

    def request(self, name, value, next_state):
        if self.now() < self.retry_at:
            return

        def done(ok):
            if ok:
                self.failures = 0
                self.set_state(next_state)
                return
            self.failures += 1
            self.retry_at = self.now() + 2.0
            if self.failures > self.p["service_retries"]:
                self.abort(f"service {name} refused")
        self.ap.call(name, value, done)

    def step(self):
        reason = self.safety_reason()
        if reason:
            self.abort(reason)
        getattr(self, "on_" + self.state.lower())()

    def safety_reason(self):
        now = self.now()
        if self.state not in FLYING:
            return None
        if self.was_armed and self.status is not None and not self.status.armed:
            return "drone disarmed unexpectedly"
        for name in ("odometry", "scan"):
            if now - self.last_seen.get(name, now) > self.p["sensor_timeout"]:
                return f"no {name} data"
        if now - self.metrics.started > self.p["mission_timeout"]:
            return "mission timeout"
        if self.state == "CLIMB" and now - self.state_since > self.p["climb_timeout"]:
            return "takeoff timeout"
        if self.state == "FOLLOW" and now - self.segment_since > self.p["segment_timeout"]:
            return "segment timeout"
        if self.metrics.min_scan < self.p["critical_distance"]:
            return "obstacle closer than critical distance"
        return None

    def abort(self, reason):
        self.get_logger().error(f"Safe stop: {reason}")
        self.metrics.reason = reason
        self.send(0.0, 0.0)
        self.set_state("LAND" if self.status is not None and self.status.armed else "DONE")

    def on_wait(self):
        if self.ap.ready() and self.pose is not None and self.status is not None:
            self.start, self.ground = self.pose, self.altitude
            offsets = list(zip(self.p["route_dx"], self.p["route_dy"]))
            self.targets = route_targets(self.start, offsets)
            self.get_logger().info(f"Start {self.start}, route {self.targets}")
            self.set_state("PREARM")

    def on_prearm(self):
        self.request("prearm", None, "GUIDED")

    def on_guided(self):
        self.request("mode", GUIDED, "ARM")

    def on_arm(self):
        self.request("arm", True, "TAKEOFF")

    def on_takeoff(self):
        self.metrics.started = self.metrics.started or self.now()
        self.request("takeoff", self.p["takeoff_altitude"], "CLIMB")

    def on_climb(self):
        if self.altitude - self.ground >= 0.9 * self.p["takeoff_altitude"]:
            self.segment_since = self.now()
            self.set_state("PLAN")

    def on_plan(self):
        self.send(0.0, 0.0)
        if self.inflated is not None and self.plan_path():
            self.no_path_since = None
            self.set_state("FOLLOW")
        elif self.no_path_since is None:
            self.no_path_since = self.now()
        elif self.now() - self.no_path_since > self.p["no_path_timeout"]:
            self.abort("no map or no path to the point")

    def free_grid(self):
        grid = self.inflated.copy()
        radius = math.ceil(self.p["safe_margin"] / grid.resolution)
        grid.clear_around(grid.to_cell(*self.pose), radius)
        return grid

    def plan_path(self):
        grid = self.free_grid()
        target = self.targets[self.index]
        started = time.perf_counter()
        result = self.planner.plan(grid, grid.to_cell(*self.pose), grid.to_cell(*target))
        ms = (time.perf_counter() - started) * 1000.0
        if not result.found:
            self.get_logger().warn(f"No path to point {self.index + 1}, waiting for map")
            return False
        cells = smooth(grid, result.cells, self.p["smoothing_iterations"])
        points = [self.pose] + [grid.to_world(*c) for c in cells[1:-1]] + [target]
        self.follower.set_path(points)
        self.metrics.add_plan(self.index, result.cells, cells, points, result.expanded, ms)
        self.map_changed = False
        self.publish_path(points)
        self.get_logger().info(f"Path to point {self.index + 1}: {len(points)} points, "
                               f"{result.expanded} cells expanded, {ms:.0f} ms")
        return True

    def path_blocked(self):
        if not self.map_changed:
            return False
        self.map_changed = False
        grid = self.free_grid()
        cells = [grid.to_cell(*p) for p in self.follower.remaining(self.pose)]
        return not all(grid.line_is_free(a, b) for a, b in zip(cells, cells[1:]))

    def front_blocked(self):
        if self.scan is None:
            return False
        heading = self.follower.heading(self.pose) - self.yaw
        clearance = front_clearance(self.scan.ranges, self.scan.angle_min,
                                    self.scan.angle_increment, heading)
        return clearance < self.p["stop_distance"]

    def on_follow(self):
        if self.path_blocked() or self.front_blocked():
            self.send(0.0, 0.0)
            self.metrics.replans += 1
            self.get_logger().warn("Path is blocked, stopping and replanning")
            self.set_state("PLAN")
            return
        vx, vy, reached = self.follower.command(self.pose, self.p["goal_tolerance"])
        self.send(vx, vy)
        if reached:
            self.set_state("HOLD")

    def on_hold(self):
        self.send(0.0, 0.0)
        if self.now() - self.state_since < self.p["hold_time"]:
            return
        target = self.targets[self.index]
        self.metrics.add_point(self.index, target, self.pose)
        self.get_logger().info(f"Point {self.index + 1} reached, error "
                               f"{math.dist(target, self.pose):.3f} m")
        self.index += 1
        self.segment_since = self.now()
        self.set_state("LAND" if self.index == len(self.targets) else "PLAN")

    def on_land(self):
        self.send(0.0, 0.0)
        self.request("mode", LAND, "LANDING")

    def on_landing(self):
        if self.status is not None and not self.status.armed:
            self.metrics.success = self.index == len(self.targets) and not self.metrics.reason
            self.set_state("DONE")

    def on_done(self):
        if self.metrics.finished is None:
            self.metrics.finished = self.now()
            occupied = self.grid.occupied_points() if self.grid else []
            path = self.metrics.save(self.p["results_dir"], occupied)
            self.get_logger().info(f"Mission finished: {self.metrics.summary()}")
            self.get_logger().info(f"Results saved to {path}")

    def publish_path(self, points):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = x, y
            msg.poses.append(pose)
        self.path_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and node.metrics.finished is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
