import math


def route_targets(start, offsets):
    return [(start[0] - dx, start[1] - dy) for dx, dy in offsets]


def approach_speed(distance, max_speed, braking, min_speed):
    return max(min_speed, min(max_speed, math.sqrt(2.0 * braking * distance)))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def front_clearance(ranges, angle_min, angle_step, heading, half_width=0.5):
    best = math.inf
    for i, distance in enumerate(ranges):
        angle = angle_min + i * angle_step
        ahead = abs(math.remainder(angle - heading, math.tau)) <= half_width
        if math.isfinite(distance) and ahead:
            best = min(best, distance)
    return best


class PathFollower:

    def __init__(self, max_speed, braking, min_speed, waypoint_tolerance):
        self.max_speed = max_speed
        self.braking = braking
        self.min_speed = min_speed
        self.waypoint_tolerance = waypoint_tolerance
        self.points = []
        self.index = 0

    def set_path(self, points):
        self.points = list(points)
        self.index = 1 if len(self.points) > 1 else 0

    def remaining(self, pose):
        return [pose] + self.points[self.index:]

    def heading(self, pose):
        target = self.points[self.index]
        return math.atan2(target[1] - pose[1], target[0] - pose[0])

    def close(self, pose, point):
        return math.dist(pose, point) < self.waypoint_tolerance

    def command(self, pose, goal_tolerance):
        last = len(self.points) - 1
        while self.index < last and self.close(pose, self.points[self.index]):
            self.index += 1
        target = self.points[self.index]
        distance = math.dist(pose, target)
        if self.index == last and distance <= goal_tolerance:
            return 0.0, 0.0, True
        speed = approach_speed(distance, self.max_speed, self.braking, self.min_speed)
        dx, dy = target[0] - pose[0], target[1] - pose[1]
        return speed * dx / distance, speed * dy / distance, False
