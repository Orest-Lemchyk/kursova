import json
import math

import pytest

from uav_mission.follower import (PathFollower, approach_speed, front_clearance,
                                  route_targets)
from uav_mission.grid import BLOCKED, Grid
from uav_mission.metrics import Metrics


def test_route_targets_subtract_offsets():
    assert route_targets((1.0, 2.0), [(5.8, 1.4), (4.0, -0.1)]) == [
        pytest.approx((-4.8, 0.6)), pytest.approx((-3.0, 2.1))]


def test_speed_is_limited_and_slows_down_near_target():
    assert approach_speed(10.0, 0.7, 0.3, 0.1) == 0.7
    assert approach_speed(0.2, 0.7, 0.3, 0.1) == pytest.approx(math.sqrt(0.12))
    assert approach_speed(0.0, 0.7, 0.3, 0.1) == 0.1


def test_front_clearance_uses_only_rays_ahead():
    ranges = [5.0, 0.4, 5.0, float("inf")]
    assert front_clearance(ranges, -math.pi / 2, math.pi / 2, 0.0) == 0.4
    assert front_clearance(ranges, -math.pi / 2, math.pi / 2, math.pi / 2) == 5.0


def test_follower_switches_points_and_stops_at_goal():
    follower = PathFollower(0.7, 0.3, 0.1, 0.3)
    follower.set_path([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
    vx, vy, reached = follower.command((0.0, 0.0), 0.2)
    assert vx == pytest.approx(0.7) and vy == 0.0 and not reached
    vx, vy, reached = follower.command((1.9, 0.0), 0.2)
    assert follower.index == 2 and vy > 0 and not reached
    assert follower.command((2.0, 1.9), 0.2) == (0.0, 0.0, True)


def test_follower_remaining_and_heading():
    follower = PathFollower(0.7, 0.3, 0.1, 0.3)
    follower.set_path([(0.0, 0.0), (0.0, 3.0)])
    assert follower.remaining((0.0, 1.0)) == [(0.0, 1.0), (0.0, 3.0)]
    assert follower.heading((0.0, 1.0)) == pytest.approx(math.pi / 2)


def test_grid_paste_and_clear_around():
    world = Grid.blank((0.0, 0.0), 1.0, 0.1)
    part = Grid(2, 1, 0.1, (0.5, 0.5), [BLOCKED, -1])
    world.paste(part)
    assert world.is_blocked(5, 5) and world.value(6, 5) == -1
    world.clear_around((5, 5), 1)
    assert not world.is_blocked(5, 5)
    assert world.occupied_points() == []


def test_metrics_summary_and_save(tmp_path):
    metrics = Metrics("t", {"max_speed": 0.7})
    metrics.started = 10.0
    for pose in [(0.0, 0.0), (0.01, 0.0), (1.0, 0.0), (1.0, 1.0)]:
        metrics.add_pose(pose)
    metrics.add_scan(0.8)
    metrics.add_plan(0, [(0, 0), (1, 0), (1, 1)], [(0, 0), (1, 0), (1, 1)],
                     [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], 7, 1.5)
    metrics.add_plan(0, [(0, 0), (1, 1)], [(0, 0), (1, 1)], [(0.0, 0.0), (1.0, 1.0)], 3, 0.5)
    metrics.add_point(0, (1.0, 1.0), (1.0, 1.1))
    metrics.finished = 40.0
    summary = metrics.summary()
    assert summary["traveled"] == pytest.approx(2.0)
    assert summary["planned_length"] == pytest.approx(2.0)
    assert summary["expanded"] == 7 and summary["turns"] == 1
    assert summary["plan_ms"] == pytest.approx(1.0)
    assert summary["mission_time"] == 30.0 and summary["min_scan"] == 0.8
    assert summary["max_error"] == pytest.approx(0.1)
    data = json.loads(metrics.save(tmp_path, [(1.0, 2.0)]).read_text())
    assert data["summary"]["label"] == "t" and data["occupied"] == [[1.0, 2.0]]
