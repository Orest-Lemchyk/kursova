import pytest

from uav_mission.grid import BLOCKED, FREE, UNKNOWN, Grid
from uav_mission.path_tools import count_moves, count_turns, path_length, smooth
from uav_mission.planner import AStarPlanner


def make_grid(rows, resolution=1.0):
    symbols = {".": FREE, "#": BLOCKED, "?": UNKNOWN}
    cells = [symbols[ch] for line in reversed(rows) for ch in line]
    return Grid(len(rows[0]), len(rows), resolution, (0.0, 0.0), cells)


def test_cell_and_world_conversion():
    grid = Grid(10, 10, 0.5, (-2.0, -2.0), [FREE] * 100)
    assert grid.to_cell(-2.0, -2.0) == (0, 0)
    assert grid.to_cell(0.3, 0.9) == (4, 5)
    assert grid.to_world(4, 5) == pytest.approx((0.25, 0.75))


def test_outside_is_blocked():
    grid = make_grid(["..", ".."])
    assert grid.is_blocked(-1, 0)
    assert grid.is_blocked(0, 2)
    assert not grid.is_blocked(1, 1)


def test_inflate_grows_obstacles():
    grid = make_grid([".....", ".....", "..#..", ".....", "....."])
    wide = grid.inflate(1.0)
    assert wide.is_blocked(2, 1) and wide.is_blocked(1, 2)
    assert not wide.is_blocked(0, 0)
    assert not grid.is_blocked(2, 1)


def test_astar_straight_line():
    result = AStarPlanner().plan(make_grid(["....."]), (0, 0), (4, 0))
    assert result.found
    assert result.cells == [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)]


def test_astar_goes_around_wall_with_4_neighbours():
    grid = make_grid([".....", ".###.", "....."])
    result = AStarPlanner().plan(grid, (0, 1), (4, 1))
    assert result.found
    assert len(result.cells) == 7
    assert count_moves(result.cells) == (6, 0)
    assert all(not grid.is_blocked(*c) for c in result.cells)


def test_astar_no_path():
    grid = make_grid(["..#..", "..#..", "..#.."])
    result = AStarPlanner().plan(grid, (0, 0), (4, 0))
    assert not result.found
    assert result.expanded > 0


def test_astar_blocked_goal():
    result = AStarPlanner().plan(make_grid(["..#"]), (0, 0), (2, 0))
    assert not result.found and result.expanded == 0


def test_unknown_cells_are_avoided_when_possible():
    grid = make_grid(["....", ".??.", "...."])
    result = AStarPlanner().plan(grid, (0, 1), (3, 1))
    assert (1, 1) not in result.cells and (2, 1) not in result.cells


def test_weight_reduces_expanded_cells():
    grid = make_grid(["." * 20] * 20)
    normal = AStarPlanner(1.0).plan(grid, (0, 0), (19, 19))
    greedy = AStarPlanner(2.0).plan(grid, (0, 0), (19, 19))
    assert greedy.expanded <= normal.expanded


def test_smoothing_removes_points_on_free_line():
    grid = make_grid(["....."])
    cells = [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)]
    assert smooth(grid, cells) == [(0, 0), (4, 0)]
    assert smooth(grid, cells, iterations=0) == cells


def test_smoothing_keeps_corner_near_wall():
    grid = make_grid([".....", ".###.", "....."])
    cells = AStarPlanner().plan(grid, (0, 1), (4, 1)).cells
    smoothed = smooth(grid, cells)
    assert smoothed[0] == (0, 1) and smoothed[-1] == (4, 1)
    assert all(grid.line_is_free(a, b) for a, b in zip(smoothed, smoothed[1:]))


def test_length_and_turns():
    points = [(0, 0), (3, 0), (3, 4)]
    assert path_length(points) == pytest.approx(7.0)
    assert count_turns(points) == 1
    assert count_turns([(0, 0), (1, 0), (2, 0)]) == 0
