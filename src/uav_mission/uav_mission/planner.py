import heapq
from dataclasses import dataclass, field

UNKNOWN_COST = 3.0


@dataclass
class PlanResult:
    cells: list = field(default_factory=list)
    expanded: int = 0

    @property
    def found(self):
        return bool(self.cells)


class Planner:

    def plan(self, grid, start, goal):
        raise NotImplementedError


class AStarPlanner(Planner):
    NEIGHBOURS = ((1, 0), (-1, 0), (0, 1), (0, -1))

    def __init__(self, weight=1.0):
        self.weight = weight

    def heuristic(self, a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def step_cost(self, grid, cell):
        return UNKNOWN_COST if grid.value(*cell) < 0 else 1.0

    def plan(self, grid, start, goal):
        if grid.is_blocked(*goal):
            return PlanResult()
        open_heap = [(0.0, start)]
        cost = {start: 0.0}
        parent = {start: None}
        expanded = 0
        while open_heap:
            _, cell = heapq.heappop(open_heap)
            if cell == goal:
                return PlanResult(self.rebuild(parent, goal), expanded)
            expanded += 1
            for dc, dr in self.NEIGHBOURS:
                nxt = (cell[0] + dc, cell[1] + dr)
                if grid.is_blocked(*nxt):
                    continue
                new_cost = cost[cell] + self.step_cost(grid, nxt)
                if new_cost < cost.get(nxt, float("inf")):
                    cost[nxt] = new_cost
                    parent[nxt] = cell
                    priority = new_cost + self.weight * self.heuristic(nxt, goal)
                    heapq.heappush(open_heap, (priority, nxt))
        return PlanResult([], expanded)

    def rebuild(self, parent, cell):
        path = []
        while cell is not None:
            path.append(cell)
            cell = parent[cell]
        return path[::-1]
