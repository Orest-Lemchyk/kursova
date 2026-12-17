import json
import math
from pathlib import Path

from .path_tools import count_moves, count_turns, path_length


class Metrics:

    def __init__(self, label, parameters):
        self.label = label
        self.parameters = parameters
        self.track = []
        self.plans = []
        self.points = []
        self.replans = 0
        self.traveled = 0.0
        self.min_scan = math.inf
        self.started = None
        self.finished = None
        self.success = False
        self.reason = ""

    def add_pose(self, pose):
        if self.track and math.dist(self.track[-1], pose) < 0.05:
            return
        if self.track:
            self.traveled += math.dist(self.track[-1], pose)
        self.track.append(pose)

    def add_scan(self, distance):
        self.min_scan = min(self.min_scan, distance)

    def add_plan(self, point_index, raw_cells, smoothed_cells, world_points, expanded, ms):
        straight, diagonal = count_moves(raw_cells)
        self.plans.append({
            "point": point_index, "length": path_length(world_points), "expanded": expanded,
            "ms": ms, "straight": straight, "diagonal": diagonal,
            "turns": count_turns(smoothed_cells), "path": world_points,
        })

    def add_point(self, index, target, actual):
        self.points.append({"index": index + 1, "target": target, "actual": actual,
                            "error": math.dist(target, actual)})

    def summary(self):
        first = [plan for i, plan in enumerate(self.plans)
                 if i == 0 or plan["point"] != self.plans[i - 1]["point"]]
        duration = (self.finished - self.started) if self.started and self.finished else 0.0
        return {
            "label": self.label,
            "success": self.success,
            "reason": self.reason,
            "planned_length": sum(p["length"] for p in first),
            "traveled": self.traveled,
            "plan_ms": sum(p["ms"] for p in self.plans) / max(1, len(self.plans)),
            "expanded": sum(p["expanded"] for p in first),
            "replans": self.replans,
            "straight_moves": sum(p["straight"] for p in first),
            "diagonal_moves": sum(p["diagonal"] for p in first),
            "turns": sum(p["turns"] for p in first),
            "mission_time": duration,
            "min_scan": self.min_scan if math.isfinite(self.min_scan) else None,
            "max_error": max((p["error"] for p in self.points), default=None),
        }

    def save(self, directory, occupied):
        Path(directory).mkdir(parents=True, exist_ok=True)
        data = {"summary": self.summary(), "parameters": self.parameters,
                "points": self.points, "plans": self.plans, "track": self.track,
                "occupied": occupied}
        path = Path(directory) / f"{self.label}.json"
        path.write_text(json.dumps(data, indent=1, ensure_ascii=False))
        return path
