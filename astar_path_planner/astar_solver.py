"""Core 2D A* (A-Star) path planning algorithm and CSV map loader."""

import csv
import heapq
import math
import os
from typing import Dict, List, Optional, Set, Tuple

Coord = Tuple[int, int]


def load_map_from_csv(file_path: str) -> Tuple[int, int, Coord, Coord, Set[Coord]]:
    """Load grid dimensions, start, goal, and obstacle coordinates from a CSV file."""
    if not os.path.isfile(file_path):
        raise FileNotFoundError(f"Map CSV file not found: {file_path}")

    width = 15
    height = 15
    start: Optional[Coord] = None
    goal: Optional[Coord] = None
    obstacles: Set[Coord] = set()

    with open(file_path, mode="r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            x = int(row["x"])
            y = int(row["y"])
            cell_type = row["type"].strip().lower()

            if cell_type == "bounds":
                width, height = x, y
            elif cell_type == "start":
                start = (x, y)
            elif cell_type == "goal":
                goal = (x, y)
            elif cell_type == "obstacle":
                obstacles.add((x, y))

    if start is None or goal is None:
        raise ValueError("CSV map must contain both 'start' and 'goal' entries.")

    return width, height, start, goal, obstacles


class AStarPlanner:
    """Step-by-step 2D grid A* path planner with configurable heuristic weight."""

    def __init__(
        self,
        width: int,
        height: int,
        start: Coord,
        goal: Coord,
        obstacles: Set[Coord],
        heuristic_weight: float = 1.0,
        allow_diagonal: bool = True,
    ) -> None:
        """Initialize the A* planner with map parameters and search settings."""
        self.width = width
        self.height = height
        self.start = start
        self.goal = goal
        self.obstacles = set(obstacles) - {start, goal}
        self.heuristic_weight = max(0.0, float(heuristic_weight))
        self.allow_diagonal = bool(allow_diagonal)
        self.reset()

    def reset(self) -> None:
        """Reset search state to start planning from the beginning."""
        self._counter = 0
        self.open_heap: List[Tuple[float, int, Coord]] = []
        self.open_set: Set[Coord] = {self.start}
        self.closed_set: Set[Coord] = set()
        self.came_from: Dict[Coord, Coord] = {}
        self.g_score: Dict[Coord, float] = {self.start: 0.0}

        start_f = self._heuristic(self.start, self.goal) * self.heuristic_weight
        heapq.heappush(self.open_heap, (start_f, self._counter, self.start))

        self.current_path: List[Coord] = [self.start]
        self.finished: bool = False
        self.path_found: bool = False
        self.total_cost: float = 0.0

    def _heuristic(self, a: Coord, b: Coord) -> float:
        """Compute Euclidean or Manhattan distance heuristic between two grid cells."""
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        if self.allow_diagonal:
            return math.hypot(dx, dy)
        return float(dx + dy)

    def _get_neighbors(self, node: Coord) -> List[Tuple[Coord, float]]:
        """Return valid neighboring cells and step movement costs."""
        directions = [
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
        ]
        if self.allow_diagonal:
            diag_cost = math.sqrt(2.0)
            directions.extend([
                (1, 1, diag_cost),
                (1, -1, diag_cost),
                (-1, 1, diag_cost),
                (-1, -1, diag_cost),
            ])

        neighbors: List[Tuple[Coord, float]] = []
        for dx, dy, step_cost in directions:
            nx, ny = node[0] + dx, node[1] + dy
            if not (0 <= nx < self.width and 0 <= ny < self.height):
                continue
            if (nx, ny) in self.obstacles:
                continue
            # Prevent cutting corners diagonally between two adjacent obstacles
            if dx != 0 and dy != 0:
                if (node[0] + dx, node[1]) in self.obstacles and (
                    node[0],
                    node[1] + dy,
                ) in self.obstacles:
                    continue
            neighbors.append(((nx, ny), step_cost))
        return neighbors

    def _reconstruct_path(self, current: Coord) -> List[Coord]:
        """Reconstruct path from start node back to the given current node."""
        path = [current]
        while current in self.came_from:
            current = self.came_from[current]
            path.append(current)
        path.reverse()
        return path

    def step(self) -> bool:
        """Execute a single A* node expansion step. Returns True while still searching."""
        if self.finished:
            return False

        while self.open_heap:
            _, _, current = heapq.heappop(self.open_heap)
            if current in self.closed_set:
                continue

            self.open_set.discard(current)
            self.closed_set.add(current)
            self.current_path = self._reconstruct_path(current)
            self.total_cost = self.g_score[current]

            if current == self.goal:
                self.finished = True
                self.path_found = True
                return False

            for neighbor, step_cost in self._get_neighbors(current):
                if neighbor in self.closed_set:
                    continue

                tentative_g = self.g_score[current] + step_cost
                if tentative_g < self.g_score.get(neighbor, float("inf")):
                    self.came_from[neighbor] = current
                    self.g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic_weight * self._heuristic(
                        neighbor, self.goal
                    )
                    self._counter += 1
                    heapq.heappush(self.open_heap, (f_score, self._counter, neighbor))
                    self.open_set.add(neighbor)

            return True

        self.finished = True
        self.path_found = False
        return False


if __name__ == "__main__":
    sample_csv = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        "csv",
        "map_simple.csv",
    )
    w, h, s, g, obs = load_map_from_csv(sample_csv)
    planner = AStarPlanner(w, h, s, g, obs)
    while planner.step():
        pass
    print(
        f"Test run -> Found: {planner.path_found}, "
        f"Cost: {planner.total_cost:.2f}, "
        f"Visited: {len(planner.closed_set)}, "
        f"Path length: {len(planner.current_path)} nodes"
    )
