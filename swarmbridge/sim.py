"""Core graph-connectivity and obstacle-aware swarm simulation logic."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Sequence

import numpy as np


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    width: float
    height: float


DEFAULT_OBSTACLES: tuple[Obstacle, ...] = (
    Obstacle(35.0, 20.0, 15.0, 50.0),
    Obstacle(65.0, 30.0, 15.0, 50.0),
    Obstacle(35.0, 75.0, 45.0, 10.0),
)


@dataclass(frozen=True)
class SimulationConfig:
    map_width: float = 100.0
    map_height: float = 100.0
    num_robots: int = 5
    comm_range: float = 25.0
    step_size: float = 1.0
    time_steps: int = 300
    seed: int = 42
    base_station: tuple[float, float] = (10.0, 10.0)
    obstacles: tuple[Obstacle, ...] = DEFAULT_OBSTACLES
    enforce_connectivity: bool = True
    grid_cell_size: float = 5.0


@dataclass
class SimulationMetrics:
    steps_executed: int = 0
    fully_connected_steps: int = 0
    total_distance_traveled: float = 0.0
    rejected_moves: int = 0
    unique_cells_visited: int = 0
    mean_connected_ratio: float = 0.0

    def to_dict(self) -> dict[str, float | int]:
        return {
            "steps_executed": self.steps_executed,
            "fully_connected_steps": self.fully_connected_steps,
            "total_distance_traveled": round(self.total_distance_traveled, 3),
            "rejected_moves": self.rejected_moves,
            "unique_cells_visited": self.unique_cells_visited,
            "mean_connected_ratio": round(self.mean_connected_ratio, 4),
        }


def distance(point_a: np.ndarray, point_b: np.ndarray) -> float:
    """Return Euclidean distance between two 2D points."""
    return float(np.linalg.norm(point_a - point_b))


def is_inside_obstacle(
    position: Sequence[float] | np.ndarray,
    obstacles: Sequence[Obstacle] = DEFAULT_OBSTACLES,
) -> bool:
    """Return True if a position falls inside any axis-aligned obstacle."""
    x, y = float(position[0]), float(position[1])
    for obs in obstacles:
        if obs.x <= x <= obs.x + obs.width and obs.y <= y <= obs.y + obs.height:
            return True
    return False


def segment_intersects_obstacle(
    start: np.ndarray,
    end: np.ndarray,
    obstacles: Sequence[Obstacle] = DEFAULT_OBSTACLES,
    samples: int = 5,
) -> bool:
    """Check interpolated points along segment start->end to prevent corner tunneling."""
    for alpha in np.linspace(0.0, 1.0, samples):
        point = start + alpha * (end - start)
        if is_inside_obstacle(point, obstacles):
            return True
    return False


def build_communication_graph(
    robot_positions: np.ndarray,
    base_station: Sequence[float] = (10.0, 10.0),
    comm_range: float = 25.0,
) -> np.ndarray:
    """Build symmetric adjacency matrix where node 0 is the base station."""
    base = np.asarray(base_station, dtype=float)
    all_positions = np.vstack([base, robot_positions])
    diff = all_positions[:, None, :] - all_positions[None, :, :]
    dists = np.linalg.norm(diff, axis=-1)
    graph = (dists <= comm_range).astype(int)
    np.fill_diagonal(graph, 0)
    return graph


def connected_to_base(graph: np.ndarray) -> list[bool]:
    """Return per-robot reachability to base station (node 0) using BFS."""
    num_nodes = len(graph)
    visited = {0}
    queue = deque([0])
    while queue:
        node = queue.popleft()
        for neighbor in range(num_nodes):
            if graph[node, neighbor] == 1 and neighbor not in visited:
                visited.add(neighbor)
                queue.append(neighbor)
    return [i in visited for i in range(1, num_nodes)]


class SwarmSimulation:
    """Stateful connectivity-preserving multi-robot swarm simulation."""

    def __init__(
        self,
        config: SimulationConfig | None = None,
        initial_positions: np.ndarray | None = None,
    ) -> None:
        self.config = config or SimulationConfig()
        self.rng = np.random.default_rng(self.config.seed)
        self.base_station = np.asarray(self.config.base_station, dtype=float)

        if initial_positions is not None:
            self.robots = np.asarray(initial_positions, dtype=float).copy()
        else:
            bx, by = self.base_station
            offsets = np.array(
                [[0.0, 0.0], [5.0, 5.0], [10.0, 0.0], [0.0, 10.0], [10.0, 10.0]],
                dtype=float,
            )
            pts = [self.base_station + offsets[i % len(offsets)] for i in range(self.config.num_robots)]
            self.robots = np.clip(
                np.asarray(pts, dtype=float),
                [0.0, 0.0],
                [self.config.map_width, self.config.map_height],
            )
            if len(self.robots) > 0:
                self.robots[0] = np.array([bx, by], dtype=float)

        self.targets = np.array([self._sample_target() for _ in range(len(self.robots))])
        self.visited_cells: set[tuple[int, int]] = set()
        self.total_distance = 0.0
        self.rejected_moves = 0
        self.fully_connected_steps = 0
        self.connected_fraction_sum = 0.0
        self.steps_executed = 0
        self._record_cells()

    def _sample_target(self) -> np.ndarray:
        return self.rng.uniform(
            low=[0.0, 0.0],
            high=[self.config.map_width, self.config.map_height],
        )

    def _record_cells(self) -> None:
        cell = self.config.grid_cell_size
        for x, y in self.robots:
            self.visited_cells.add((int(x // cell), int(y // cell)))

    def move_towards(self, current: np.ndarray, target: np.ndarray) -> np.ndarray:
        direction = target - current
        dist = float(np.linalg.norm(direction))
        if dist <= self.config.step_size:
            return target.copy()
        return current + (direction / dist) * self.config.step_size

    def attempt_move(self, robot_index: int, target: np.ndarray) -> bool:
        """Attempt one step toward target, preserving full swarm connectivity."""
        current = self.robots[robot_index].copy()
        proposed = self.move_towards(current, target)

        x, y = float(proposed[0]), float(proposed[1])
        if not (0.0 <= x <= self.config.map_width and 0.0 <= y <= self.config.map_height):
            self.rejected_moves += 1
            return False

        if segment_intersects_obstacle(current, proposed, self.config.obstacles):
            self.rejected_moves += 1
            return False

        self.robots[robot_index] = proposed
        if self.config.enforce_connectivity:
            graph = build_communication_graph(self.robots, self.base_station, self.config.comm_range)
            if not all(connected_to_base(graph)):
                self.robots[robot_index] = current
                self.rejected_moves += 1
                return False

        self.total_distance += distance(current, proposed)
        return True

    def step(self) -> list[bool]:
        """Advance all robots by one simulation tick and update telemetry."""
        for idx in range(len(self.robots)):
            if distance(self.robots[idx], self.targets[idx]) <= self.config.step_size:
                self.targets[idx] = self._sample_target()
            moved = self.attempt_move(idx, self.targets[idx])
            if not moved:
                self.targets[idx] = self._sample_target()

        graph = build_communication_graph(self.robots, self.base_station, self.config.comm_range)
        status = connected_to_base(graph)
        if status and all(status):
            self.fully_connected_steps += 1
        self.connected_fraction_sum += (sum(status) / len(status)) if status else 1.0
        self.steps_executed += 1
        self._record_cells()
        return status

    def run(self, steps: int | None = None) -> SimulationMetrics:
        total_steps = self.config.time_steps if steps is None else steps
        for _ in range(total_steps):
            self.step()
        return self.metrics()

    def metrics(self) -> SimulationMetrics:
        denom = max(1, self.steps_executed)
        return SimulationMetrics(
            steps_executed=self.steps_executed,
            fully_connected_steps=self.fully_connected_steps,
            total_distance_traveled=self.total_distance,
            rejected_moves=self.rejected_moves,
            unique_cells_visited=len(self.visited_cells),
            mean_connected_ratio=self.connected_fraction_sum / denom,
        )
