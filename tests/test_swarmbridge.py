from __future__ import annotations

from pathlib import Path

import numpy as np

from swarmbridge import (
    Obstacle,
    SimulationConfig,
    SwarmSimulation,
    build_communication_graph,
    connected_to_base,
    is_inside_obstacle,
    segment_intersects_obstacle,
)
from swarmbridge.viz import save_snapshot


def test_multihop_connectivity_graph():
    positions = np.array([[30.0, 10.0], [50.0, 10.0], [90.0, 90.0]])
    graph = build_communication_graph(positions, base_station=(10.0, 10.0), comm_range=25.0)
    assert connected_to_base(graph) == [True, True, False]


def test_obstacle_and_segment_collision():
    obs = (Obstacle(35.0, 20.0, 15.0, 50.0),)
    assert is_inside_obstacle((40.0, 40.0), obs) is True
    assert is_inside_obstacle((20.0, 20.0), obs) is False
    assert segment_intersects_obstacle(np.array([34.0, 40.0]), np.array([51.0, 40.0]), obs) is True


def test_bridge_robot_cannot_strand_downstream_robot():
    cfg = SimulationConfig(
        num_robots=2,
        comm_range=25.0,
        step_size=2.0,
        base_station=(10.0, 10.0),
        obstacles=(),
        enforce_connectivity=True,
    )
    # Robot 0 bridges Robot 1 to the base station at range limit.
    sim = SwarmSimulation(cfg, initial_positions=np.array([[34.0, 10.0], [58.0, 10.0]]))
    moved = sim.attempt_move(0, np.array([32.0, 10.0]))
    assert moved is False
    np.testing.assert_allclose(sim.robots[0], [34.0, 10.0])


def test_seeded_swarm_preserves_full_connectivity_over_300_steps():
    cfg = SimulationConfig(num_robots=5, comm_range=25.0, time_steps=300, seed=7)
    metrics = SwarmSimulation(cfg).run()
    assert metrics.steps_executed == 300
    assert metrics.fully_connected_steps == 300
    assert metrics.mean_connected_ratio == 1.0
    assert metrics.total_distance_traveled > 0.0
    assert metrics.unique_cells_visited > 1


def test_headless_snapshot_save(tmp_path: Path):
    sim = SwarmSimulation(SimulationConfig(time_steps=10, seed=1))
    sim.run()
    out = save_snapshot(sim, tmp_path / "swarm.png")
    assert out.exists() and out.stat().st_size > 1000
