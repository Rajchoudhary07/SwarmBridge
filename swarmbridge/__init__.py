"""SwarmBridge: Connectivity-preserving multi-robot swarm simulation engine."""

from .sim import (
    DEFAULT_OBSTACLES,
    Obstacle,
    SimulationConfig,
    SimulationMetrics,
    SwarmSimulation,
    build_communication_graph,
    connected_to_base,
    distance,
    is_inside_obstacle,
    segment_intersects_obstacle,
)

__all__ = [
    "DEFAULT_OBSTACLES",
    "Obstacle",
    "SimulationConfig",
    "SimulationMetrics",
    "SwarmSimulation",
    "build_communication_graph",
    "connected_to_base",
    "distance",
    "is_inside_obstacle",
    "segment_intersects_obstacle",
]
