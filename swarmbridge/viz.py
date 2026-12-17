"""Matplotlib visualization helper for SwarmBridge (interactive or headless export)."""

from __future__ import annotations

from pathlib import Path

import matplotlib

from .sim import SwarmSimulation, build_communication_graph, connected_to_base, distance


def draw_frame(ax, sim: SwarmSimulation, step: int, status: list[bool]) -> None:
    """Render one simulation frame onto a Matplotlib Axes instance."""
    import matplotlib.patches as patches

    ax.clear()
    cfg = sim.config
    for obs in cfg.obstacles:
        ax.add_patch(
            patches.Rectangle(
                (obs.x, obs.y),
                obs.width,
                obs.height,
                facecolor="#64748b",
                alpha=0.35,
            )
        )

    n = len(sim.robots)
    for i in range(n):
        for j in range(i + 1, n):
            if distance(sim.robots[i], sim.robots[j]) <= cfg.comm_range:
                ax.plot(
                    [sim.robots[i, 0], sim.robots[j, 0]],
                    [sim.robots[i, 1], sim.robots[j, 1]],
                    linestyle="--",
                    color="#0284c7",
                    alpha=0.5,
                )
        if distance(sim.base_station, sim.robots[i]) <= cfg.comm_range:
            ax.plot(
                [sim.base_station[0], sim.robots[i, 0]],
                [sim.base_station[1], sim.robots[i, 1]],
                linestyle=":",
                color="#0f766e",
                alpha=0.6,
            )

    colors = ["#16a34a" if ok else "#dc2626" for ok in status]
    ax.scatter(sim.robots[:, 0], sim.robots[:, 1], c=colors, s=90, zorder=3, label="Robots")
    for idx, pos in enumerate(sim.robots):
        state = "OK" if status[idx] else "LOST"
        ax.text(pos[0] + 1.0, pos[1] + 1.0, f"R{idx + 1}:{state}", fontsize=8)

    ax.scatter([sim.base_station[0]], [sim.base_station[1]], marker="*", s=240, c="#f59e0b", zorder=4, label="Base")
    ax.set_xlim(0, cfg.map_width)
    ax.set_ylim(0, cfg.map_height)
    ax.set_xlabel("X position")
    ax.set_ylabel("Y position")
    mode = "Connected Swarm" if cfg.enforce_connectivity else "Random Baseline"
    ax.set_title(f"SwarmBridge ({mode}) — Step {step}")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")


def save_snapshot(sim: SwarmSimulation, output_path: str | Path) -> Path:
    """Save final simulation state as a PNG image without opening a GUI window."""
    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt

    graph = build_communication_graph(sim.robots, sim.base_station, sim.config.comm_range)
    status = connected_to_base(graph)
    fig, ax = plt.subplots(figsize=(7, 7))
    draw_frame(ax, sim, sim.steps_executed, status)
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    return out
