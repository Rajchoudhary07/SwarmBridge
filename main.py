"""SwarmBridge CLI entrypoint supporting interactive GUI, headless runs, and metrics export."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from swarmbridge import SimulationConfig, SwarmSimulation
from swarmbridge.viz import draw_frame, save_snapshot


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="SwarmBridge multi-robot connectivity-preserving swarm simulator",
    )
    parser.add_argument("--robots", type=int, default=5, help="Number of autonomous robots")
    parser.add_argument("--range", dest="comm_range", type=float, default=25.0, help="Communication radius")
    parser.add_argument("--steps", type=int, default=300, help="Simulation timesteps")
    parser.add_argument("--seed", type=int, default=42, help="Deterministic RNG seed")
    parser.add_argument("--baseline", action="store_true", help="Disable connectivity guard (random walk)")
    parser.add_argument("--headless", action="store_true", help="Run without opening a Matplotlib window")
    parser.add_argument("--compare-baseline", action="store_true", help="Compare guarded swarm vs random walk")
    parser.add_argument("--save-plot", type=str, default=None, help="Save final frame PNG to path")
    parser.add_argument("--export-metrics", type=str, default=None, help="Export JSON metrics to path")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    cfg = SimulationConfig(
        num_robots=args.robots,
        comm_range=args.comm_range,
        time_steps=args.steps,
        seed=args.seed,
        enforce_connectivity=not args.baseline,
    )
    sim = SwarmSimulation(cfg)

    if args.headless:
        metrics = sim.run()
    else:
        import matplotlib.pyplot as plt

        plt.ion()
        fig, ax = plt.subplots(figsize=(7, 7))
        for step in range(1, cfg.time_steps + 1):
            status = sim.step()
            draw_frame(ax, sim, step, status)
            plt.pause(0.03)
        plt.ioff()
        plt.show()
        metrics = sim.metrics()

    output: dict[str, object] = {"swarmbridge": metrics.to_dict()}
    if args.compare_baseline:
        base_cfg = SimulationConfig(
            num_robots=args.robots,
            comm_range=args.comm_range,
            time_steps=args.steps,
            seed=args.seed,
            enforce_connectivity=False,
        )
        output["baseline_random"] = SwarmSimulation(base_cfg).run().to_dict()

    if args.save_plot:
        saved = save_snapshot(sim, args.save_plot)
        output["saved_plot"] = str(saved)

    if args.export_metrics:
        out_path = Path(args.export_metrics)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(output, indent=2), encoding="utf-8")

    print(json.dumps(output, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
