# SwarmBridge — Connectivity-Preserving Multi-Robot Swarm Simulation

[![CI](https://github.com/Rajchoudhary07/SwarmBridge/actions/workflows/ci.yml/badge.svg)](https://github.com/Rajchoudhary07/SwarmBridge/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Multi-robot autonomous exploration simulator enforcing **global multi-hop network connectivity** back to a fixed base station while navigating around rectangular obstacles.

---

## Architecture

```
SwarmBridge/
├── main.py                      # CLI runner (interactive Matplotlib GUI, headless benchmark, JSON/PNG export)
├── main_v1_random.py            # Original unconstrained random-walk script
├── swarmbridge/
│   ├── sim.py                   # Seeded SwarmSimulation engine, BFS graph reachability, segment collision guard
│   └── viz.py                   # Live Matplotlib frame plotter & headless Agg PNG exporter
├── tests/
│   └── test_swarmbridge.py      # Multi-hop bridge, obstacle tunneling, seeded 300-step, and plot tests
└── .github/workflows/ci.yml     # Automated pytest + headless simulation CI across Python 3.11–3.13
```

---

## Key Algorithmic Properties

- **Global Multi-Hop Connectivity Guard (`swarmbridge/sim.py`):** Every candidate robot step verifies via BFS from the base station (node `0`) that **all** robots remain connected—preventing a relay robot from moving out of range and stranding downstream nodes.
- **Line-Segment Obstacle Check:** Interpolates points along candidate step segments to prevent robots from tunneling across obstacle boundaries.
- **Deterministic Benchmarking & Baseline Comparison:** Supports reproducible RNG seeds, JSON telemetry (`mean_connected_ratio`, `fully_connected_steps`, `unique_cells_visited`, `total_distance_traveled`, `rejected_moves`), and `--compare-baseline` against unconstrained random exploration.

---

## Quick Start

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### Interactive Simulation

```bash
python main.py
```

### Headless Benchmark + Baseline Comparison + Plot Export

```bash
python main.py --headless --steps 300 --seed 42 --compare-baseline --save-plot output/swarm.png --export-metrics output/metrics.json
```

### Run Tests

```bash
pip install pytest
pytest -v
```
