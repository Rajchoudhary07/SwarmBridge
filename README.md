# SwarmBridge

Multi-robot connectivity-preserving swarm simulation in Python and NumPy.

## Overview
- Models **5 autonomous mobile robots** and a fixed **base station** over 300 simulation timesteps on a 100x100 obstacle map.
- Builds dynamic range-constrained communication graphs at each step and runs BFS reachability (`connected_to_base`) before accepting any movement, ensuring no robot breaks network connectivity with the base station.
- Includes `main.py` (connectivity-enforced motion) and `main_v1_random.py` (baseline random-walk comparison).

## Run Locally
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python3 main.py
```
