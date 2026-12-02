# SKYGUARD synthetic drone trajectories

This bundle contains a reproducible synthetic trajectory generator and three sample datasets.

## Included datasets

- `data/trajectories_uniform.csv` — routes start and end at broadly distributed positions.
- `data/trajectories_clustered.csv` — routes start and end around four regularly used hubs.
- `data/trajectories_highly_clustered.csv` — most routes use one dominant hub, creating a deliberately skewed workload.
- `data/dataset_metadata.json` — generation parameters and basic speed statistics.

Each sample contains 1,000 drones and 9 waypoints per drone (9,000 rows per CSV).

## CSV schema

| Column | Meaning |
|---|---|
| `scenario` | Traffic-distribution scenario |
| `drone_id` | Stable drone identifier within a dataset |
| `waypoint_index` | Ordered waypoint number for that drone |
| `t_s` | Absolute simulation time in seconds |
| `x_m`, `y_m` | Local Cartesian horizontal coordinates in metres |
| `z_m` | Altitude in metres |
| `speed_to_next_mps` | 3D speed on the segment from this waypoint to the next; zero for the final waypoint |

A drone's consecutive waypoints define a **piecewise-linear 3D trajectory**. The timestamps are not necessarily the same across drones because each drone has a randomized start time. This is useful for testing overlapping flight intervals.

## Regenerate or scale the data

The generator uses only the Python standard library.

```powershell
py -3.10 generate_trajectories.py --num-drones 1000 --scenario all --seed 20261109 --output-dir data
```

Generate 5,000 drones per scenario:

```powershell
py -3.10 generate_trajectories.py --num-drones 5000 --scenario all --seed 20261109 --output-dir data_5000
```

Generate only one scenario:

```powershell
py -3.10 generate_trajectories.py --num-drones 10000 --scenario highly_clustered --seed 20261109 --output-dir data_10000
```

Use the **same seed and simulation parameters** when comparing CPU, OpenMP and CUDA implementations. Do not regenerate different trajectories for each implementation.

## Important modelling limits

- These are synthetic research inputs, not real drone flight logs or an operational safety dataset.
- Coordinates are local Cartesian metres, not latitude/longitude.
- Routes are piecewise linear and deterministic between waypoints.
- This version does not model wind, GPS error, communication delay, obstacle avoidance, legal airspace restrictions or battery limits.
- The clustered scenarios are deliberately constructed to stress spatial skew and uneven candidate-pair workloads. They should not be described as empirically representative of a real city without validation against real traffic data.
- The generator does not label conflict pairs. Conflict detection and exact ground-truth generation should be implemented separately using the project's chosen separation thresholds and continuous-time segment test.

## Recommended next validation

Before using these files for performance claims, verify that all implementations read the same rows and use the same continuous-time conflict definition. Also measure the cost of spatial indexing, sorting, task generation and result collection—not only the GPU pair-checking kernel.
