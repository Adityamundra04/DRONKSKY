#!/usr/bin/env python3
"""Generate reproducible synthetic 4D drone trajectories for SKYGUARD.

Output format: one row per waypoint. Consecutive rows for a drone define a
piecewise-linear 3D trajectory over the absolute simulation times t_s.
Uses only the Python standard library.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import random
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

SCENARIOS = ("uniform", "clustered", "highly_clustered")
CSV_FIELDS = [
    "scenario",
    "drone_id",
    "waypoint_index",
    "t_s",
    "x_m",
    "y_m",
    "z_m",
    "speed_to_next_mps",
]

# Four hubs, deliberately well separated within the square simulation area.
HUB_FRACTIONS = ((0.20, 0.20), (0.80, 0.20), (0.20, 0.80), (0.80, 0.80))


def weighted_choice_excluding(
    rng: random.Random, weights: Sequence[float], excluded_index: int
) -> int:
    eligible = [(i, w) for i, w in enumerate(weights) if i != excluded_index and w > 0]
    total = sum(w for _, w in eligible)
    pick = rng.random() * total
    cumulative = 0.0
    for index, weight in eligible:
        cumulative += weight
        if pick <= cumulative:
            return index
    return eligible[-1][0]


def sample_endpoint(
    rng: random.Random,
    scenario: str,
    area_size_m: float,
    hubs: Sequence[Tuple[float, float]],
    weights: Sequence[float],
    hub_sigma_m: float,
) -> Tuple[float, float, int | None]:
    if scenario == "uniform":
        margin = area_size_m * 0.025
        return (
            rng.uniform(margin, area_size_m - margin),
            rng.uniform(margin, area_size_m - margin),
            None,
        )

    hub_idx = rng.choices(range(len(hubs)), weights=weights, k=1)[0]
    hx, hy = hubs[hub_idx]
    x = min(area_size_m, max(0.0, rng.gauss(hx, hub_sigma_m)))
    y = min(area_size_m, max(0.0, rng.gauss(hy, hub_sigma_m)))
    return x, y, hub_idx


def make_one_trajectory(
    rng: random.Random,
    drone_index: int,
    scenario: str,
    area_size_m: float,
    simulation_horizon_s: float,
    flight_duration_s: float,
    waypoint_count: int,
    hubs: Sequence[Tuple[float, float]],
    weights: Sequence[float],
) -> List[Dict[str, object]]:
    settings = {
        "uniform": {"hub_sigma_m": 0.0, "route_jitter_m": 220.0},
        "clustered": {"hub_sigma_m": 230.0, "route_jitter_m": 150.0},
        "highly_clustered": {"hub_sigma_m": 85.0, "route_jitter_m": 75.0},
    }[scenario]

    # In hub-based scenarios, choose different origin and destination hubs.
    for _ in range(100):
        sx, sy, start_hub = sample_endpoint(
            rng, scenario, area_size_m, hubs, weights, settings["hub_sigma_m"]
        )
        if scenario == "uniform":
            ex, ey, _ = sample_endpoint(
                rng, scenario, area_size_m, hubs, weights, settings["hub_sigma_m"]
            )
            if math.hypot(ex - sx, ey - sy) >= area_size_m * 0.20:
                break
        else:
            assert start_hub is not None
            destination_hub = weighted_choice_excluding(rng, weights, start_hub)
            hx, hy = hubs[destination_hub]
            ex = min(area_size_m, max(0.0, rng.gauss(hx, settings["hub_sigma_m"])))
            ey = min(area_size_m, max(0.0, rng.gauss(hy, settings["hub_sigma_m"])))
            if math.hypot(ex - sx, ey - sy) >= area_size_m * 0.20:
                break
    else:
        raise RuntimeError("Could not sample a sufficiently long route")

    start_t = rng.uniform(0.0, simulation_horizon_s - flight_duration_s)
    start_alt = rng.uniform(65.0, 145.0)
    end_alt = min(155.0, max(55.0, start_alt + rng.uniform(-25.0, 25.0)))

    dx, dy = ex - sx, ey - sy
    route_length = math.hypot(dx, dy)
    # Unit vector perpendicular to the origin-destination direction.
    perp_x, perp_y = -dy / route_length, dx / route_length

    points: List[Tuple[float, float, float, float]] = []
    for k in range(waypoint_count):
        fraction = k / (waypoint_count - 1)
        x = sx + fraction * dx
        y = sy + fraction * dy

        # Intermediate points have lateral route variation. Endpoints stay at hubs.
        if 0 < k < waypoint_count - 1:
            taper = math.sin(math.pi * fraction)
            lateral = rng.gauss(0.0, settings["route_jitter_m"]) * taper
            along = rng.gauss(0.0, settings["route_jitter_m"] * 0.12) * taper
            x += perp_x * lateral + (dx / route_length) * along
            y += perp_y * lateral + (dy / route_length) * along

        x = min(area_size_m, max(0.0, x))
        y = min(area_size_m, max(0.0, y))
        z = start_alt + fraction * (end_alt - start_alt)
        if 0 < k < waypoint_count - 1:
            z += rng.gauss(0.0, 1.5)
        z = min(160.0, max(50.0, z))
        t = start_t + fraction * flight_duration_s
        points.append((t, x, y, z))

    rows: List[Dict[str, object]] = []
    drone_id = f"D{drone_index:06d}"
    for k, (t, x, y, z) in enumerate(points):
        if k < len(points) - 1:
            nt, nx, ny, nz = points[k + 1]
            speed = math.sqrt((nx - x) ** 2 + (ny - y) ** 2 + (nz - z) ** 2) / (nt - t)
        else:
            speed = 0.0
        rows.append(
            {
                "scenario": scenario,
                "drone_id": drone_id,
                "waypoint_index": k,
                "t_s": round(t, 6),
                "x_m": round(x, 3),
                "y_m": round(y, 3),
                "z_m": round(z, 3),
                "speed_to_next_mps": round(speed, 6),
            }
        )
    return rows


def generate_scenario(
    scenario: str,
    num_drones: int,
    seed: int,
    area_size_m: float,
    simulation_horizon_s: float,
    flight_duration_s: float,
    waypoint_count: int,
    output_dir: Path,
) -> Tuple[Path, Dict[str, object]]:
    rng = random.Random(seed)
    hubs = [(fx * area_size_m, fy * area_size_m) for fx, fy in HUB_FRACTIONS]
    weights = {
        "uniform": (1.0, 1.0, 1.0, 1.0),
        "clustered": (0.25, 0.25, 0.25, 0.25),
        # Most routes touch the main hub, making its time-dependent workload heavier.
        "highly_clustered": (0.70, 0.10, 0.10, 0.10),
    }[scenario]

    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / f"trajectories_{scenario}.csv"
    min_speed = float("inf")
    max_speed = 0.0
    speed_sum = 0.0
    segment_count = 0
    waypoint_rows = 0

    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for i in range(num_drones):
            rows = make_one_trajectory(
                rng=rng,
                drone_index=i,
                scenario=scenario,
                area_size_m=area_size_m,
                simulation_horizon_s=simulation_horizon_s,
                flight_duration_s=flight_duration_s,
                waypoint_count=waypoint_count,
                hubs=hubs,
                weights=weights,
            )
            writer.writerows(rows)
            waypoint_rows += len(rows)
            for row in rows[:-1]:
                speed = float(row["speed_to_next_mps"])
                min_speed = min(min_speed, speed)
                max_speed = max(max_speed, speed)
                speed_sum += speed
                segment_count += 1

    metadata: Dict[str, object] = {
        "scenario": scenario,
        "seed": seed,
        "num_drones": num_drones,
        "waypoints_per_drone": waypoint_count,
        "waypoint_rows": waypoint_rows,
        "area_size_m": area_size_m,
        "simulation_horizon_s": simulation_horizon_s,
        "flight_duration_s": flight_duration_s,
        "start_time_window_s": [0.0, simulation_horizon_s - flight_duration_s],
        "waypoint_spacing_s": flight_duration_s / (waypoint_count - 1),
        "coordinate_system": "local Cartesian x/y in metres; z is altitude in metres",
        "trajectory_interpolation": "piecewise linear between consecutive waypoints",
        "hub_centres_m": hubs,
        "hub_sampling_weights": weights,
        "average_segment_speed_mps": round(speed_sum / segment_count, 6),
        "minimum_segment_speed_mps": round(min_speed, 6),
        "maximum_segment_speed_mps": round(max_speed, 6),
        "csv_file": csv_path.name,
    }
    return csv_path, metadata


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--num-drones", type=int, default=1000)
    parser.add_argument("--scenario", choices=("all",) + SCENARIOS, default="all")
    parser.add_argument("--seed", type=int, default=20261109)
    parser.add_argument("--area-size-m", type=float, default=10000.0)
    parser.add_argument("--simulation-horizon-s", type=float, default=1200.0)
    parser.add_argument("--flight-duration-s", type=float, default=600.0)
    parser.add_argument("--waypoints", type=int, default=9)
    parser.add_argument("--output-dir", type=Path, default=Path("data"))
    args = parser.parse_args()

    if args.num_drones < 2:
        parser.error("--num-drones must be at least 2")
    if args.waypoints < 2:
        parser.error("--waypoints must be at least 2")
    if args.area_size_m <= 0:
        parser.error("--area-size-m must be positive")
    if args.flight_duration_s <= 0 or args.simulation_horizon_s < args.flight_duration_s:
        parser.error("simulation horizon must be >= positive flight duration")
    return args


def main() -> None:
    args = parse_args()
    scenarios = SCENARIOS if args.scenario == "all" else (args.scenario,)
    all_metadata = []
    for scenario in scenarios:
        path, metadata = generate_scenario(
            scenario=scenario,
            num_drones=args.num_drones,
            seed=args.seed,
            area_size_m=args.area_size_m,
            simulation_horizon_s=args.simulation_horizon_s,
            flight_duration_s=args.flight_duration_s,
            waypoint_count=args.waypoints,
            output_dir=args.output_dir,
        )
        all_metadata.append(metadata)
        print(
            f"Created {path} | {metadata['num_drones']} drones | "
            f"{metadata['waypoint_rows']} waypoints | "
            f"max segment speed {metadata['maximum_segment_speed_mps']} m/s"
        )

    metadata_path = args.output_dir / "dataset_metadata.json"
    metadata_path.write_text(json.dumps(all_metadata, indent=2), encoding="utf-8")
    print(f"Created {metadata_path}")


if __name__ == "__main__":
    main()
