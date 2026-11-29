"""One result row per episode directory, plus the interval used for pass rates."""

from __future__ import annotations

import json
import math
from pathlib import Path

LIMIT_POSITION_M = 2.0
LIMIT_SPEED_MPS = 2.0
DIVERGED_POSITION_M = 20.0
DIVERGED_SPEED_MPS = 10.0


def episode_row(directory):
    """Levels L1-L4 and core numbers. Failed runs have no numbers, only levels."""
    import numpy as np

    from .problem import load_config, make_problem

    directory = Path(directory)
    manifest = json.loads((directory / "manifest.json").read_text("utf-8"))
    summary = json.loads((directory / "summary.json").read_text("utf-8"))
    spec = manifest["spec"]
    row = {k: spec[k] for k in ("case_id", "method", "navigation", "seed")}
    row.update(outcome=summary["outcome"], git_commit=manifest["git_commit"])
    if summary["outcome"] != "completed":
        row.update(official_pass=False, terminal_ok=False, soft_contact=False, diverged=True)
        return row
    config = load_config()
    problem = make_problem(config)
    score = summary["score"]
    data = np.load(directory / "series.npz")
    t, r, v, mass, force = (data[k] for k in ("t", "r", "v", "mass", "force"))
    error_r = r[-1] - np.asarray(problem.target_position_enu_m)
    error_v = v[-1] - np.asarray(problem.target_velocity_enu_mps)
    position, speed = float(np.linalg.norm(error_r)), float(np.linalg.norm(error_v))
    row.update(
        official_pass=bool(score["passed"]),
        terminal_ok=position <= LIMIT_POSITION_M and speed <= LIMIT_SPEED_MPS,
        soft_contact=score["native_contact"]["classification"] == "soft",
        diverged=position > DIVERGED_POSITION_M or speed > DIVERGED_SPEED_MPS,
        position_error_m=position,
        speed_error_mps=speed,
        end_time_s=float(t[-1]),
        fuel_used_kg=float(mass[0] - mass[-1]),
    )
    for i, axis in enumerate("enu"):
        row[f"position_error_{axis}_m"] = float(error_r[i])
        row[f"speed_error_{axis}_mps"] = float(error_v[i])

    magnitude = np.linalg.norm(force, axis=1)
    dt = np.diff(t)
    acceleration = magnitude / mass
    row["delta_v_mps"] = float(np.sum(0.5 * (acceleration[1:] + acceleration[:-1]) * dt))
    # Actual plant force against the common envelope (engine on).
    tilt = np.degrees(np.arccos(np.clip(force[:, 2] / np.maximum(magnitude, 1e-9), -1, 1)))
    outside = np.maximum(problem.thrust_min_n - magnitude, magnitude - problem.thrust_max_n)
    excess = tilt - problem.maximum_thrust_tilt_deg
    row.update(
        max_tilt_deg=float(tilt.max()),
        tilt_violation_s=float(dt[excess[:-1] > 1e-6].sum()),
        force_violation_n=float(max(outside.max(), 0.0)),
        force_violation_s=float(dt[outside[:-1] > 1.0].sum()),
        min_altitude_m=float(r[:, 2].min()),
        failed_checks=";".join(k for k, ok in score["checks"].items() if not ok),
    )
    # Commanded force is judged separately from what the plant delivered.
    command = data["g_requested"]
    size = np.linalg.norm(command, axis=1)
    row.update(
        commanded_force_violation_n=float(
            max(
                np.max(problem.thrust_min_n - size),
                np.max(size - problem.thrust_max_n),
                0.0,
            )
        ),
        saturated_min_fraction=float(np.mean(size <= problem.command_thrust_min_n + 1.0)),
        saturated_max_fraction=float(np.mean(size >= problem.thrust_max_n - 1.0)),
        fallback_ticks=int(np.sum(data["g_status"] == "fallback")),
        first_failure=next((str(x) for x in data["g_failure"] if x), ""),
        compute_p95_s=float(np.percentile(data["g_compute_s"], 95)),
        compute_max_s=float(data["g_compute_s"].max()),
        deadline_misses=int(score["guidance_deadline_misses"]),
    )
    nav_r = np.linalg.norm(data["nav_est_r"] - data["nav_truth_r"], axis=1)
    nav_v = np.linalg.norm(data["nav_est_v"] - data["nav_truth_v"], axis=1)
    row.update(
        nav_position_rmse_m=float(np.sqrt(np.mean(nav_r**2))),
        nav_position_end_m=float(nav_r[-1]),
        nav_speed_rmse_mps=float(np.sqrt(np.mean(nav_v**2))),
        nav_speed_end_mps=float(nav_v[-1]),
    )
    return row


def wilson(passed, total, z=1.959963984540054):
    """95% Wilson score interval for a pass rate."""
    if not 0 <= passed <= total or total == 0:
        raise ValueError("Need 0 <= passed <= total and total > 0")
    p = passed / total
    centre = p + z * z / (2 * total)
    half = z * math.sqrt(p * (1 - p) / total + z * z / (4 * total * total))
    scale = 1 + z * z / total
    return max(0.0, (centre - half) / scale), min(1.0, (centre + half) / scale)
