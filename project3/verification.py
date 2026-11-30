"""Independent RK4 replay of the saved force history; no solver dependencies."""

import bisect
import hashlib
import json
import math
from pathlib import Path

from .model import physical_thrust_bounds, rk4_step
from .problem import BenchmarkNotReadyError, data_digest, load_config, make_problem
from .source_case import extract_case

ROOT = Path(__file__).resolve().parents[1]
ARTIFACTS = ROOT / "artifacts" / "project3"


def audit() -> dict:
    config = load_config()
    problem = make_problem(config)
    source = config["sources"]["CRS11_DATA"]
    matches = {
        name: hashlib.sha256((ROOT / "data/reference/crs11" / name).read_bytes()).hexdigest()
        == digest
        for name, digest in source["files"].items()
    }
    extracted = extract_case()
    geometry_matches = (
        math.dist(extracted["initial_position_enu_m"], problem.initial_estimate.position_enu_m)
        < 1e-8
        and math.dist(
            extracted["initial_velocity_enu_mps"], problem.initial_estimate.velocity_enu_mps
        )
        < 1e-8
        and extracted["event_interval_s"] == problem.terminal_time_s
    )
    return {
        "source_geometry_matches": geometry_matches,
        "benchmark_id": config["id"],
        "definition_complete": geometry_matches and all(matches.values()),
        "source_snapshot_matches": matches,
        "fixed_duration_s": problem.terminal_time_s,
        "duration_is_published_fuel_optimum": False,
        "initial_position_enu_m": problem.initial_estimate.position_enu_m,
        "initial_velocity_enu_mps": problem.initial_estimate.velocity_enu_mps,
        "initial_mass_kg": problem.initial_estimate.mass_kg,
        "common_force_bounds_n": [problem.thrust_min_n, problem.thrust_max_n],
        "reference_model": "3-DOF point mass, drag, variable mass, pressure-corrected engine",
        "guidance_implementations": (
            "Nonlinear optimization is implemented; ZEM/ZEV is a development entry point"
        ),
        "minimum_total_mass_kg": problem.model.minimum_mass_kg,
        "minimum_command_force_n": problem.command_thrust_min_n,
        "command_hold": config["comparison"]["command_hold"],
        "native_integration": (
            "project3.native runs the common C++ plant/control/navigation pipeline"
        ),
    }


def force_at(profile: dict, time_s: float) -> tuple[float, float, float]:
    """Left-held force on [t[k], t[k+1]); endpoint reports the final held force."""
    if profile.get("interpolation") != "zero_order_hold":
        raise ValueError("Only the common zero-order hold is executable")
    index = max(
        0,
        min(
            len(profile["forces_enu_n"]) - 1,
            bisect.bisect_right(profile["times_s"], time_s + 1e-10) - 1,
        ),
    )
    return tuple(profile["forces_enu_n"][index])


def integrate_profile(config: dict, profile: dict, step_s: float) -> list[tuple]:
    problem = make_problem(config)
    duration = problem.terminal_time_s
    times, forces = profile["times_s"], profile["forces_enu_n"]
    if (
        len(times) < 2
        or len(times) != len(forces) + 1
        or times[0] != 0
        or times[-1] != duration
        or not all(math.isfinite(t) for t in times)
        or not all(a < b for a, b in zip(times[:-1], times[1:], strict=True))
        or not all(len(force) == 3 and all(math.isfinite(x) for x in force) for force in forces)
    ):
        raise ValueError("Force profile must span the common epoch with finite ordered nodes")
    if step_s <= 0 or not math.isfinite(step_s):
        raise ValueError("Integration step must be positive and finite")
    count = round(duration / step_s)
    if count < 1 or abs(count * step_s - duration) > 1e-9:
        raise ValueError("Integration step must divide the fixed duration")
    if any(
        abs((b - a) / step_s - round((b - a) / step_s)) > 1e-7
        for a, b in zip(times[:-1], times[1:], strict=True)
    ):
        raise ValueError("Integration steps must align with every held-command boundary")
    estimate = problem.initial_estimate
    state = (*estimate.position_enu_m, *estimate.velocity_enu_mps, estimate.mass_kg)
    rows = []
    for index in range(count + 1):
        time_s = index * step_s
        rows.append((time_s, *state, *force_at(profile, time_s)))
        if index == count:
            break

        state = rk4_step(state, force_at(profile, time_s), step_s, problem.model)

    return rows


def profile_metrics(config: dict, rows: list[tuple], reference: bool = True) -> dict:
    problem = make_problem(config)
    limits = config["reference_numerics"]
    position_tolerance = (
        limits["terminal_position_tolerance_m"]
        if reference
        else config["evaluation"]["terminal_position_norm_m"]
    )
    velocity_tolerance = (
        limits["terminal_velocity_tolerance_mps"]
        if reference
        else config["evaluation"]["terminal_speed_mps"]
    )
    last = rows[-1]
    position_error = math.dist(last[1:4], problem.target_position_enu_m)
    velocity_error = math.dist(last[4:7], problem.target_velocity_enu_mps)
    coast_allowed = not reference and config["time"].get("policy") == "optimized"
    cutoff_time = config["time"].get("commanded_cutoff_time_s")
    engine_rows = [
        row
        for row in rows
        if not (
            coast_allowed
            and cutoff_time is not None
            and row[0] >= cutoff_time - 1e-9
            and sum(x * x for x in row[8:11]) < 1e-12
        )
    ]
    magnitudes = [math.sqrt(sum(x * x for x in row[8:11])) for row in engine_rows]
    tilts = [
        math.degrees(math.acos(max(-1.0, min(1.0, row[10] / magnitude))))
        if magnitude > 0
        else 180.0
        for row, magnitude in zip(engine_rows, magnitudes, strict=True)
    ]
    common_violation = max(
        (
            max(problem.thrust_min_n - value, value - problem.thrust_max_n, 0.0)
            for value in magnitudes
        ),
        default=0.0,
    )
    physical_violation = max(
        (
            max(low - value, value - high, 0.0)
            for row, value in zip(engine_rows, magnitudes, strict=True)
            for low, high in [physical_thrust_bounds(row[3], problem.model)]
        ),
        default=0.0,
    )
    ground_tolerance = limits["ground_tolerance_m"]
    checks = {
        "terminal_position": position_error <= position_tolerance,
        "terminal_velocity": velocity_error <= velocity_tolerance,
        "common_thrust_bounds": common_violation <= limits["constraint_tolerance_n"],
        "physical_thrust_bounds": physical_violation <= limits["constraint_tolerance_n"],
        "thrust_tilt": max(tilts, default=0.0) <= problem.maximum_thrust_tilt_deg + 1e-6,
        "above_ground": min(row[3] for row in rows) >= -ground_tolerance,
        "below_start_altitude": max(row[3] for row in rows) <= rows[0][3] + ground_tolerance,
        "monotonic_descent": max(row[6] for row in rows)
        <= limits["terminal_velocity_tolerance_mps"],
        "dry_mass": min(row[7] for row in rows) >= problem.model.minimum_mass_kg,
    }
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "terminal_position_error_m": position_error,
        "terminal_speed_error_mps": velocity_error,
        "terminal_state_enu_si": list(last[1:8]),
        "fuel_used_kg": rows[0][7] - last[7],
        "minimum_altitude_m": min(row[3] for row in rows),
        "thrust_minimum_n": min(magnitudes, default=0.0),
        "thrust_maximum_n": max(magnitudes, default=0.0),
        "maximum_thrust_tilt_deg": max(tilts, default=0.0),
        "common_bound_violation_n": common_violation,
        "physical_bound_violation_n": physical_violation,
        "interpretation": (
            "Offline 3-DOF feasibility check; "
            "not a flight reconstruction or completed guidance comparison"
        ),
    }


def replay(config: dict | None = None, step_s: float | None = None) -> dict:
    config = config or load_config()
    path = ARTIFACTS / "reference_controls.json"
    if not path.exists():
        raise BenchmarkNotReadyError("Generate the offline reference before replaying it")
    profile = json.loads(path.read_text(encoding="utf-8"))
    if profile["config_sha256"] != data_digest(config):
        raise ValueError("Saved controls belong to a different configuration")
    if step_s is None:
        step_s = config["reference_numerics"]["verification_step_s"]
    metrics = profile_metrics(config, integrate_profile(config, profile, step_s))
    return {"integration_step_s": step_s, **metrics}
