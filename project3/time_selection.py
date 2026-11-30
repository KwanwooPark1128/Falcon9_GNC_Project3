"""Preflight time optimization, followed by exact guidance-grid refinement."""

import json
from functools import lru_cache
from math import ceil, cos, floor, radians, sqrt
from pathlib import Path
from time import perf_counter

from .model import atmosphere
from .problem import data_digest, load_config, make_problem, planning_config

CACHE = Path(__file__).resolve().parents[1] / "results" / "time_selection"


def duration_bounds(config):
    problem = make_problem(config)
    initial = problem.initial_estimate
    model = problem.model
    height = initial.position_enu_m[2] - problem.target_position_enu_m[2]
    down_speed = -initial.velocity_enu_mps[2]
    gravity = model.gravity_mu_m3ps2 / model.gravity_radius_m**2
    minimum_up_acceleration = (
        problem.thrust_min_n * cos(radians(problem.maximum_thrust_tilt_deg)) / initial.mass_kg
        - gravity
    )
    if height <= 0 or down_speed <= 0 or minimum_up_acceleration <= 0:
        raise ValueError("Time bounds require the positive-deceleration terminal landing case")
    pressure, _ = atmosphere(config["comparison"]["altitude_corridor_m"][1], model)
    minimum_flow = (problem.thrust_min_n + pressure * model.nozzle_exit_area_m2) / (
        model.vacuum_specific_impulse_s * model.standard_gravity_mps2
    )
    fuel_time = (initial.mass_kg - model.minimum_mass_kg) / minimum_flow
    return height / down_speed, min(sqrt(2 * height / minimum_up_acceleration), fuel_time)


@lru_cache(maxsize=4)
def _select(config_json, settings_json):
    from .optimal_control import PlanningError, solve_plan
    from .optimization import OptimizationGuidance

    started = perf_counter()
    config, settings = json.loads(config_json), json.loads(settings_json)
    settings.update(settings.pop("optimized_time", {}))
    problem = make_problem(config)
    guidance = OptimizationGuidance(config)
    powered_case = planning_config(
        {**config, "time": {**config["time"], "policy": "optimized"}}, settings
    )
    bounds = duration_bounds(powered_case)
    search = solve_plan(
        powered_case, settings, problem.initial_estimate, guidance._seed(), duration_bounds=bounds
    )
    continuous = float(search.times[-1])
    step = config["comparison"]["guidance_period_s"]
    candidates = sorted(
        {floor(continuous / step), ceil(continuous / step), ceil(continuous / step) + 1}
    )
    accepted, attempts = [], []
    for ticks in candidates:
        if not bounds[0] <= ticks * step <= bounds[1]:
            continue
        candidate = {**config, "time": {**config["time"], "duration_s": ticks * step}}
        try:
            plan = solve_plan(
                planning_config(
                    {**candidate, "time": {**candidate["time"], "policy": "optimized"}}, settings
                ),
                settings,
                problem.initial_estimate,
                search,
            )
        except PlanningError as error:
            attempts.append({"duration_s": ticks * step, "accepted": False, "reason": str(error)})
            continue
        attempts.append(
            {
                "duration_s": ticks * step,
                "accepted": True,
                "fuel_kg": plan.diagnostics["predicted_fuel_kg"],
            }
        )
        accepted.append((plan.diagnostics["predicted_fuel_kg"], ticks * step))
    if not accepted:
        raise PlanningError("No independently validated guidance-grid time candidate")
    _, selected = min(accepted)
    cutoff_height = (
        powered_case["target"]["position_enu_m"][2] - config["target"]["position_enu_m"][2]
    )
    gravity = config["model"]["gravity_mu_m3ps2"] / config["model"]["gravity_radius_m"] ** 2
    config["time"] = {
        **config["time"],
        "policy": "optimized",
        "reference_duration_s": config["time"]["duration_s"],
        "duration_s": selected,
        "basis": (
            "Locally fuel-optimized powered-phase cutoff, refined to the 0.1 s guidance grid, "
            "followed by unpowered touchdown; actual touchdown is event-terminated."
        ),
        "selection": {
            "necessary_bounds_s": list(bounds),
            "continuous_duration_s": continuous,
            "candidates": attempts,
            "search_time_s": perf_counter() - started,
            "global_optimality_claimed": False,
            "cutoff_height_m": cutoff_height,
            "nominal_coast_duration_s": sqrt(2 * cutoff_height / gravity),
        },
    }
    return json.dumps(config, sort_keys=True)


def resolve_case(config_path, time_policy):
    config = load_config(config_path)
    if time_policy == "fixed":
        if config["time"].get("policy") == "optimized":
            raise ValueError("Select the original comparison config for --time-policy fixed")
        return Path(config_path).resolve()
    if time_policy != "optimized":
        raise ValueError("Unknown terminal-time policy")
    from .optimization import SETTINGS

    if config["time"].get("policy") == "optimized":
        return Path(config_path).resolve()
    result = _select(json.dumps(config, sort_keys=True), SETTINGS.read_text(encoding="utf-8"))
    case = json.loads(result)
    CACHE.mkdir(parents=True, exist_ok=True)
    path = CACHE / (data_digest(case) + ".json")
    path.write_text(json.dumps(case, indent=2) + "\n", encoding="utf-8")
    return path
