"""Nonlinear candidate validation for optimization development.

Forces are effective ENU thrust in N, held on the supplied absolute time grid.
This checker uses the shared physics, not a solver's relaxed/slack variables.
"""

from dataclasses import asdict
from math import isfinite

from .model import rk4_step
from .problem import make_problem
from .verification import profile_metrics


def check_candidate(config, estimate, times_s, forces_enu_n, *, step_s=0.01, backend="python"):
    problem = make_problem(config)
    if len(forces_enu_n) == 0 or len(times_s) != len(forces_enu_n) + 1:
        raise ValueError("Supply one force per held-command interval")
    if not all(isfinite(value) for value in times_s):
        raise ValueError("Candidate epochs must be finite")
    if abs(times_s[0] - estimate.time_s) > 1e-9:
        raise ValueError("Candidate must start at the current estimate epoch")
    if abs(times_s[-1] - problem.terminal_time_s) > 1e-9:
        raise ValueError("Candidate must end at the common absolute terminal epoch")
    if step_s <= 0 or not isfinite(step_s):
        raise ValueError("Integration step must be positive and finite")
    state = (*estimate.position_enu_m, *estimate.velocity_enu_mps, estimate.mass_kg)
    rows = []
    period = config["comparison"]["guidance_period_s"]
    intervals = []
    for start, end, force in zip(times_s[:-1], times_s[1:], forces_enu_n, strict=True):
        start, end = float(start), float(end)
        expected = min(period, problem.terminal_time_s - start)
        if expected <= 0 or abs(end - start - expected) > 1e-9:
            raise ValueError("Candidate intervals must match the guidance command hold")
        force = tuple(float(value) for value in force)
        if len(force) != 3 or not all(isfinite(value) for value in force):
            raise ValueError("Expected finite ENU forces in N")
        intervals.append((start, end, force))
    if backend == "native":
        from _rlv_sim_native import rollout_point_mass

        from .native_validation import profile_metrics as native_metrics

        rows = rollout_point_mass(
            asdict(problem.model),
            state,
            list(map(float, times_s)),
            [force for _, _, force in intervals],
            step_s,
        )
        result = native_metrics(config, rows)
    elif backend == "python":
        rows = _python_rollout(state, intervals, step_s, problem.model)
        result = profile_metrics(config, rows)
    else:
        raise ValueError("Unknown candidate rollout backend")
    result["accepted"] = result["passed"]
    return result, rows


def _python_rollout(state, intervals, step_s, model):
    rows = []
    for start, end, force in intervals:
        time = start
        while time < end - 1e-10:
            rows.append((time, *state, *force))
            step = min(step_s, end - time)
            state = rk4_step(state, force, step, model)
            time += step
    rows.append((intervals[-1][1], *state, *force))
    return rows
