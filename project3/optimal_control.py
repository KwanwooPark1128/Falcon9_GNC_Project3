"""Fixed-epoch nonlinear multiple shooting with effective ENU forces."""

from dataclasses import dataclass
from math import cos, radians
from time import perf_counter

import casadi as ca
import numpy as np

from .planning import check_candidate
from .problem import make_problem
from .symbolic_model import make_step


class PlanningError(RuntimeError):
    pass


@dataclass
class Plan:
    times: np.ndarray
    forces: np.ndarray
    rollout: np.ndarray
    diagnostics: dict

    def sample(self, time):
        index = min(len(self.forces) - 1, max(0, np.searchsorted(self.times, time + 1e-9) - 1))
        state = np.array(
            [np.interp(time, self.rollout[:, 0], self.rollout[:, j]) for j in range(1, 8)]
        )
        return self.forces[index].copy(), state


def solve_plan(config, settings, estimate, seed, *, duration_bounds=None):
    started = perf_counter()
    problem = make_problem(config)
    step = config["comparison"]["guidance_period_s"]
    count = round(problem.time_to_go_s(estimate) / step)
    if count < 1 or abs(estimate.time_s + count * step - problem.terminal_time_s) > 1e-8:
        raise PlanningError("Planning epochs must match the common guidance clock")
    times = estimate.time_s + np.arange(count + 1) * step
    times[-1] = problem.terminal_time_s
    scale = np.array([5000.0, 5000.0, 5000.0, 300.0, 300.0, 300.0, estimate.mass_kg])
    force_scale = problem.thrust_max_n
    reserve = settings["force_reserve_fraction"] * (force_scale - problem.thrust_min_n)
    lower = problem.command_thrust_min_n + reserve
    upper = problem.thrust_max_n - reserve
    tilt = min(settings["planning_tilt_deg"], problem.maximum_thrust_tilt_deg)
    slew = min(settings["planning_slew_deg_s"], problem.pointing_rate_limit_deg_s)
    if not 0 < lower < upper or not 0 < tilt < 90 or slew <= 0:
        raise PlanningError("Invalid optimization tracking reserves")

    opti = ca.Opti()
    duration = problem.time_to_go_s(estimate)
    if duration_bounds is not None:
        duration = opti.variable()
        opti.subject_to(opti.bounded(duration_bounds[0], duration, duration_bounds[1]))
        opti.set_initial(duration, problem.time_to_go_s(estimate))
    planning_step = duration / count if duration_bounds is not None else step
    x = opti.variable(7, count + 1)
    magnitudes = opti.variable(1, count)
    angles = opti.variable(2, count)
    axes = ca.vertcat(ca.tan(angles), ca.DM.ones(1, count))
    directions = axes / ca.repmat(ca.sqrt(ca.sum1(axes * axes)), 3, 1)
    u = ca.repmat(magnitudes, 3, 1) * directions
    physical_x = ca.repmat(ca.DM(scale), 1, count + 1) * x
    propagate = make_step(problem.model, None if duration_bounds is not None else step)
    mapped = propagate.map(count)
    if duration_bounds is None:
        following = mapped(physical_x[:, :-1], force_scale * u)
    else:
        following = mapped(physical_x[:, :-1], force_scale * u, ca.repmat(planning_step, 1, count))
    opti.subject_to(x[:, 1:] == following / ca.repmat(ca.DM(scale), 1, count))
    initial = np.r_[estimate.position_enu_m, estimate.velocity_enu_mps, estimate.mass_kg]
    opti.subject_to(x[:, 0] == initial / scale)
    target = np.r_[problem.target_position_enu_m, problem.target_velocity_enu_mps]
    opti.subject_to(x[:6, -1] == target / scale[:6])
    opti.subject_to(
        opti.bounded(0, x[2, :], config["comparison"]["altitude_corridor_m"][1] / scale[2])
    )
    opti.subject_to(x[5, :] <= 0)
    opti.subject_to(opti.bounded(problem.model.minimum_mass_kg / scale[6], x[6, :], 1))
    opti.subject_to(opti.bounded(lower / force_scale, magnitudes, upper / force_scale))
    opti.subject_to(directions[2, :] >= cos(radians(tilt)))
    opti.subject_to(opti.bounded(-radians(tilt), angles, radians(tilt)))
    vertical_count = round(settings.get("terminal_vertical_hold_s", 0.0) / step)
    if vertical_count:
        opti.subject_to(angles[:, -min(vertical_count, count) :] == 0)
    if count > 1:
        opti.subject_to(
            ca.sum1(directions[:, 1:] * directions[:, :-1]) >= ca.cos(radians(slew) * planning_step)
        )
    if count > 2 and config["time"].get("policy") == "optimized":
        acceleration = angles[:, 2:] - 2 * angles[:, 1:-1] + angles[:, :-2]
        bound = radians(settings["planning_angular_acceleration_deg_s2"]) * planning_step**2
        opti.subject_to(opti.bounded(-bound, ca.vec(acceleration), bound))
        opti.subject_to(angles[:, 1] == angles[:, 0])
    smoothness = ca.sumsqr(u[:, 1:] - u[:, :-1])
    opti.minimize(-x[6, -1] + settings["smoothness_weight"] * smoothness)

    samples = [seed.sample(float(time)) for time in times]
    opti.set_initial(x, np.array([sample[1] for sample in samples]).T / scale[:, None])
    seed_forces = np.array([sample[0] for sample in samples[:-1]])
    opti.set_initial(magnitudes, np.linalg.norm(seed_forces, axis=1).reshape(1, -1) / force_scale)
    opti.set_initial(angles, np.arctan2(seed_forces[:, :2], seed_forces[:, 2, None]).T)
    opti.solver(
        "ipopt",
        {"expand": True, "print_time": False},
        {
            "print_level": 0,
            "sb": "yes",
            "max_iter": settings["maximum_iterations"],
            "tol": settings["solver_tolerance"],
            "acceptable_tol": settings["solver_tolerance"],
        },
    )
    try:
        solution = opti.solve()
    except RuntimeError as error:
        raise PlanningError(opti.stats().get("return_status", "Solver failed")) from error
    forces = np.asarray(solution.value(u)).reshape(3, count).T * force_scale
    if duration_bounds is not None:
        selected_duration = float(solution.value(duration))
        times = np.linspace(estimate.time_s, estimate.time_s + selected_duration, count + 1)
        states = np.asarray(solution.value(physical_x)).T
        rows = np.column_stack([times, states, np.vstack([forces, forces[-1]])])
        return Plan(
            times,
            forces,
            rows,
            {
                "solver_status": opti.stats()["return_status"],
                "continuous_duration_s": selected_duration,
                "predicted_fuel_kg": float(estimate.mass_kg - states[-1, 6]),
                "search_seed_only": True,
            },
        )
    metrics, rows = check_candidate(config, estimate, times, forces)
    if not metrics["accepted"]:
        failed = ", ".join(name for name, passed in metrics["checks"].items() if not passed)
        raise PlanningError("Nonlinear rollout rejected: " + failed)
    diagnostics = {
        "planned_terminal_time_s": float(times[-1]),
        "solver_status": opti.stats()["return_status"],
        "iterations": int(opti.stats()["iter_count"]),
        "plan_time_s": perf_counter() - started,
        "predicted_fuel_kg": metrics["fuel_used_kg"],
        "terminal_position_error_m": metrics["terminal_position_error_m"],
        "terminal_speed_error_mps": metrics["terminal_speed_error_mps"],
    }
    return Plan(times, forces, np.asarray(rows), diagnostics)
