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


def solve_plan(config, settings, estimate, seed):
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
    x = opti.variable(7, count + 1)
    u = opti.variable(3, count)
    physical_x = ca.repmat(ca.DM(scale), 1, count + 1) * x
    propagate = make_step(problem.model, step)
    mapped = propagate.map(count)
    following = mapped(physical_x[:, :-1], force_scale * u)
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
    magnitudes = ca.sqrt(ca.sum1(u * u))
    opti.subject_to(opti.bounded(lower / force_scale, magnitudes, upper / force_scale))
    opti.subject_to(u[2, :] >= cos(radians(tilt)) * magnitudes)
    directions = u / ca.repmat(magnitudes, 3, 1)
    vertical_count = round(settings.get("terminal_vertical_hold_s", 0.0) / step)
    if vertical_count:
        opti.subject_to(u[:2, -min(vertical_count, count) :] == 0)
    if count > 1:
        opti.subject_to(
            ca.sum1(directions[:, 1:] * directions[:, :-1]) >= cos(radians(slew) * step)
        )
    smoothness = ca.sumsqr(u[:, 1:] - u[:, :-1])
    opti.minimize(-x[6, -1] + settings["smoothness_weight"] * smoothness)

    samples = [seed.sample(float(time)) for time in times]
    opti.set_initial(x, np.array([sample[1] for sample in samples]).T / scale[:, None])
    opti.set_initial(u, np.array([sample[0] for sample in samples[:-1]]).T / force_scale)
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
    metrics, rows = check_candidate(config, estimate, times, forces)
    if not metrics["accepted"]:
        failed = ", ".join(name for name, passed in metrics["checks"].items() if not passed)
        raise PlanningError("Nonlinear rollout rejected: " + failed)
    diagnostics = {
        "solver_status": opti.stats()["return_status"],
        "iterations": int(opti.stats()["iter_count"]),
        "plan_time_s": perf_counter() - started,
        "predicted_fuel_kg": metrics["fuel_used_kg"],
        "terminal_position_error_m": metrics["terminal_position_error_m"],
        "terminal_speed_error_mps": metrics["terminal_speed_error_mps"],
    }
    return Plan(times, forces, np.asarray(rows), diagnostics)
