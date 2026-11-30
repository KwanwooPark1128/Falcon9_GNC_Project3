"""Reduced-space conic SQP corrections with independent nonlinear acceptance."""

from math import cos, radians, sin
from time import perf_counter

import casadi as ca
import clarabel
import numpy as np
from scipy import sparse
from threadpoolctl import ThreadpoolController

from .optimal_control import Plan, PlanningError
from .planning import check_candidate
from .problem import make_problem
from .symbolic_model import make_step


class RealtimePlanner:
    def __init__(self, config, settings):
        self.threadpools = ThreadpoolController()
        self.config = config
        self.settings = settings
        self.problem = make_problem(config)
        self.step = config["comparison"]["guidance_period_s"]
        model_step = make_step(self.problem.model, self.step)
        x, u = ca.SX.sym("x", 7), ca.SX.sym("u", 3)
        following = model_step(x, u)
        derivative = ca.Function(
            "step_jacobian", [x, u], [ca.jacobian(following, x), ca.jacobian(following, u)]
        )
        self.functions = {}
        count = round(self.problem.terminal_time_s / self.step)
        self.variable_time = config["time"].get("policy") == "optimized"
        if self.variable_time:
            self.time_bounds = config["time"]["selection"]["necessary_bounds_s"]
            count = int(np.ceil(self.time_bounds[1] / self.step))
        stride = round(settings["replan_period_s"] / self.step)
        if stride < 1 or abs(stride * self.step - settings["replan_period_s"]) > 1e-9:
            raise ValueError("Replan period must contain whole guidance periods")
        if not 0 < settings["qp_time_limit_s"] < self.step:
            raise ValueError("QP budget must fit inside the guidance period")
        if settings["correction_knots"] < 2 or settings["correction_trust_region"] <= 0:
            raise ValueError("Invalid correction basis or trust region")
        if not 0 <= settings["correction_reserve_fraction"] <= 1:
            raise ValueError("Invalid correction reserve")
        for n in range(count, 0, -1 if self.variable_time else -stride):
            self.functions[n] = (model_step.mapaccum(n), derivative.map(n))
        warm = clarabel.DefaultSettings()
        warm.verbose = False
        clarabel.DefaultSolver(
            sparse.eye(1, format="csc"),
            np.zeros(1),
            sparse.eye(1, format="csc"),
            np.ones(1),
            [clarabel.NonnegativeConeT(1)],
            warm,
        ).solve()

    def _linearize(self, estimate, seed, terminal_time_s=None):
        p = self.problem
        force_scale = p.thrust_max_n
        terminal_time = p.terminal_time_s if terminal_time_s is None else terminal_time_s
        count = round((terminal_time - estimate.time_s) / self.step)
        if (
            count not in self.functions
            or abs(estimate.time_s + count * self.step - terminal_time) > 1e-8
        ):
            raise PlanningError("Replan epoch is outside the prepared guidance grid")
        rollout, derivatives = self.functions[count]
        times = estimate.time_s + np.arange(count + 1) * self.step
        times[-1] = terminal_time
        sample_times = times[:-1]
        if self.variable_time:
            sample_times = estimate.time_s + (sample_times - estimate.time_s) * (
                (seed.times[-1] - estimate.time_s) / (terminal_time - estimate.time_s)
            )
        indices = np.searchsorted(seed.times, sample_times + 1e-9, side="right") - 1
        forces = seed.forces[np.clip(indices, 0, len(seed.forces) - 1)].copy()
        vertical = (
            times[:-1]
            >= terminal_time - self.settings.get("correction_vertical_hold_s", 0.0) - 1e-9
        )
        if self.variable_time:
            forces[vertical, :2] = 0.0
        initial = np.r_[estimate.position_enu_m, estimate.velocity_enu_mps, estimate.mass_kg]
        states = np.asarray(rollout(initial, forces.T)).T
        nodes = self.settings["correction_knots"]
        basis = np.array(
            [
                np.interp(np.linspace(0, 1, count), np.linspace(0, 1, nodes), row)
                for row in np.eye(nodes)
            ]
        ).T
        design = np.kron(basis, np.eye(3)).reshape(count, 3, 3 * nodes)
        design[vertical, :2, :] = 0.0
        a, b = derivatives(np.vstack([initial, states[:-1]]).T, forces.T)
        a = np.asarray(a).reshape(7, count, 7).transpose(1, 0, 2)
        b = np.asarray(b).reshape(7, count, 3).transpose(1, 0, 2)
        jacobian = np.empty((count, 7, 3 * nodes))
        sensitivity = np.zeros((7, 3 * nodes))
        for k in range(count):
            sensitivity = a[k] @ sensitivity + b[k] @ (force_scale * design[k])
            jacobian[k] = sensitivity

        return times, forces, states, design, jacobian

    def _conic_subproblem(
        self, estimate, forces, states, design, jacobian, reserve_fraction=None, deadline=None
    ):
        p = self.problem
        force_scale = p.thrust_max_n
        variables = design.shape[2]
        scale = np.array([5000.0, 5000.0, 5000.0, 300.0, 300.0, 300.0, estimate.mass_kg])
        target = np.r_[p.target_position_enu_m, p.target_velocity_enu_mps]
        equality = jacobian[-1, :6] / scale[:6, None]
        rhs = (target - states[-1, :6]) / scale[:6]
        normalized = forces / force_scale
        magnitude = np.linalg.norm(normalized, axis=1)
        direction = normalized / magnitude[:, None]
        norm_jac = np.einsum("ni,nij->nj", direction, design)
        reserve = self.settings["force_reserve_fraction"] * (force_scale - p.thrust_min_n)
        reserve *= (
            self.settings["correction_reserve_fraction"]
            if reserve_fraction is None
            else reserve_fraction
        )
        low = (p.command_thrust_min_n + reserve) / force_scale
        high = (p.thrust_max_n - reserve) / force_scale
        tilt_limit = self.settings.get("correction_tilt_deg", self.settings["planning_tilt_deg"])
        tilt = cos(radians(tilt_limit))
        matrices = [norm_jac, -norm_jac, tilt * norm_jac - design[:, 2, :]]
        bounds = [high - magnitude, magnitude - low, normalized[:, 2] - tilt * magnitude]
        direction_jac = (design - direction[:, :, None] * norm_jac[:, None, :]) / magnitude[
            :, None, None
        ]
        difference = np.diff(direction, axis=0)
        difference_jac = np.diff(direction_jac, axis=0)
        chord = 2 * sin(radians(self.settings["planning_slew_deg_s"]) * self.step / 2)
        for channel, limit, sign in [
            (2, 0, -1),
            (2, self.config["comparison"]["altitude_corridor_m"][1], 1),
            (5, 0, 1),
            (6, p.model.minimum_mass_kg, -1),
        ]:
            matrices.append(sign * jacobian[:, channel, :] / scale[channel])
            bounds.append(sign * (limit - states[:, channel]) / scale[channel])
        matrices.extend([np.eye(variables), -np.eye(variables)])
        bounds.extend([np.full(variables, self.settings["correction_trust_region"])] * 2)
        inequality = np.vstack(matrices)
        limits = np.concatenate(bounds)
        reachable = self.settings["correction_trust_region"] * np.sum(np.abs(inequality), axis=1)
        active = limits < reachable + 1e-9
        blocks = [equality, inequality[active]]
        values = [rhs, limits[active]]
        cones = [clarabel.ZeroConeT(6), clarabel.NonnegativeConeT(sum(active))]
        for delta, derivative in zip(difference, difference_jac, strict=True):
            reachable_norm = (
                np.linalg.norm(delta)
                + self.settings["correction_trust_region"]
                * np.linalg.norm(derivative, axis=0).sum()
            )
            if reachable_norm <= chord - 1e-12:
                continue
            blocks.append(np.vstack([np.zeros(variables), -derivative]))
            values.append(np.r_[chord, delta])
            cones.append(clarabel.SecondOrderConeT(4))
        matrix = sparse.csc_matrix(np.vstack(blocks))
        bound = np.concatenate(values)
        q = -jacobian[-1, 6] / estimate.mass_kg
        changes = np.diff(design, axis=0).reshape(-1, variables)
        smoothness = self.settings["smoothness_weight"]
        q += 2 * smoothness * changes.T @ np.diff(normalized, axis=0).ravel()
        quadratic = sparse.csc_matrix(
            self.settings["qp_regularization"] * np.eye(variables)
            + 2 * smoothness * changes.T @ changes
        )
        if self.variable_time:
            acceleration = np.diff(direction, n=2, axis=0).ravel() / self.step**2
            acceleration_jac = (
                np.diff(direction_jac, n=2, axis=0).reshape(-1, variables) / self.step**2
            )
            weight = self.settings["pointing_acceleration_weight"]
            q += 2 * weight * acceleration_jac.T @ acceleration
            quadratic += sparse.csc_matrix(2 * weight * acceleration_jac.T @ acceleration_jac)
        if self.variable_time:
            # Elastic terminal equations keep an intermediate SQP step feasible.
            # Nonlinear acceptance below still bounds every terminal residual.
            matrix = sparse.hstack(
                [
                    matrix,
                    sparse.vstack(
                        [-sparse.diags(1 / scale[:6]), sparse.csc_matrix((matrix.shape[0] - 6, 6))]
                    ),
                ],
                format="csc",
            )
            quadratic = sparse.block_diag(
                [
                    quadratic,
                    sparse.diags(
                        np.asarray(self.settings["elastic_terminal_weights"], dtype=float)
                    ),
                ],
                format="csc",
            )
            q = np.r_[q, np.zeros(6)]
        options = clarabel.DefaultSettings()
        options.verbose = False
        options.max_threads = 1
        options.max_iter = 80
        options.time_limit = (
            self.settings["qp_time_limit_s"] if deadline is not None else float("inf")
        )
        if deadline is not None:
            available = deadline - perf_counter() - 0.004
            if available <= 0:
                raise PlanningError("Real-time planning budget exhausted")
            options.time_limit = min(options.time_limit, available)
        options.tol_gap_abs = 1e-7
        options.tol_feas = 1e-7
        solver = clarabel.DefaultSolver(
            quadratic,
            q,
            matrix,
            bound,
            cones,
            options,
        )
        result = solver.solve()
        if str(result.status) not in {"Solved", "AlmostSolved"}:
            raise PlanningError("Real-time QP: " + str(result.status))
        return result

    def solve(self, estimate, seed):
        with self.threadpools.limit(limits=1, user_api="blas"):
            return self._solve(estimate, seed)

    def prepare(self, estimate, seed):
        """Correct the initial plan before flight, without a flight-time deadline."""
        with self.threadpools.limit(limits=1, user_api="blas"):
            plan = self._solve_at_time(estimate, seed, float(seed.times[-1]), deadline=None)
        plan.diagnostics["planned_terminal_time_s"] = float(plan.times[-1])
        return plan

    def _solve(self, estimate, seed):
        started = perf_counter()
        deadline = started + self.settings["planning_budget_s"]
        terminal = float(seed.times[-1]) if self.variable_time else self.problem.terminal_time_s
        candidates = [terminal]
        if self.variable_time:
            shift = self.settings["online_time_step_s"]
            candidates += [
                round((terminal + shift) / self.step) * self.step,
                round((terminal - shift) / self.step) * self.step,
            ]
            candidates = [t for t in candidates if self.time_bounds[0] <= t <= self.time_bounds[1]]
        failure = None
        for end_time in candidates:
            if perf_counter() >= deadline - 0.008:
                break
            try:
                plan = self._solve_at_time(estimate, seed, end_time, deadline)
            except PlanningError as error:
                failure = error
                continue
            plan.diagnostics.update(
                planned_terminal_time_s=float(end_time), plan_time_s=perf_counter() - started
            )
            return plan
        raise failure or PlanningError("Real-time planning budget exhausted")

    def _solve_at_time(self, estimate, seed, terminal_time_s, deadline):
        started = perf_counter()
        used_reserve = self.settings["correction_reserve_fraction"]
        p = self.problem
        for iteration in range(3):
            times, forces, states, design, jacobian = self._linearize(
                estimate, seed, terminal_time_s
            )
            try:
                result = self._conic_subproblem(
                    estimate,
                    forces,
                    states,
                    design,
                    jacobian,
                    reserve_fraction=used_reserve,
                    deadline=deadline,
                )
            except PlanningError as error:
                minimum_reserve = self.settings.get("minimum_correction_reserve_fraction", 0.0)
                if "PrimalInfeasible" not in str(error) or used_reserve <= minimum_reserve:
                    raise
                used_reserve = minimum_reserve
                result = self._conic_subproblem(
                    estimate,
                    forces,
                    states,
                    design,
                    jacobian,
                    reserve_fraction=used_reserve,
                    deadline=deadline,
                )
            candidate = forces + p.thrust_max_n * np.einsum(
                "nij,j->ni", design, result.x[: design.shape[2]]
            )
            try:
                candidate_config = {
                    **self.config,
                    "time": {**self.config["time"], "duration_s": terminal_time_s},
                }
                if self.variable_time:
                    candidate_config["reference_numerics"] = {
                        **self.config["reference_numerics"],
                        "terminal_position_tolerance_m": self.settings[
                            "online_terminal_position_tolerance_m"
                        ],
                        "terminal_velocity_tolerance_mps": self.settings[
                            "online_terminal_speed_tolerance_mps"
                        ],
                    }
                metrics, rows = check_candidate(
                    candidate_config, estimate, times, candidate, backend="native"
                )
            except (ValueError, OverflowError) as error:
                raise PlanningError("Invalid nonlinear rollout: " + str(error)) from error
            unit = candidate / np.linalg.norm(candidate, axis=1)[:, None]
            slew = (
                np.degrees(np.arccos(np.clip(np.sum(unit[1:] * unit[:-1], axis=1), -1, 1)))
                / self.step
            )
            slew_ok = not len(slew) or slew.max() <= p.pointing_rate_limit_deg_s + 1e-4
            height_error = abs(float(rows[-1][3]) - p.target_position_enu_m[2])
            height_ok = (
                not self.variable_time
                or height_error
                <= self.settings["online_terminal_height_fraction"] * p.target_position_enu_m[2]
            )
            if metrics["accepted"] and slew_ok and height_ok:
                break
            if iteration == 2 or (deadline is not None and perf_counter() >= deadline - 0.008):
                failed = [k for k, v in metrics["checks"].items() if not v]
                if not slew_ok:
                    failed.append("pointing_slew")
                if not height_ok:
                    failed.append("terminal_height")
                raise PlanningError("Real-time nonlinear replay rejected: " + ", ".join(failed))
            seed = Plan(times, candidate, np.asarray(rows), {})
        diagnostics = {
            "reserve_fraction_used": used_reserve,
            "sqp_iterations": iteration + 1,
            "planned_slew_max_deg_s": float(slew.max()) if len(slew) else 0.0,
            "solver_status": str(result.status),
            "iterations": int(result.iterations),
            "plan_time_s": perf_counter() - started,
            "predicted_fuel_kg": float(metrics["fuel_used_kg"]),
            "terminal_position_error_m": metrics["terminal_position_error_m"],
            "terminal_speed_error_mps": metrics["terminal_speed_error_mps"],
            "terminal_height_error_m": height_error,
        }
        return Plan(times, candidate, np.asarray(rows), diagnostics)
