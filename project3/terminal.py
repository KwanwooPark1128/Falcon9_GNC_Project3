"""One-burn terminal shooting and a scheduled, irreversible engine cutoff."""

from dataclasses import asdict
from math import ceil, cos, radians

import numpy as np

from sim.contact import SOFT_SINK_MPS

from .engine import bounded_force
from .optimal_control import PlanningError
from .problem import make_problem


class TerminalShooting:
    def __init__(self, config, settings):
        self.config, self.settings = config, settings
        self.problem = make_problem(config)
        self.model = asdict(self.problem.model)
        self.step = config["comparison"]["guidance_period_s"]
        self.control_step = config["comparison"]["control_period_s"]
        self.cutoff_time_s = None
        self.failure = None

    def _stop(self, estimate, times, directions, magnitude):
        from _rlv_sim_native import rollout_point_mass

        rows = rollout_point_mass(
            self.model,
            [*estimate.position_enu_m, *estimate.velocity_enu_mps, estimate.mass_kg],
            times.tolist(),
            (magnitude * directions).tolist(),
            0.01,
        )
        crossing = np.flatnonzero(rows[:, 6] >= 0)
        if not len(crossing):
            raise PlanningError("Terminal rollout cannot arrest descent within its horizon")
        k = int(crossing[0])
        if k == 0:
            return float(rows[0, 3]), rows
        fraction = -rows[k - 1, 6] / (rows[k, 6] - rows[k - 1, 6])
        interval = rows[k, 0] - rows[k - 1, 0]
        height = rows[k - 1, 3] + 0.5 * rows[k - 1, 6] * fraction * interval
        return float(height), rows

    def solve(self, estimate, plan, requested):
        p = self.problem
        gravity = p.model.gravity_mu_m3ps2 / p.model.gravity_radius_m**2
        down_speed = max(0.0, -estimate.velocity_enu_mps[2])
        minimum_acceleration = (
            p.command_thrust_min_n
            * cos(radians(self.settings["tracking_tilt_deg"]))
            / estimate.mass_kg
            - gravity
        )
        count = max(2, ceil((down_speed / minimum_acceleration + 0.2) / self.step))
        times = estimate.time_s + np.arange(count + 1) * self.step
        indices = np.searchsorted(plan.times, times[:-1] + 1e-9, side="right") - 1
        forces = plan.forces[np.clip(indices, 0, len(plan.forces) - 1)]
        directions = forces / np.linalg.norm(forces, axis=1)[:, None]
        # Throttle feedback must not turn a small lateral correction into a large tilt.
        steering = np.asarray(
            bounded_force(
                (*requested[:2], float(forces[0, 2])),
                p,
                maximum_tilt_deg=self.settings["tracking_tilt_deg"],
            )
        )
        directions[0] = steering / np.linalg.norm(steering)
        target = p.target_position_enu_m[2]
        lower, upper = p.command_thrust_min_n, p.thrust_max_n
        low_height, low_rows = self._stop(estimate, times, directions, lower)
        high_height, high_rows = self._stop(estimate, times, directions, upper)
        if low_height >= target:
            magnitude, rows, stop_height = lower, low_rows, low_height
        elif high_height <= target:
            magnitude, rows, stop_height = upper, high_rows, high_height
        else:
            for _ in range(self.settings["terminal_shooting_iterations"]):
                magnitude = (lower + upper) / 2
                stop_height, rows = self._stop(estimate, times, directions, magnitude)
                if (
                    abs(stop_height - target)
                    <= self.config["reference_numerics"]["ground_tolerance_m"] / 10
                ):
                    break
                if stop_height < target:
                    lower = magnitude
                else:
                    upper = magnitude

        sigma_position = np.asarray(estimate.position_std_enu_m or (0, 0, 0))
        sigma_velocity = np.asarray(estimate.velocity_std_enu_mps or (0, 0, 0))
        confidence = self.settings["terminal_confidence_sigma"]
        ticks = np.arange(round(self.step / self.control_step) + 1)
        cutoff_times = estimate.time_s + ticks * self.control_step
        impact_bounds = []
        for time in cutoff_times:
            state = np.array([np.interp(time, rows[:, 0], rows[:, j]) for j in range(1, 8)])
            height_upper = max(0.0, state[2] + confidence * sigma_position[2])
            sink_upper = abs(state[5]) + confidence * sigma_velocity[2]
            horizontal_upper = np.linalg.norm(state[3:5]) + confidence * np.linalg.norm(
                sigma_velocity[:2]
            )
            impact_squared = sink_upper**2 + horizontal_upper**2 + 2 * gravity * height_upper
            impact_bounds.append(impact_squared)
            if self.cutoff_time_s is None and impact_squared <= SOFT_SINK_MPS**2:
                self.cutoff_time_s = float(time)
        if self.cutoff_time_s is None and rows[0, 6] >= 0:
            self.cutoff_time_s = estimate.time_s
            self.failure = "No safe coast cutoff before ascent"

        force = magnitude * directions[0]
        if self.cutoff_time_s is not None and self.cutoff_time_s <= estimate.time_s + 1e-9:
            force[:] = 0
        return tuple(force), {
            "phase": "terminal_shooting",
            "predicted_stop_height_m": stop_height,
            "terminal_thrust_n": magnitude,
            "minimum_predicted_impact_speed_mps": float(np.sqrt(min(impact_bounds))),
            "terminal_failure": self.failure or "",
        }
