"""Receding-horizon fuel optimization with held-force trajectory tracking."""

import json
from pathlib import Path
from time import perf_counter

from .contracts import GuidanceCommand
from .engine import bounded_force
from .problem import data_digest, load_config

SETTINGS = Path(__file__).parent / "config" / "optimization.json"


class OptimizationGuidance:
    def __init__(self, config=None):
        self.config = config or load_config()
        self.settings = json.loads(SETTINGS.read_text(encoding="utf-8"))
        self.settings_sha256 = data_digest(self.settings)

    def initialize(self, problem):
        self.problem = problem
        self.plan = None
        self.planner = None
        self.next_plan_s = 0.0
        self.failure = None
        self.solve_count = 0
        self.preparation_time_s = 0.0
        self.prepared = False

    def prepare(self):
        started = perf_counter()
        from .optimal_control import solve_plan
        from .realtime import RealtimePlanner

        initial_plan = solve_plan(
            self.config, self.settings, self.problem.initial_estimate, self._seed()
        )
        planner = RealtimePlanner(self.config, self.settings)
        accepted_plan = planner.solve(self.problem.initial_estimate, initial_plan)
        self.plan, self.planner = accepted_plan, planner
        self.prepared = True
        self.preparation_time_s = perf_counter() - started

    def _seed(self):
        import numpy as np

        from .optimal_control import Plan
        from .verification import ARTIFACTS

        profile = json.loads((ARTIFACTS / "reference_controls.json").read_text(encoding="utf-8"))
        # Saved controls initialize the NLP; only a newly solved, checked plan is executed.
        rows = np.loadtxt(ARTIFACTS / "reference_rollout.csv", delimiter=",", skiprows=1)
        return Plan(np.asarray(profile["times_s"]), np.asarray(profile["forces_enu_n"]), rows, {})

    def update(self, estimate):
        from .optimal_control import PlanningError

        remaining = self.problem.time_to_go_s(estimate)
        if remaining <= 1e-9:
            return GuidanceCommand((0, 0, 0), "terminal")
        if not self.prepared:
            raise RuntimeError("Call prepare() before the episode starts")
        replan = estimate.time_s >= self.next_plan_s - 1e-9 and (
            remaining >= self.settings["minimum_replan_horizon_s"]
        )
        if replan:
            self.solve_count += 1
            try:
                self.plan = self.planner.solve(estimate, self.plan)
                self.failure = None
            except PlanningError as error:
                self.failure = str(error)
            self.next_plan_s = estimate.time_s + self.settings["replan_period_s"]
        force, target = self.plan.sample(estimate.time_s)
        kp = self.settings["position_gains_s2"]
        kd = self.settings["velocity_gains_s1"]
        blend = min(
            1.0,
            max(
                0.0,
                (estimate.time_s - self.settings["terminal_tracking_start_s"])
                / self.settings["terminal_tracking_ramp_s"],
            ),
        )
        kp = [
            a + blend * (b - a)
            for a, b in zip(kp, self.settings["terminal_position_gains_s2"], strict=True)
        ]
        kd = [
            a + blend * (b - a)
            for a, b in zip(kd, self.settings["terminal_velocity_gains_s1"], strict=True)
        ]
        requested = tuple(
            force[j]
            + estimate.mass_kg
            * (
                kp[j] * (target[j] - estimate.position_enu_m[j])
                + kd[j] * (target[3 + j] - estimate.velocity_enu_mps[j])
            )
            for j in range(3)
        )
        return GuidanceCommand(
            bounded_force(requested, self.problem),
            "fallback" if self.failure else "ok",
            {
                **self.plan.diagnostics,
                "solve_count": self.solve_count,
                "preparation_time_s": self.preparation_time_s,
                "settings_sha256": self.settings_sha256,
                "plan_epoch_s": float(self.plan.times[0]),
                "failure": self.failure or "",
            },
        )
