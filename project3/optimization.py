"""Receding-horizon fuel optimization with held-force trajectory tracking."""

import json
from pathlib import Path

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
        self.next_plan_s = 0.0
        self.failure = None
        self.solve_count = 0

    def _seed(self):
        import numpy as np

        from .optimal_control import Plan
        from .verification import ARTIFACTS

        profile = json.loads((ARTIFACTS / "reference_controls.json").read_text(encoding="utf-8"))
        # Saved controls initialize the NLP; only a newly solved, checked plan is executed.
        rows = np.loadtxt(ARTIFACTS / "reference_rollout.csv", delimiter=",", skiprows=1)
        return Plan(np.asarray(profile["times_s"]), np.asarray(profile["forces_enu_n"]), rows, {})

    def update(self, estimate):
        from .optimal_control import PlanningError, solve_plan

        remaining = self.problem.time_to_go_s(estimate)
        if remaining <= 1e-9:
            return GuidanceCommand((0, 0, 0), "terminal")
        replan = estimate.time_s >= self.next_plan_s - 1e-9 and (
            self.plan is None or remaining >= self.settings["minimum_replan_horizon_s"]
        )
        if replan:
            self.solve_count += 1
            try:
                self.plan = solve_plan(
                    self.config, self.settings, estimate, self.plan or self._seed()
                )
                self.failure = None
            except PlanningError as error:
                self.failure = str(error)
            self.next_plan_s = estimate.time_s + self.settings["replan_period_s"]
        if self.plan is None:
            return GuidanceCommand(
                bounded_force((0, 0, self.problem.command_thrust_min_n), self.problem),
                "solver_failed",
                {
                    "reason": self.failure or "No accepted plan",
                    "settings_sha256": self.settings_sha256,
                },
            )
        force, target = self.plan.sample(estimate.time_s)
        kp = self.settings["position_gains_s2"]
        kd = self.settings["velocity_gains_s1"]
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
                "settings_sha256": self.settings_sha256,
                "plan_epoch_s": float(self.plan.times[0]),
                "failure": self.failure or "",
            },
        )
