"""Development fixture: track the saved feasible plan, not a submitted guidance law."""

import bisect
import json

from .contracts import GuidanceCommand
from .engine import bounded_force
from .verification import ARTIFACTS, force_at


class ReferenceGuidance:
    def __init__(self, config=None):
        from .problem import load_config

        self.config = config or load_config()

    def initialize(self, problem):
        self.problem = problem
        self.profile = json.loads(
            (ARTIFACTS / "reference_controls.json").read_text(encoding="utf-8")
        )
        from .problem import data_digest

        if self.profile["config_sha256"] != data_digest(self.config):
            raise ValueError("Regenerate the reference for this exact configuration first")
        # Independent verified rollout, used only as a reference trajectory.
        import csv

        with (ARTIFACTS / "reference_rollout.csv").open(encoding="utf-8", newline="") as stream:
            self.rows = [[float(v) for v in row] for row in list(csv.reader(stream))[1:]]
        self.times = [row[0] for row in self.rows]

    def update(self, estimate):
        time = estimate.time_s
        index = max(0, min(len(self.rows) - 2, bisect.bisect_right(self.times, time) - 1))
        weight = (time - self.times[index]) / (self.times[index + 1] - self.times[index])
        row = [
            a + weight * (b - a)
            for a, b in zip(self.rows[index], self.rows[index + 1], strict=True)
        ]
        force = force_at(self.profile, time)
        # Shared, declared integration-test gains; not an online trajectory solver.
        gains = self.config["integration_fixture"]
        kp, kd = gains["position_gains_s2"], gains["velocity_gains_s1"]
        requested = tuple(
            force[j]
            + estimate.mass_kg
            * (
                kp[j] * (row[1 + j] - estimate.position_enu_m[j])
                + kd[j] * (row[4 + j] - estimate.velocity_enu_mps[j])
            )
            for j in range(3)
        )
        applied = bounded_force(requested, self.problem)
        return GuidanceCommand(
            applied,
            "reference",
            {
                "purpose": "integration fixture, not optimization or ZEM/ZEV",
                "raw_force_norm_n": sum(x * x for x in requested) ** 0.5,
            },
        )
