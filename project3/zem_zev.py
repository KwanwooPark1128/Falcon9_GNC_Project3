"""Owner: Jaehyun. Shared input/output and the fixed-time problem are ready.

Return thrust FORCE in ENU, using estimates and the absolute terminal epoch.
Keep ZEM, ZEV, raw acceleration, and saturation diagnostics in the result log.
"""

from .contracts import Estimate, GuidanceCommand, LandingProblem
from .problem import load_config


class ZEMZEVGuidance:
    def __init__(self, config: dict | None = None) -> None:
        self.config = config or load_config()

    def initialize(self, problem: LandingProblem) -> None:
        self.problem = problem

    def update(self, estimate: Estimate) -> GuidanceCommand:
        raise NotImplementedError("Project 3 ZEM/ZEV development entry point")
