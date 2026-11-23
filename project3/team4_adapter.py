"""Small boundary adapter; importing it does not load the native simulator.

Only pass the navigation result to estimate_from_navigation. Passing PlantState
would leak truth to guidance. Team 4's ideal auxiliary mass channel must be
identified as such in the experiment configuration until a mass estimator exists.
"""

from .contracts import Estimate, Guidance, GuidanceCommand
from .frames import enu_to_ned, ned_to_enu


def estimate_from_navigation(measurement: object) -> Estimate:
    return Estimate(
        time_s=float(measurement.t),
        position_enu_m=ned_to_enu(measurement.r_ned),
        velocity_enu_mps=ned_to_enu(measurement.v_ned),
        mass_kg=float(measurement.m),
    )


def thrust_for_team4(command: GuidanceCommand) -> tuple[float, float, float]:
    return enu_to_ned(command.thrust_enu_n)


class Team4GuidanceAdapter:
    """Match Team 4's __call__(x_hat, t, memory) guidance interface.

    Guidance must already be initialized. Epoch disagreement is an error rather
    than an implicit clock reset. Attitude control remains Team 4's responsibility.
    """

    def __init__(self, guidance: Guidance) -> None:
        self.guidance = guidance

    def __call__(self, x_hat: object, t: float, memory: object):
        estimate = estimate_from_navigation(x_hat)
        if abs(estimate.time_s - float(t)) > 1e-9:
            raise ValueError("Navigation and simulator epochs disagree")
        command = self.guidance.update(estimate)
        return thrust_for_team4(command), memory


def build(ctx):
    """Team 4 Hydra factory; both developers receive the identical problem."""
    from .optimization import OptimizationGuidance
    from .problem import load_config, make_problem
    from .zem_zev import ZEMZEVGuidance

    methods = {"zem_zev": ZEMZEVGuidance, "optimization": OptimizationGuidance}
    guidance = methods[str(ctx.cfg.project3_method)]()
    guidance.initialize(make_problem(load_config()))
    return Team4GuidanceAdapter(guidance)
