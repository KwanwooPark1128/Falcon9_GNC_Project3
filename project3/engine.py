"""Net/vacuum force conversions; pressure debit is applied exactly once."""

from math import radians

from .frames import enu_to_ned
from .model import atmosphere


def vacuum_force(net_force_n: float, altitude_m: float, model) -> float:
    if net_force_n < 0:
        raise ValueError("Net thrust magnitude cannot be negative")
    pressure, _ = atmosphere(altitude_m, model)
    return net_force_n + pressure * model.nozzle_exit_area_m2


def throttle_for_force(net_force_n: float, altitude_m: float, model) -> float:
    vacuum_max = model.sea_level_thrust_max_n + (
        model.sea_level_pressure_pa * model.nozzle_exit_area_m2
    )
    return vacuum_force(net_force_n, altitude_m, model) / vacuum_max


def legacy_lcvx_inputs(problem, estimate) -> dict:
    """Arguments for Team 4 solve_pdg; caller supplies N and backend.

    That solver expects VACUUM rho_min/rho_max and subtracts ambient pressure.
    Shift the common NET envelope once, at the current frozen planning pressure.
    Its frozen-pressure/linearized dynamics remain approximations: postcheck
    returned forces with the common nonlinear model before accepting a plan.
    """
    remaining = problem.time_to_go_s(estimate)
    if remaining <= 0:
        raise ValueError("No planning horizon remains")
    model = problem.model
    pressure, _ = atmosphere(estimate.position_enu_m[2], model)
    debit = pressure * model.nozzle_exit_area_m2
    return {
        "r0": enu_to_ned(estimate.position_enu_m),
        "v0": enu_to_ned(estimate.velocity_enu_mps),
        "m0": estimate.mass_kg,
        "g": enu_to_ned(problem.gravity_enu_mps2),
        "alpha": 1 / (model.vacuum_specific_impulse_s * model.standard_gravity_mps2),
        "rho_min": problem.command_thrust_min_n + debit,
        "rho_max": problem.thrust_max_n + debit,
        "m_dry": model.minimum_mass_kg,
        "tf": remaining,
        "target": enu_to_ned(problem.target_position_enu_m),
        "theta_max": radians(problem.maximum_thrust_tilt_deg),
        "p_sea": pressure,
        "nozzle_exit_area": model.nozzle_exit_area_m2,
        "scale_height": None,
        "n_engines": 1,
        "terminal_slack": False,
        "terminal_vz_max": None,
    }


def bounded_force(force, problem, *, maximum_tilt_deg=None):
    """Explicit magnitude/cone projection for a law's declared fallback policy."""
    from math import hypot, sqrt, tan

    east, north, up = map(float, force)
    horizontal = hypot(east, north)
    up = max(up, 1e-9)
    tilt = problem.maximum_thrust_tilt_deg
    if maximum_tilt_deg is not None:
        tilt = min(tilt, maximum_tilt_deg)
    maximum_horizontal = up * tan(radians(tilt))
    if horizontal > maximum_horizontal:
        ratio = maximum_horizontal / horizontal
        east, north = east * ratio, north * ratio
    magnitude = sqrt(east * east + north * north + up * up)
    desired = max(problem.command_thrust_min_n, min(problem.thrust_max_n, magnitude))
    return tuple(value * desired / magnitude for value in (east, north, up))
