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


def limit_force(force, problem, *, maximum_tilt_deg=None):
    """Limit force and report the constraints that actually modify the request."""
    from math import hypot, sqrt, tan

    east, north, up = map(float, force)
    horizontal = hypot(east, north)
    raw_magnitude = sqrt(east * east + north * north + up * up)
    tilt = problem.maximum_thrust_tilt_deg
    if maximum_tilt_deg is not None:
        tilt = min(tilt, maximum_tilt_deg)
    tilt_limited = up <= 0 or horizontal > max(up, 0) * tan(radians(tilt))
    if tilt <= 0:
        east, north, horizontal = 0.0, 0.0, 0.0
        cone_up = 0.0
    else:
        cone_up = horizontal / tan(radians(tilt))
    cone_magnitude = sqrt(horizontal**2 + max(up, cone_up, 0.0) ** 2)
    # Add vertical authority at the thrust floor; do not amplify a small lateral demand.
    floor_up = sqrt(max(0.0, problem.command_thrust_min_n**2 - horizontal**2))
    up = max(up, floor_up, cone_up, 1e-9)
    magnitude = sqrt(east * east + north * north + up * up)
    desired = max(problem.command_thrust_min_n, min(problem.thrust_max_n, magnitude))
    return tuple(value * desired / magnitude for value in (east, north, up)), {
        "raw_force_norm_n": raw_magnitude,
        "saturated_min": float(cone_magnitude < problem.command_thrust_min_n),
        "saturated_max": float(magnitude > problem.thrust_max_n),
        "saturated_tilt": float(tilt_limited),
    }


def bounded_force(force, problem, *, maximum_tilt_deg=None):
    return limit_force(force, problem, maximum_tilt_deg=maximum_tilt_deg)[0]
