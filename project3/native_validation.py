"""Vectorized metrics for the independent native candidate rollout."""

import numpy as np

from .problem import make_problem


def profile_metrics(config, rows):
    if not np.isfinite(rows).all():
        raise ValueError("Nonfinite candidate rollout")
    p = make_problem(config)
    limits = config["reference_numerics"]
    force = np.linalg.norm(rows[:, 8:11], axis=1)
    with np.errstate(invalid="raise", divide="raise", over="raise"):
        tilt = np.where(
            force > 0,
            np.degrees(np.arccos(np.clip(rows[:, 10] / np.maximum(force, 1e-300), -1, 1))),
            180.0,
        )
        model = p.model
        altitude = np.maximum(rows[:, 3], 0.0)
        height = model.geopotential_radius_m * altitude / (model.geopotential_radius_m + altitude)
        ratio = 1 - model.temperature_lapse_kpm * height / model.sea_level_temperature_k
        exponent = model.standard_gravity_mps2 / (
            model.gas_constant_jpkgk * model.temperature_lapse_kpm
        )
        pressure = model.sea_level_pressure_pa * ratio**exponent
        gain = (model.sea_level_pressure_pa - pressure) * model.nozzle_exit_area_m2
        physical = np.maximum.reduce(
            [
                model.sea_level_thrust_min_n + gain - force,
                force - model.sea_level_thrust_max_n - gain,
                np.zeros(len(force)),
            ]
        ).max()
    common = max(float((p.thrust_min_n - force).max()), float((force - p.thrust_max_n).max()), 0.0)
    position = float(np.linalg.norm(rows[-1, 1:4] - p.target_position_enu_m))
    speed = float(np.linalg.norm(rows[-1, 4:7] - p.target_velocity_enu_mps))
    checks = {
        "terminal_position": position <= limits["terminal_position_tolerance_m"],
        "terminal_velocity": speed <= limits["terminal_velocity_tolerance_mps"],
        "common_thrust_bounds": common <= limits["constraint_tolerance_n"],
        "physical_thrust_bounds": physical <= limits["constraint_tolerance_n"],
        "thrust_tilt": float(tilt.max()) <= p.maximum_thrust_tilt_deg + 1e-6,
        "above_ground": float(rows[:, 3].min()) >= -limits["ground_tolerance_m"],
        "below_start_altitude": float(rows[:, 3].max())
        <= rows[0, 3] + limits["ground_tolerance_m"],
        "monotonic_descent": float(rows[:, 6].max()) <= limits["terminal_velocity_tolerance_mps"],
        "dry_mass": float(rows[:, 7].min()) >= model.minimum_mass_kg,
    }
    checks = {key: bool(value) for key, value in checks.items()}
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "terminal_position_error_m": position,
        "terminal_speed_error_mps": speed,
        "terminal_state_enu_si": rows[-1, 1:8].tolist(),
        "fuel_used_kg": float(rows[0, 7] - rows[-1, 7]),
        "minimum_altitude_m": float(rows[:, 3].min()),
        "thrust_minimum_n": float(force.min()),
        "thrust_maximum_n": float(force.max()),
        "maximum_thrust_tilt_deg": float(tilt.max()),
        "common_bound_violation_n": common,
        "physical_bound_violation_n": float(physical),
        "interpretation": "Independent native candidate feasibility check",
    }
