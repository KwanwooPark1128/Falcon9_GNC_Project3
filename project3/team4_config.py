"""Translate shared parameters to Team 4 Hydra leaves without native imports.

The matched baseline explicitly selects point-mass aero and ideal actuators.
Team 4 attitude dynamics, control, mass properties and navigation remain active.
"""

from math import ceil

from .frames import enu_to_ned
from .problem import DEFAULT_CONFIG


def common_overrides(config: dict) -> dict:
    model = config["model"]
    initial = config["initial"]
    comparison = config["comparison"]
    vacuum_max = (
        model["sea_level_thrust_max_n"]
        + model["sea_level_pressure_pa"] * model["nozzle_exit_area_m2"]
    )
    vacuum_min = (
        model["sea_level_thrust_min_n"]
        + model["sea_level_pressure_pa"] * model["nozzle_exit_area_m2"]
    )
    roll, pitch, yaw = initial["native_attitude_rpy_deg"]
    return {
        "scenario.start_phase": "powered",
        "gnc.guidance.project3_config": str(DEFAULT_CONFIG.resolve()),
        "plant.actuator.model": comparison["native_actuator_model"],
        "plant.aero.model": comparison["native_aero_model"],
        "plant.aero.linear.cda": model["drag_coefficient"],
        "plant.aero.linear.cla": 0.0,
        "plant.aero.fins.fin_area": 0.0,
        "plant.thrust.model": "backpressure",
        "plant.slosh.model": "none",
        "environment.earth.model": "fixed",
        "environment.wind.model": "none",
        "environment.atmosphere.model": "ussa_poly",
        "environment.atmosphere.delta_T": 0.0,
        "environment.atmosphere.density_scale": 1.0,
        "environment.gravity.model": "inverse_square",
        "environment.gravity.mu": model["gravity_mu_m3ps2"],
        "environment.gravity.radius": model["gravity_radius_m"],
        "plant.vehicle.actuator.rcs_fuel0": model["rcs_reserve_kg"],
        "gnc.allocation.rcs_enabled": False,
        "gnc.allocation.pressure_matches_atmosphere": True,
        "scenario.ic.r_ned": list(enu_to_ned(initial["position_enu_m"])),
        "scenario.ic.v_ned": list(enu_to_ned(initial["velocity_enu_mps"])),
        "scenario.ic.m": initial["mass_kg"],
        "scenario.ic.roll_deg": roll,
        "scenario.ic.pitch_deg": pitch,
        "scenario.ic.yaw_deg": yaw,
        "scenario.ic.w_body": initial["native_body_rates_radps"],
        "scenario.ic.throttle0": vacuum_min / vacuum_max,
        "scenario.dispersion.enable": False,
        "scenario.horizon.t_max": (
            ceil((config["time"]["selection"]["necessary_bounds_s"][1] + 1.0) / 0.1) * 0.1
            if config["time"].get("policy") == "optimized"
            else config["time"]["duration_s"]
        ),
        "scenario.horizon.ctrl_dt": comparison["control_period_s"],
        "scenario.horizon.nav_dt": comparison["navigation_period_s"],
        "scenario.horizon.guidance_dt": comparison["guidance_period_s"],
        "scenario.horizon.log_dt": comparison["navigation_period_s"],
        "scenario.success.pos_tol": config["evaluation"]["terminal_position_norm_m"],
        "scenario.success.speed_tol": config["evaluation"]["terminal_speed_mps"],
        "plant_dt": comparison["plant_step_s"],
        "plant.vehicle.geom.s_ref": model["reference_area_m2"],
        "plant.vehicle.mass.m_dry": model["dry_mass_kg"],
        "plant.vehicle.engines.n_engines": 1,
        "plant.vehicle.engines.layout": "single",
        "plant.vehicle.engines.gimbal_mask": [1],
        "plant.vehicle.engines.thrust_vac": vacuum_max,
        "plant.vehicle.engines.throttle_min": vacuum_min / vacuum_max,
        "plant.vehicle.engines.isp": model["vacuum_specific_impulse_s"],
        "plant.vehicle.engines.nozzle_exit_area": model["nozzle_exit_area_m2"],
        "gnc.guidance.attitude_tilt_max_deg": comparison["maximum_thrust_tilt_deg"],
        "environment.atmosphere.p_sea": model["sea_level_pressure_pa"],
    }
