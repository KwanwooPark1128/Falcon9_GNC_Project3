"""Translate shared parameters to Team 4 Hydra leaves without native imports.

This mapping prepares integration; it does not prove that 6-DOF tracking works.
Team 4's aerodynamic tables, inertia, sensors and actuators remain its models.
"""

from .frames import enu_to_ned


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
        "scenario.ic.r_ned": list(enu_to_ned(initial["position_enu_m"])),
        "scenario.ic.v_ned": list(enu_to_ned(initial["velocity_enu_mps"])),
        "scenario.ic.m": initial["mass_kg"],
        "scenario.ic.roll_deg": roll,
        "scenario.ic.pitch_deg": pitch,
        "scenario.ic.yaw_deg": yaw,
        "scenario.ic.w_body": initial["native_body_rates_radps"],
        "scenario.ic.throttle0": vacuum_min / vacuum_max,
        "scenario.dispersion.enable": False,
        "scenario.horizon.t_max": config["time"]["duration_s"],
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
