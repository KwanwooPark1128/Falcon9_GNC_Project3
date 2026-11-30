"""Reproduce the nominal contact-time budget without Monte Carlo outcomes.

This is a local sensitivity budget, not a closed-loop probability guarantee.
The vertical covariance model uses IMU/radar aiding and omits later GNSS updates.
"""

import argparse
import json
from math import ceil, cos, isfinite, radians, sqrt
from pathlib import Path

from .model import atmosphere
from .problem import load_config, make_problem

ROOT = Path(__file__).resolve().parents[1]
SETTINGS = Path(__file__).parent / "config" / "contact_timing.json"


def round_up(value, increment):
    return round(ceil(value / increment - 1e-12) * increment, 12)


def derive_budget(config, sensors, settings):
    import numpy as np

    p = make_problem(config)
    dt = config["comparison"]["navigation_period_s"]
    duration = settings["radar_aiding_duration_s"]
    window = settings["covariance_envelope_window_s"]
    period = sensors["radar_period"]
    if not 0 < window <= duration or any(
        not isfinite(value) or value <= 0 for value in settings.values()
    ):
        raise ValueError("Contact timing settings must be finite and positive")
    for value in (duration, window, period):
        if abs(value / dt - round(value / dt)) > 1e-8:
            raise ValueError("Covariance epochs must align with the navigation grid")
    # State: height, Up velocity, accelerometer bias. Sample noise is discrete.
    transition = np.array([[1, dt, -(dt**2) / 2], [0, 1, -dt], [0, 0, 1]])
    injection = np.array([dt**2 / 2, dt, 0])
    process = sensors["imu_accel_sigma"] ** 2 * np.outer(injection, injection)
    process[2, 2] += sensors["accel_bias_rw"] ** 2 * dt
    covariance = np.diag(
        [
            sensors["gnss_pos_sigma"] ** 2,
            sensors["gnss_vel_sigma"] ** 2,
            settings["accel_bias_prior_sigma_mps2"] ** 2,
        ]
    )
    observation = np.array([[1, 0, 0]])
    radar_variance = sensors["radar_sigma"] ** 2
    envelope = np.zeros(3)
    for tick in range(1, round(duration / dt) + 1):
        covariance = transition @ covariance @ transition.T + process
        if tick % round(period / dt) == 0:
            gain = covariance @ observation.T / (covariance[0, 0] + radar_variance)
            residual = np.eye(3) - gain @ observation
            covariance = residual @ covariance @ residual.T + radar_variance * gain @ gain.T
        if tick * dt >= duration - window - 1e-9:
            envelope = np.maximum(envelope, np.sqrt(np.diag(covariance)))
    sigma_h = round_up(float(envelope[0]), settings["height_sigma_rounding_m"])
    sigma_v = round_up(float(envelope[1]), settings["speed_sigma_rounding_mps"])
    guard = json.loads((SETTINGS.parent / "landing_guard.json").read_text(encoding="utf-8"))
    powered_until = p.terminal_time_s - guard["arming_horizon_s"]
    pressure, _ = atmosphere(config["comparison"]["altitude_corridor_m"][1], p.model)
    minimum_flow = (p.thrust_min_n + pressure * p.model.nozzle_exit_area_m2) / (
        p.model.vacuum_specific_impulse_s * p.model.standard_gravity_mps2
    )
    mass_upper = p.initial_estimate.mass_kg - minimum_flow * powered_until
    gravity = -p.gravity_enu_mps2[2]
    acceleration = p.thrust_min_n * cos(radians(p.maximum_thrust_tilt_deg)) / mass_upper - gravity
    if powered_until <= 0 or mass_upper <= p.model.minimum_mass_kg or acceleration <= 0:
        raise ValueError("The contact budget requires the nominal positive-deceleration case")
    height_error = settings["coverage_factor"] * sigma_h
    speed_error = settings["coverage_factor"] * sigma_v
    uncertainty_time = (
        speed_error + sqrt(speed_error**2 + 2 * acceleration * height_error)
    ) / acceleration
    clocks = {
        name: config["comparison"][name]
        for name in ("guidance_period_s", "control_period_s", "navigation_period_s", "plant_step_s")
    }
    raw_budget = uncertainty_time + sum(clocks.values())
    return {
        "predicted_height_sigma_m": float(envelope[0]),
        "predicted_vertical_speed_sigma_mps": float(envelope[1]),
        "height_sigma_budget_m": sigma_h,
        "vertical_speed_sigma_budget_mps": sigma_v,
        "coverage_factor": settings["coverage_factor"],
        "minimum_mass_flow_kgps": minimum_flow,
        "terminal_mass_upper_bound_kg": mass_upper,
        "minimum_vertical_deceleration_mps2": acceleration,
        "uncertainty_time_s": uncertainty_time,
        "clock_allowances_s": clocks,
        "unrounded_tolerance_s": raw_budget,
        "recommended_tolerance_s": round_up(raw_budget, settings["time_rounding_s"]),
        "configured_tolerance_s": config["evaluation"]["terminal_time_tolerance_s"],
        "radar_aiding_duration_s": duration,
        "radar_period_s": period,
        "interpretation": "Predeclared nominal sensitivity budget; no landing outcomes used",
    }


def main():
    from omegaconf import OmegaConf

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", type=Path, help="Check full-log nominal ESKF episodes")
    args = parser.parse_args()
    sensors = OmegaConf.to_container(
        OmegaConf.load(ROOT / "configs/gnc/navigation/synthetic_eskf.yaml")
    )
    settings = json.loads(SETTINGS.read_text(encoding="utf-8"))
    result = derive_budget(load_config(), sensors, settings)
    if args.campaign is not None:
        result["navigation_assumptions"] = validate_campaign(args.campaign, result)
    print(json.dumps(result, indent=2))
    if result["recommended_tolerance_s"] != result["configured_tolerance_s"]:
        raise SystemExit("Configured contact tolerance does not match the derived budget")
    if args.campaign is not None and not all(
        run["assumptions_met"] for run in result["navigation_assumptions"]
    ):
        raise SystemExit("Contact-time budget assumptions were not met")


def validate_campaign(directory, budget):
    """Check assumptions on saved truth/estimate logs; never feed truth to guidance."""
    import numpy as np

    runs = []
    for path in sorted(directory.rglob("summary.json")):
        summary = json.loads(path.read_text(encoding="utf-8"))
        score = summary.get("score")
        if score is None:
            raise ValueError(f"Episode did not complete: {path.parent}")
        if score["time_policy"] != "fixed" or "synthetic_eskf" not in score["navigation"]:
            raise ValueError("Navigation budget check requires fixed-time synthetic_eskf runs")
        if score.get("contact_time_tolerance_s") != budget["recommended_tolerance_s"]:
            raise ValueError("Episode used a different contact-time tolerance")
        with np.load(path.parent / "series.npz") as series:
            mask = series["nav_t"] >= score["terminal_time_s"] - 1.0 - 1e-9
            sigma = np.sqrt(series["cov_diag"][mask])
            height_sigma = float(sigma[:, 2].max())
            speed_sigma = float(sigma[:, 5].max())
            height_error = float(
                np.abs((series["nav_est_r"] - series["nav_truth_r"])[mask, 2]).max()
            )
            speed_error = float(
                np.abs((series["nav_est_v"] - series["nav_truth_v"])[mask, 2]).max()
            )
        with np.load(path.parent / "navigation.npz") as navigation:
            radar_times = navigation["measurement_t"][navigation["sensor_radar_valid"]]
            radar_duration = float(radar_times[-1] - radar_times[0]) if len(radar_times) else 0.0
            radar_gap = float(np.diff(radar_times).max()) if len(radar_times) > 1 else float("inf")
        k = budget["coverage_factor"]
        met = (
            height_sigma <= budget["height_sigma_budget_m"]
            and speed_sigma <= budget["vertical_speed_sigma_budget_mps"]
            and height_error <= k * budget["height_sigma_budget_m"]
            and speed_error <= k * budget["vertical_speed_sigma_budget_mps"]
            and radar_duration >= budget["radar_aiding_duration_s"]
            and radar_gap <= budget["radar_period_s"] + 1e-9
        )
        runs.append(
            {
                "method": score["method"],
                "seed": score["seed"],
                "height_sigma_max_m": height_sigma,
                "vertical_speed_sigma_max_mps": speed_sigma,
                "height_error_max_m": height_error,
                "vertical_speed_error_max_mps": speed_error,
                "radar_aiding_span_s": radar_duration,
                "maximum_radar_gap_s": radar_gap if isfinite(radar_gap) else None,
                "assumptions_met": met,
            }
        )
    if not runs:
        raise ValueError("No episode summaries found")
    return runs


if __name__ == "__main__":
    main()
