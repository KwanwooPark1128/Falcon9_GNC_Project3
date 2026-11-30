"""Reproduce the nominal contact-time budget without Monte Carlo outcomes.

This is a local sensitivity budget, not a closed-loop probability guarantee.
The vertical covariance model includes correlated height/velocity uncertainty,
radar and conservatively thinned GNSS aiding on the nominal flight timeline.
"""

import argparse
import json
from math import ceil, cos, isfinite, radians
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
    duration = p.terminal_time_s
    aiding_duration = settings["radar_aiding_duration_s"]
    window = settings["covariance_envelope_window_s"]
    period = sensors["radar_period"]
    if not 0 < window <= duration or any(
        not isfinite(value) or value <= 0 for value in settings.values()
    ):
        raise ValueError("Contact timing settings must be finite and positive")
    gnss_gap = settings["maximum_gnss_gap_s"]
    for value in (duration, window, period, aiding_duration, gnss_gap):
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
    if gnss_gap < sensors["gnss_period"] or aiding_duration > duration:
        raise ValueError("Timing budget requires slower GNSS aiding and a valid radar interval")
    reference = np.loadtxt(
        ROOT / "artifacts/project3/reference_rollout.csv", delimiter=",", skiprows=1
    )
    if (
        np.interp(duration - aiding_duration, reference[:, 0], reference[:, 3])
        > sensors["radar_range"]
    ):
        raise ValueError("Nominal reference does not support the assumed radar acquisition epoch")
    observation = np.array([[1, 0, 0]])
    gnss_observation = np.array([[1, 0, 0], [0, 1, 0]])
    gnss_variance = np.diag([sensors["gnss_pos_sigma"] ** 2, sensors["gnss_vel_sigma"] ** 2])
    radar_variance = sensors["radar_sigma"] ** 2
    envelope = []
    for tick in range(1, round(duration / dt) + 1):
        covariance = transition @ covariance @ transition.T + process
        if tick % round(gnss_gap / dt) == 0:
            gain = np.linalg.solve(
                gnss_observation @ covariance @ gnss_observation.T + gnss_variance,
                (covariance @ gnss_observation.T).T,
            ).T
            residual = np.eye(3) - gain @ gnss_observation
            covariance = residual @ covariance @ residual.T + gain @ gnss_variance @ gain.T
        if tick % round(period / dt) == 0 and tick * dt >= duration - aiding_duration - 1e-9:
            gain = covariance @ observation.T / (covariance[0, 0] + radar_variance)
            residual = np.eye(3) - gain @ observation
            covariance = residual @ covariance @ residual.T + radar_variance * gain @ gain.T
        if tick * dt >= duration - window - 1e-9:
            envelope.append(covariance[:2, :2].copy())
    envelope = np.asarray(envelope)
    sigma_h, sigma_v = np.sqrt(np.diagonal(envelope, axis1=1, axis2=2).max(axis=0))
    guard = json.loads((SETTINGS.parent / "landing_guard.json").read_text(encoding="utf-8"))
    powered_until = p.terminal_time_s - guard["arming_horizon_s"]
    pressure, _ = atmosphere(config["comparison"]["altitude_corridor_m"][1], p.model)
    minimum_flow = (p.thrust_min_n + pressure * p.model.nozzle_exit_area_m2) / (
        p.model.vacuum_specific_impulse_s * p.model.standard_gravity_mps2
    )
    mass_upper = p.initial_estimate.mass_kg - minimum_flow * powered_until
    gravity = -p.gravity_enu_mps2[2]
    acceleration = (
        p.thrust_min_n * cos(radians(settings["terminal_tilt_envelope_deg"])) / mass_upper - gravity
    )
    if powered_until <= 0 or mass_upper <= p.model.minimum_mass_kg or acceleration <= 0:
        raise ValueError("The contact budget requires the nominal positive-deceleration case")
    model_height_reserve = config["reference_numerics"]["ground_tolerance_m"]

    def projected_sigma(time):
        direction = np.array([1.0, -time])
        return float(np.sqrt(np.einsum("i,nij,j->n", direction, envelope, direction)).max())

    lower, upper = 0.0, window
    for _ in range(60):
        trial = (lower + upper) / 2
        required = model_height_reserve + settings["coverage_factor"] * projected_sigma(trial)
        if 0.5 * acceleration * trial**2 >= required:
            upper = trial
        else:
            lower = trial
    uncertainty_time = upper
    raw_budget = uncertainty_time + config["comparison"]["plant_step_s"]
    recommended = round_up(raw_budget, period)
    if recommended > window:
        raise ValueError("Timing budget exceeds the calibrated terminal interval")
    return {
        "predicted_height_sigma_m": float(sigma_h),
        "predicted_vertical_speed_sigma_mps": float(sigma_v),
        "height_sigma_budget_m": float(sigma_h),
        "vertical_speed_sigma_budget_mps": float(sigma_v),
        "projected_sigma_budget_m": projected_sigma(recommended),
        "projected_sigma_at_root_m": projected_sigma(uncertainty_time),
        "model_height_reserve_m": model_height_reserve,
        "coverage_factor": settings["coverage_factor"],
        "minimum_mass_flow_kgps": minimum_flow,
        "terminal_mass_upper_bound_kg": mass_upper,
        "minimum_vertical_deceleration_mps2": acceleration,
        "uncertainty_time_s": uncertainty_time,
        "event_time_resolution_s": config["comparison"]["plant_step_s"],
        "unrounded_tolerance_s": raw_budget,
        "recommended_tolerance_s": recommended,
        "configured_tolerance_s": config["evaluation"]["terminal_time_tolerance_s"],
        "radar_aiding_duration_s": aiding_duration,
        "radar_period_s": period,
        "maximum_gnss_gap_s": gnss_gap,
        "terminal_tilt_envelope_deg": settings["terminal_tilt_envelope_deg"],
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
            vertical_covariance = series["vertical_covariance"][mask]
            direction = np.array([1.0, -budget["recommended_tolerance_s"]])
            projected_std = float(
                np.sqrt(np.einsum("i,nij,j->n", direction, vertical_covariance, direction)).max()
            )
            projected_error = float(
                np.abs(
                    (series["nav_est_r"] - series["nav_truth_r"])[mask, 2]
                    - budget["recommended_tolerance_s"]
                    * (series["nav_est_v"] - series["nav_truth_v"])[mask, 2]
                ).max()
            )
            powered = (series["t"] >= score["terminal_time_s"] - 1.0) & (
                np.linalg.norm(series["force"], axis=1) > 1
            )
            force = series["force"][powered]
            maximum_tilt = float(
                np.degrees(
                    np.arccos(np.clip(force[:, 2] / np.linalg.norm(force, axis=1), -1, 1))
                ).max()
            )
        with np.load(path.parent / "navigation.npz") as navigation:
            radar_times = navigation["measurement_t"][navigation["sensor_radar_valid"]]
            radar_duration = float(radar_times[-1] - radar_times[0]) if len(radar_times) else 0.0
            radar_gap = float(np.diff(radar_times).max()) if len(radar_times) > 1 else float("inf")
            gnss_times = navigation["measurement_t"][navigation["sensor_gnss_valid"]]
            recent_gnss = gnss_times[
                gnss_times >= score["terminal_time_s"] - 1.0 - budget["maximum_gnss_gap_s"]
            ]
            gnss_gap = float(np.diff(recent_gnss).max()) if len(recent_gnss) > 1 else float("inf")
            if len(recent_gnss):
                gnss_gap = max(gnss_gap, score["terminal_time_s"] - recent_gnss[-1])
        k = budget["coverage_factor"]
        met = (
            projected_std <= budget["projected_sigma_budget_m"]
            and projected_error <= k * budget["projected_sigma_budget_m"]
            and radar_duration >= budget["radar_aiding_duration_s"]
            and radar_gap <= budget["radar_period_s"] + 1e-9
            and gnss_gap <= budget["maximum_gnss_gap_s"] + 1e-9
            and maximum_tilt <= budget["terminal_tilt_envelope_deg"]
        )
        runs.append(
            {
                "method": score["method"],
                "seed": score["seed"],
                "height_sigma_max_m": height_sigma,
                "vertical_speed_sigma_max_mps": speed_sigma,
                "height_error_max_m": height_error,
                "vertical_speed_error_max_mps": speed_error,
                "projected_sigma_max_m": projected_std,
                "projected_error_max_m": projected_error,
                "terminal_force_tilt_max_deg": maximum_tilt,
                "maximum_gnss_gap_s": gnss_gap if isfinite(gnss_gap) else None,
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
