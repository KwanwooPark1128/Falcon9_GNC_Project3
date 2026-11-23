"""Generate an offline, fixed-time feasibility witness (NumPy/SciPy required).

Hermite-Simpson collocation with linearly interpolated force. This utility is
separate from Kwanwoo's online optimization guidance. No global optimum is claimed.
Run: python -m project3.generate_reference [--cold-start]
"""

import argparse
import csv
import json

from .problem import data_digest, load_config, make_problem
from .verification import ARTIFACTS, audit, integrate_profile, profile_metrics


def solve_reference(config: dict, warm_start: dict | None = None) -> dict:
    import numpy as np
    from scipy.optimize import minimize

    problem = make_problem(config)
    model = problem.model
    initial = problem.initial_estimate
    if initial.position_enu_m[1] != 0 or initial.velocity_enu_mps[1] != 0:
        raise ValueError("The offline reference solver is planar (North = 0)")
    count = config["reference_numerics"]["control_intervals"]
    duration = problem.terminal_time_s
    step = duration / count
    times = np.linspace(0, duration, count + 1)
    start = np.array([
        initial.position_enu_m[0], initial.position_enu_m[2],
        initial.velocity_enu_mps[0], initial.velocity_enu_mps[2], initial.mass_kg,
    ])
    # Numerical scaling only; all returned values are SI.
    length_scale = max(1000.0, round(start[1] / 1000) * 1000)
    speed_scale = max(100.0, round(max(abs(start[2:4])) / 100) * 100)
    scale = np.array([length_scale, length_scale, speed_scale, speed_scale, start[4]])
    force_scale = problem.thrust_max_n
    state_size = (count + 1) * 5

    def unpack(values):
        return values[:state_size].reshape(-1, 5), values[state_size:].reshape(-1, 2)

    def rates(states, controls):
        # Vectorized transcription; verification.py independently calls model.py.
        x = states * scale
        force = controls * force_scale
        height, mass = x[:, 1], x[:, 4]
        radius = model.geopotential_radius_m
        geopotential = radius * height / (radius + height)
        temperature = model.sea_level_temperature_k - model.temperature_lapse_kpm * geopotential
        exponent = model.standard_gravity_mps2 / (
            model.gas_constant_jpkgk * model.temperature_lapse_kpm
        )
        pressure = model.sea_level_pressure_pa * (
            temperature / model.sea_level_temperature_k
        ) ** exponent
        density = pressure / (model.gas_constant_jpkgk * temperature)
        speed = np.linalg.norm(x[:, 2:4], axis=1)
        drag = 0.5 * density * model.drag_coefficient * model.reference_area_m2 * speed
        gravity = model.standard_gravity_mps2 * (radius / (radius + height)) ** 2
        return np.column_stack([
            x[:, 2], x[:, 3],
            (force[:, 0] - drag * x[:, 2]) / mass,
            (force[:, 1] - drag * x[:, 3]) / mass - gravity,
            -(np.linalg.norm(force, axis=1) + pressure * model.nozzle_exit_area_m2)
            / (model.vacuum_specific_impulse_s * model.standard_gravity_mps2),
        ]) / scale

    def dynamics_residual(values):
        states, controls = unpack(values)
        slopes = rates(states, controls)
        midpoint = (states[:-1] + states[1:]) / 2 + step / 8 * (slopes[:-1] - slopes[1:])
        midpoint_rate = rates(midpoint, (controls[:-1] + controls[1:]) / 2)
        return (states[1:] - states[:-1] - step / 6 * (
            slopes[:-1] + 4 * midpoint_rate + slopes[1:]
        )).ravel()

    tilt_cosine = np.cos(np.deg2rad(problem.maximum_thrust_tilt_deg))

    def force_constraints(values):
        _, controls = unpack(values)
        magnitudes = np.linalg.norm(controls, axis=1)
        # Exact minimum norm on each linear force segment, not just at nodes.
        change = np.diff(controls, axis=0)
        denominator = np.sum(change * change, axis=1)
        fraction = np.clip(
            -np.sum(controls[:-1] * change, axis=1) / np.maximum(denominator, 1e-20), 0, 1
        )
        segment_minimum = np.linalg.norm(controls[:-1] + fraction[:, None] * change, axis=1)
        return np.concatenate([
            1 - magnitudes,
            controls[:, 1] - tilt_cosine * magnitudes,
            segment_minimum - problem.thrust_min_n / force_scale,
        ])

    # A polynomial is only the solver's initial guess; it does not set the time.
    states = np.empty((count + 1, 5))
    acceleration = np.empty((count + 1, 2))
    for position_index, velocity_index in [(0, 2), (1, 3)]:
        position, velocity = start[position_index], start[velocity_index]
        a2 = -3 * position / duration**2 - 2 * velocity / duration
        a3 = 2 * position / duration**3 + velocity / duration**2
        states[:, position_index] = position + velocity * times + a2 * times**2 + a3 * times**3
        states[:, velocity_index] = velocity + 2 * a2 * times + 3 * a3 * times**2
        acceleration[:, position_index] = 2 * a2 + 6 * a3 * times
    states[:, 4] = start[4] - 0.6 * (start[4] - model.dry_mass_kg) * times / duration
    controls = acceleration * states[:, 4, None]
    controls[:, 1] += model.standard_gravity_mps2 * states[:, 4]
    if warm_start is not None:
        if warm_start["config_sha256"] != data_digest(config):
            raise ValueError("Warm start belongs to a different configuration")
        states = np.asarray(warm_start["collocation_states_enu_si"])[:, [0, 2, 3, 5, 6]]
        controls = np.asarray(warm_start["forces_enu_n"])[:, [0, 2]]
    guess = np.concatenate([(states / scale).ravel(), (controls / force_scale).ravel()])

    bounds = []
    for index in range(count + 1):
        for component in range(5):
            if index == 0:
                value = start[component] / scale[component]
                bounds.append((value, value))
            elif index == count and component < 4:
                bounds.append((0, 0))
            elif component == 1:
                bounds.append((0, start[1] / scale[1]))
            elif component == 3:
                bounds.append((None, 0))
            elif component == 4:
                bounds.append((model.dry_mass_kg / start[4], 1))
            else:
                bounds.append((None, None))
    bounds += [(-1, 1), (0, 1)] * (count + 1)
    result = minimize(
        lambda values: -unpack(values)[0][-1, 4],
        guess, method="SLSQP", bounds=bounds,
        constraints=[
            {"type": "eq", "fun": dynamics_residual},
            {"type": "ineq", "fun": force_constraints},
        ],
        options={"maxiter": 450, "ftol": 1e-8},
    )
    if not result.success:
        raise RuntimeError(f"Reference solve failed: {result.message}")
    # Copy before rescaling: unpack() returns views into result.x.
    states, controls = unpack(result.x)
    states, controls = states.copy() * scale, controls.copy() * force_scale
    zeros = np.zeros(count + 1)
    return {
        "config_sha256": data_digest(config),
        "purpose": "Offline fixed-time 3-DOF feasibility witness; not online guidance",
        "interpolation": "first-order hold of net ENU engine force",
        "times_s": times.tolist(),
        "forces_enu_n": np.column_stack([controls[:, 0], zeros, controls[:, 1]]).tolist(),
        "collocation_states_enu_si": np.column_stack([
            states[:, 0], zeros, states[:, 1], states[:, 2], zeros, states[:, 3], states[:, 4],
        ]).tolist(),
        "solver": {
            "method": "Hermite-Simpson / SLSQP",
            "objective": "maximize final mass at the already fixed duration",
            "success": bool(result.success),
            "iterations": int(result.nit),
            "maximum_scaled_dynamics_residual": float(abs(dynamics_residual(result.x)).max()),
            "minimum_scaled_force_slack": float(force_constraints(result.x).min()),
            "warm_start": warm_start is not None,
            "global_optimality_claimed": False,
        },
    }


def save_reference(config: dict, profile: dict) -> dict:
    step = config["reference_numerics"]["verification_step_s"]
    rows = integrate_profile(config, profile, step)
    metrics = profile_metrics(config, rows)
    refined = profile_metrics(config, integrate_profile(config, profile, step / 2))
    if not metrics["passed"] or not refined["passed"]:
        raise RuntimeError("Independent replay rejected the reference; no outputs replaced")
    summary = {
        "config_sha256": data_digest(config),
        "controls_sha256": data_digest(profile),
        "integration_step_s": step,
        "verification": metrics,
        "half_step_verification": refined,
        "solver": profile["solver"],
    }
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    for name, value in [
        ("reference_controls.json", profile),
        ("reference_summary.json", summary),
        ("audit.json", audit()),
    ]:
        (ARTIFACTS / name).write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")
    with (ARTIFACTS / "reference_rollout.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", "east_m", "north_m", "up_m", "ve_mps", "vn_mps", "vu_mps",
                         "mass_kg", "force_e_n", "force_n_n", "force_u_n"])
        writer.writerows(rows)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--cold-start", action="store_true",
        help="Do not use saved controls as a solver seed",
    )
    args = parser.parse_args()
    config = load_config()
    saved = ARTIFACTS / "reference_controls.json"
    warm_start = None
    if saved.exists() and not args.cold_start:
        warm_start = json.loads(saved.read_text(encoding="utf-8"))
    summary = save_reference(config, solve_reference(config, warm_start))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
