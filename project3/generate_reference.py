"""Generate an offline, fixed-time feasibility witness (NumPy/SciPy required).

A continuous collocation seed is refined with the actual zero-order hold. This utility is
separate from Kwanwoo's online optimization guidance. No global optimum is claimed.
Run: python -m project3.generate_reference [--cold-start]
"""

import argparse
import csv
import json
from dataclasses import replace

import numpy as np

from .problem import data_digest, load_config, make_problem
from .verification import ARTIFACTS, audit, integrate_profile, profile_metrics


def _scaled_rates(states, controls, scale, force_scale, model):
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
    pressure = (
        model.sea_level_pressure_pa * (temperature / model.sea_level_temperature_k) ** exponent
    )
    density = pressure / (model.gas_constant_jpkgk * temperature)
    speed = np.linalg.norm(x[:, 2:4], axis=1)
    drag = 0.5 * density * model.drag_coefficient * model.reference_area_m2 * speed
    gravity = model.gravity_mu_m3ps2 / (model.gravity_radius_m + height) ** 2
    return (
        np.column_stack(
            [
                x[:, 2],
                x[:, 3],
                (force[:, 0] - drag * x[:, 2]) / mass,
                (force[:, 1] - drag * x[:, 3]) / mass - gravity,
                -(np.linalg.norm(force, axis=1) + pressure * model.nozzle_exit_area_m2)
                / (model.vacuum_specific_impulse_s * model.standard_gravity_mps2),
            ]
        )
        / scale
    )


def _continuous_seed(config: dict, warm_start: dict | None = None) -> dict:
    import numpy as np
    from scipy.optimize import minimize

    problem = make_problem(config)
    fixture = config["integration_fixture"]
    reserve = fixture["thrust_reserve_fraction_of_span"] * (
        problem.thrust_max_n - problem.thrust_min_n
    )
    problem = replace(
        problem,
        thrust_min_n=problem.command_thrust_min_n + reserve,
        thrust_max_n=problem.thrust_max_n - reserve,
        maximum_thrust_tilt_deg=fixture["thrust_tilt_limit_deg"],
    )
    model = problem.model
    initial = problem.initial_estimate
    if initial.position_enu_m[1] != 0 or initial.velocity_enu_mps[1] != 0:
        raise ValueError("The offline reference solver is planar (North = 0)")
    count = config["reference_numerics"]["control_intervals"]
    duration = problem.terminal_time_s
    step = duration / count
    times = np.linspace(0, duration, count + 1)
    start = np.array(
        [
            initial.position_enu_m[0],
            initial.position_enu_m[2],
            initial.velocity_enu_mps[0],
            initial.velocity_enu_mps[2],
            initial.mass_kg,
        ]
    )
    # Numerical scaling only; all returned values are SI.
    length_scale = max(1000.0, round(start[1] / 1000) * 1000)
    speed_scale = max(100.0, round(max(abs(start[2:4])) / 100) * 100)
    scale = np.array([length_scale, length_scale, speed_scale, speed_scale, start[4]])
    force_scale = problem.thrust_max_n
    state_size = (count + 1) * 5

    def unpack(values):
        return values[:state_size].reshape(-1, 5), values[state_size:].reshape(-1, 2)

    def rates(states, controls):
        return _scaled_rates(states, controls, scale, force_scale, model)

    def dynamics_residual(values):
        states, controls = unpack(values)
        slopes = rates(states, controls)
        midpoint = (states[:-1] + states[1:]) / 2 + step / 8 * (slopes[:-1] - slopes[1:])
        midpoint_rate = rates(midpoint, (controls[:-1] + controls[1:]) / 2)
        return (
            states[1:] - states[:-1] - step / 6 * (slopes[:-1] + 4 * midpoint_rate + slopes[1:])
        ).ravel()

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
        return np.concatenate(
            [
                1 - magnitudes,
                controls[:, 1] - tilt_cosine * magnitudes,
                segment_minimum - problem.thrust_min_n / force_scale,
            ]
        )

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
    states[:, 4] = start[4] - 0.6 * (start[4] - model.minimum_mass_kg) * times / duration
    controls = acceleration * states[:, 4, None]
    controls[:, 1] += model.standard_gravity_mps2 * states[:, 4]
    if warm_start is not None:
        # A previous solution is only an initial guess; the new problem is solved
        # and independently replayed before any outputs are accepted.
        states = np.asarray(warm_start["collocation_states_enu_si"])[:, [0, 2, 3, 5, 6]]
        controls = np.asarray(warm_start.get("planning_forces_enu_n", warm_start["forces_enu_n"]))[
            :, [0, 2]
        ]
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
                bounds.append((model.minimum_mass_kg / start[4], 1))
            else:
                bounds.append((None, None))
    bounds += [(-1, 1), (0, 1)] * (count + 1)
    result = minimize(
        lambda values: -unpack(values)[0][-1, 4],
        guess,
        method="SLSQP",
        bounds=bounds,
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
        "collocation_states_enu_si": np.column_stack(
            [
                states[:, 0],
                zeros,
                states[:, 1],
                states[:, 2],
                zeros,
                states[:, 3],
                states[:, 4],
            ]
        ).tolist(),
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


def solve_reference(config: dict, warm_start: dict | None = None) -> dict:
    """Refine a continuous seed against exactly the online zero-order hold."""
    import numpy as np
    from scipy.optimize import minimize

    seed = _continuous_seed(config, warm_start)
    problem = make_problem(config)
    fixture = config["integration_fixture"]
    reserve = fixture["thrust_reserve_fraction_of_span"] * (
        problem.thrust_max_n - problem.thrust_min_n
    )
    problem = replace(
        problem,
        thrust_min_n=problem.command_thrust_min_n + reserve,
        thrust_max_n=problem.thrust_max_n - reserve,
        maximum_thrust_tilt_deg=fixture["thrust_tilt_limit_deg"],
    )
    model = problem.model
    count = config["reference_numerics"]["control_intervals"]
    duration = problem.terminal_time_s
    coarse_step = duration / count
    hold = config["comparison"]["guidance_period_s"]
    substeps = round(coarse_step / hold)
    if abs(substeps * hold - coarse_step) > 1e-9:
        raise ValueError("Planning intervals must contain whole guidance periods")
    initial = problem.initial_estimate
    scale = np.array([5000.0, 5000.0, 300.0, 300.0, initial.mass_kg])
    force_scale = problem.thrust_max_n
    state_size = (count + 1) * 5
    states = np.asarray(seed["collocation_states_enu_si"])[:, [0, 2, 3, 5, 6]]
    controls = np.asarray(seed["forces_enu_n"])[:, [0, 2]]
    start = states[0].copy() / scale

    def unpack(values):
        return values[:state_size].reshape(-1, 5), values[state_size:].reshape(-1, 2)

    def rates(x, u):
        return _scaled_rates(x, u, scale, force_scale, model)

    def held_controls(u):
        return np.stack(
            [u[:-1] + ((j + 0.5) / substeps) * (u[1:] - u[:-1]) for j in range(substeps)]
        )

    def equality(values):
        x, u = unpack(values)
        predicted = x[:-1].copy()
        for force in held_controls(u):
            k1 = rates(predicted, force)
            k2 = rates(predicted + hold / 2 * k1, force)
            k3 = rates(predicted + hold / 2 * k2, force)
            k4 = rates(predicted + hold * k3, force)
            predicted += hold / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        return (x[1:] - predicted).ravel()

    def inequality(values):
        _, u = unpack(values)
        commands = held_controls(u).reshape(-1, 2)
        magnitude = np.linalg.norm(commands, axis=1)
        return np.r_[
            1 - magnitude,
            magnitude - problem.thrust_min_n / force_scale,
            commands[:, 1] - np.cos(np.deg2rad(problem.maximum_thrust_tilt_deg)) * magnitude,
        ]

    bounds = []
    for index in range(count + 1):
        for component in range(5):
            if index == 0:
                bounds.append((start[component], start[component]))
            elif index == count and component < 4:
                bounds.append((0, 0))
            elif component == 1:
                bounds.append((0, states[0, 1] / scale[1]))
            elif component == 3:
                bounds.append((None, 0))
            elif component == 4:
                bounds.append((model.minimum_mass_kg / scale[4], 1))
            else:
                bounds.append((None, None))
    bounds += [(-1, 1), (0, 1)] * (count + 1)
    guess = np.r_[(states / scale).ravel(), (controls / force_scale).ravel()]
    result = minimize(
        lambda values: -unpack(values)[0][-1, 4],
        guess,
        method="SLSQP",
        bounds=bounds,
        constraints=[{"type": "eq", "fun": equality}, {"type": "ineq", "fun": inequality}],
        options={"maxiter": 200, "ftol": 1e-9},
    )
    if not result.success:
        raise RuntimeError(f"Held-command reference solve failed: {result.message}")
    x, u = unpack(result.x)
    x, u = x.copy() * scale, u.copy() * force_scale
    commands = held_controls(u).transpose(1, 0, 2).reshape(-1, 2)
    zero = np.zeros(len(x))
    return {
        "schema_version": 2,
        "config_sha256": data_digest(config),
        "purpose": "Offline fixed-time ZOH feasibility fixture; not online optimization guidance",
        "interpolation": "zero_order_hold",
        "times_s": (np.arange(len(commands) + 1) * hold).tolist(),
        "forces_enu_n": np.c_[commands[:, 0], np.zeros(len(commands)), commands[:, 1]].tolist(),
        "planning_forces_enu_n": np.c_[u[:, 0], zero, u[:, 1]].tolist(),
        "collocation_states_enu_si": np.c_[
            x[:, 0], zero, x[:, 1], x[:, 2], zero, x[:, 3], x[:, 4]
        ].tolist(),
        "solver": {
            "method": "RK4 multiple shooting / SLSQP / 0.1 s zero-order hold",
            "objective": "maximize final mass at fixed 33 s; reserve RCS gas",
            "success": True,
            "iterations": int(result.nit),
            "maximum_scaled_dynamics_residual": float(abs(equality(result.x)).max()),
            "minimum_scaled_force_slack": float(inequality(result.x).min()),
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
        writer.writerow(
            [
                "time_s",
                "east_m",
                "north_m",
                "up_m",
                "ve_mps",
                "vn_mps",
                "vu_mps",
                "mass_kg",
                "force_e_n",
                "force_n_n",
                "force_u_n",
            ]
        )
        writer.writerows(rows)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--cold-start",
        action="store_true",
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
