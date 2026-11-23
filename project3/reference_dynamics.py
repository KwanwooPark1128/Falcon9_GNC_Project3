"""Independent 3-DOF reference checker, NOT a replacement for Team 4's plant.

GS2021 equations 56-60,71-72 embedded in 3D ENU. The source is planar; the
nominal North components remain zero. No ground or dry-mass clamping can hide a
miss. Project 3 guidance must subsequently be integrated with Team 4 navigation.
"""

from math import ceil, exp, pi, sqrt


def derivative(state, thrust, config):
    east, north, up, ve, vn, vu, mass = state
    if mass <= 0:
        raise ValueError("Non-positive mass")
    env, vehicle = config["environment"], config["vehicle"]
    speed = sqrt(ve * ve + vn * vn + vu * vu)
    area = pi * vehicle["diameter_m"] ** 2 / 4
    density = env["sea_level_density_kgpm3"] * exp(-up / env["density_scale_height_m"])
    drag_factor = 0.5 * density * env["drag_coefficient"] * area * speed
    acceleration = tuple((thrust[i] - drag_factor * state[i + 3]) / mass for i in range(3))
    force = sqrt(sum(x * x for x in thrust))
    mass_rate = -force / (vehicle["specific_impulse_s"] * env["gravity_mps2"])
    return ve, vn, vu, acceleration[0], acceleration[1], acceleration[2] - env["gravity_mps2"], mass_rate


def rk4(state, thrust, dt, config):
    def shift(rate, fraction):
        return tuple(x + dt * fraction * dx for x, dx in zip(state, rate))

    k1 = derivative(state, thrust, config)
    k2 = derivative(shift(k1, 0.5), thrust, config)
    k3 = derivative(shift(k2, 0.5), thrust, config)
    k4 = derivative(shift(k3, 1), thrust, config)
    return tuple(x + dt * (a + 2 * b + 2 * c + d) / 6 for x, a, b, c, d in zip(state, k1, k2, k3, k4))


def propagate(state, thrust, duration, max_step, config):
    if duration < 0 or max_step <= 0:
        raise ValueError("Invalid propagation interval")
    steps = max(1, ceil(duration / max_step))
    for _ in range(steps):
        state = rk4(state, thrust, duration / steps, config)
    return state


def ignition_state(config, step=None):
    prefix = config["prefix"]
    state = tuple(prefix["initial_position_enu_m"] + prefix["initial_velocity_enu_mps"] + [prefix["initial_mass_kg"]])
    step = step or config["numerics"]["prefix_integration_step_s"]
    state = propagate(state, prefix["boostback_thrust_enu_n"], prefix["boostback_end_s"], step, config)
    return propagate(state, (0.0, 0.0, 0.0), prefix["landing_ignition_s"] - prefix["boostback_end_s"], step, config)
