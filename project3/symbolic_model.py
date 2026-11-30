"""Differentiable counterpart of the shared powered-flight model."""

import casadi as ca


def make_step(model, step_s=None):
    state = ca.SX.sym("state", 7)
    force = ca.SX.sym("force", 3)
    variable_step = step_s is None
    if variable_step:
        step_s = ca.SX.sym("step_s")

    def rates(x):
        altitude, velocity, mass = x[2], x[3:6], x[6]
        height = model.geopotential_radius_m * altitude / (model.geopotential_radius_m + altitude)
        temperature = model.sea_level_temperature_k - model.temperature_lapse_kpm * height
        exponent = model.standard_gravity_mps2 / (
            model.gas_constant_jpkgk * model.temperature_lapse_kpm
        )
        pressure = (
            model.sea_level_pressure_pa * (temperature / model.sea_level_temperature_k) ** exponent
        )
        density = pressure / (model.gas_constant_jpkgk * temperature)
        speed = ca.sqrt(ca.dot(velocity, velocity) + 1e-16)
        drag = -0.5 * density * model.drag_coefficient * model.reference_area_m2 * speed
        gravity = model.gravity_mu_m3ps2 / (model.gravity_radius_m + altitude) ** 2
        acceleration = (force + drag * velocity) / mass - ca.vertcat(0, 0, gravity)
        flow = -(ca.norm_2(force) + pressure * model.nozzle_exit_area_m2) / (
            model.vacuum_specific_impulse_s * model.standard_gravity_mps2
        )
        return ca.vertcat(velocity, acceleration, flow)

    k1 = rates(state)
    k2 = rates(state + step_s * k1 / 2)
    k3 = rates(state + step_s * k2 / 2)
    k4 = rates(state + step_s * k3)
    following = state + step_s * (k1 + 2 * k2 + 2 * k3 + k4) / 6
    inputs = [state, force, step_s] if variable_step else [state, force]
    return ca.Function("powered_step", inputs, [following])
