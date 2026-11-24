"""Shared point-mass check model. SI units; ENU position, velocity and net force."""

from dataclasses import dataclass
from math import sqrt

State = tuple[float, float, float, float, float, float, float]
Force = tuple[float, float, float]


@dataclass(frozen=True)
class ModelParameters:
    dry_mass_kg: float
    reference_area_m2: float
    drag_coefficient: float
    vacuum_specific_impulse_s: float
    nozzle_exit_area_m2: float
    sea_level_thrust_min_n: float
    sea_level_thrust_max_n: float
    rcs_reserve_kg: float = 200.0
    gravity_radius_m: float = 6371000.0
    gravity_mu_m3ps2: float = 3.986004418e14
    standard_gravity_mps2: float = 9.80665
    sea_level_pressure_pa: float = 101325.0
    sea_level_temperature_k: float = 288.15
    gas_constant_jpkgk: float = 287.05287
    temperature_lapse_kpm: float = 0.0065
    geopotential_radius_m: float = 6356766.0

    @property
    def minimum_mass_kg(self):
        return self.dry_mass_kg + self.rcs_reserve_kg


def atmosphere(altitude_m: float, model: ModelParameters) -> tuple[float, float]:
    """US Standard Atmosphere 1976 troposphere: return pressure and density.

    Negative trial altitudes are evaluated during numerical root finding; they
    must still fail the independent ground-constraint check.
    """
    if not -1000 <= altitude_m <= 11000:
        raise ValueError("Reference atmosphere is limited to the troposphere")
    radius = model.geopotential_radius_m
    height = radius * altitude_m / (radius + altitude_m)
    temperature = model.sea_level_temperature_k - model.temperature_lapse_kpm * height
    exponent = model.standard_gravity_mps2 / (
        model.gas_constant_jpkgk * model.temperature_lapse_kpm
    )
    pressure = (
        model.sea_level_pressure_pa * (temperature / model.sea_level_temperature_k) ** exponent
    )
    return pressure, pressure / (model.gas_constant_jpkgk * temperature)


def physical_thrust_bounds(altitude_m: float, model: ModelParameters) -> tuple[float, float]:
    pressure, _ = atmosphere(altitude_m, model)
    pressure_gain = (model.sea_level_pressure_pa - pressure) * model.nozzle_exit_area_m2
    return (
        model.sea_level_thrust_min_n + pressure_gain,
        model.sea_level_thrust_max_n + pressure_gain,
    )


def derivative(state: State, force: Force, model: ModelParameters) -> State:
    """Force is effective engine thrust; pressure correction enters mass flow once."""
    _, _, altitude, ve, vn, vu, mass = state
    if mass <= 0:
        raise ValueError("Mass must be positive")
    pressure, density = atmosphere(altitude, model)
    speed = sqrt(ve * ve + vn * vn + vu * vu)
    drag = 0.5 * density * model.drag_coefficient * model.reference_area_m2 * speed
    gravity = model.gravity_mu_m3ps2 / (model.gravity_radius_m + altitude) ** 2
    thrust = sqrt(sum(component * component for component in force))
    vacuum_equivalent = thrust + pressure * model.nozzle_exit_area_m2
    mass_rate = (
        0.0
        if thrust == 0
        else -vacuum_equivalent / (model.vacuum_specific_impulse_s * model.standard_gravity_mps2)
    )
    return (
        ve,
        vn,
        vu,
        (force[0] - drag * ve) / mass,
        (force[1] - drag * vn) / mass,
        (force[2] - drag * vu) / mass - gravity,
        mass_rate,
    )


def rk4_step(state: State, force: Force, step_s: float, model: ModelParameters) -> State:
    def shifted(rate: State, fraction: float) -> State:
        return tuple(x + step_s * fraction * dx for x, dx in zip(state, rate, strict=True))

    k1 = derivative(state, force, model)
    k2 = derivative(shifted(k1, 0.5), force, model)
    k3 = derivative(shifted(k2, 0.5), force, model)
    k4 = derivative(shifted(k3, 1.0), force, model)
    return tuple(
        x + step_s * (a + 2 * b + 2 * c + d) / 6
        for x, a, b, c, d in zip(state, k1, k2, k3, k4, strict=True)
    )
