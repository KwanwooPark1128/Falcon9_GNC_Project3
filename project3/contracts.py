"""Shared Project 3 guidance contract; no truth-state access or vehicle defaults.

SI units. Vectors use local ENU (East, North, Up), relative to the target.
All times are seconds since the common episode epoch, including terminal_time_s.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from math import isfinite, sqrt
from typing import Protocol

from .model import ModelParameters

Vector3 = tuple[float, float, float]


def vector3(value: object) -> Vector3:
    """Copy an array-like value so callers cannot mutate a guidance input."""
    result = tuple(float(x) for x in value)  # type: ignore[union-attr]
    if len(result) != 3 or not all(isfinite(x) for x in result):
        raise ValueError("Expected three finite components")
    return result  # type: ignore[return-value]


def norm(value: Vector3) -> float:
    return sqrt(sum(x * x for x in value))


@dataclass(frozen=True)
class Estimate:
    """Navigation output. Mass is an explicitly supplied auxiliary estimate."""

    time_s: float
    position_enu_m: Vector3
    velocity_enu_mps: Vector3
    mass_kg: float
    position_std_enu_m: Vector3 | None = None
    velocity_std_enu_mps: Vector3 | None = None

    def __post_init__(self) -> None:
        if not isfinite(self.time_s) or self.time_s < 0:
            raise ValueError("time_s must be finite and nonnegative")
        if not isfinite(self.mass_kg) or self.mass_kg <= 0:
            raise ValueError("mass_kg must be finite and positive")
        object.__setattr__(self, "position_enu_m", vector3(self.position_enu_m))
        object.__setattr__(self, "velocity_enu_mps", vector3(self.velocity_enu_mps))
        for name in ("position_std_enu_m", "velocity_std_enu_mps"):
            value = getattr(self, name)
            if value is not None:
                value = vector3(value)
                if min(value) < 0:
                    raise ValueError("Standard deviations must be nonnegative")
                object.__setattr__(self, name, value)


@dataclass(frozen=True)
class LandingProblem:
    """A common problem supplied by configuration, never algorithm defaults.

    Source IDs must identify the time AND the corresponding boundary conditions.
    Choosing a fixed time from a free-time paper is a separate design decision.
    """

    initial_estimate: Estimate
    terminal_time_s: float
    target_position_enu_m: Vector3
    target_velocity_enu_mps: Vector3
    gravity_enu_mps2: Vector3
    thrust_min_n: float
    thrust_max_n: float
    source_ids: tuple[str, ...]
    model: ModelParameters | None = None
    maximum_thrust_tilt_deg: float = 90.0
    control_period_s: float = 0.02
    pointing_rate_limit_deg_s: float = 2.0

    def __post_init__(self) -> None:
        if (
            not isfinite(self.terminal_time_s)
            or self.terminal_time_s <= self.initial_estimate.time_s
        ):
            raise ValueError("Terminal epoch must follow the initial epoch")
        if not all(isfinite(x) for x in (self.thrust_min_n, self.thrust_max_n)):
            raise ValueError("Thrust bounds must be finite")
        if self.thrust_min_n < 0 or self.thrust_max_n <= 0 or self.thrust_min_n > self.thrust_max_n:
            raise ValueError("Invalid thrust bounds")
        if not self.source_ids:
            raise ValueError("A problem must have traceable sources")
        if (
            not isfinite(self.maximum_thrust_tilt_deg)
            or not 0 <= self.maximum_thrust_tilt_deg <= 90
        ):
            raise ValueError("Maximum thrust tilt must be between 0 and 90 degrees")
        for name in ("target_position_enu_m", "target_velocity_enu_mps", "gravity_enu_mps2"):
            object.__setattr__(self, name, vector3(getattr(self, name)))

    @property
    def command_thrust_min_n(self) -> float:
        """One control-hold pressure margin, derived for monotonic matched descent."""
        if self.model is None:
            return self.thrust_min_n
        from math import ceil

        model = self.model
        sea_density = model.sea_level_pressure_pa / (
            model.gas_constant_jpkgk * model.sea_level_temperature_k
        )
        margin = (
            sea_density
            * model.standard_gravity_mps2
            * abs(self.initial_estimate.velocity_enu_mps[2])
            * self.control_period_s
            * model.nozzle_exit_area_m2
        )
        return self.thrust_min_n + ceil(margin)

    def time_to_go_s(self, estimate: Estimate) -> float:
        """Signed remaining time: an overrun must remain visible to the caller."""
        return self.terminal_time_s - estimate.time_s


@dataclass(frozen=True)
class GuidanceCommand:
    """Inertial thrust force in N; gravity is NOT included in this force.

    Keep requested and applied thrust separate in the simulation log. A command
    is never silently clipped by this contract. The actuator layer owns limits.
    """

    thrust_enu_n: Vector3
    status: str = "ok"
    diagnostics: Mapping[str, float | str] = field(default_factory=dict)
    cutoff_time_s: float | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "thrust_enu_n", vector3(self.thrust_enu_n))
        if self.cutoff_time_s is not None and (
            not isfinite(self.cutoff_time_s) or self.cutoff_time_s < 0
        ):
            raise ValueError("Cutoff epoch must be finite and nonnegative")


class Guidance(Protocol):
    def initialize(self, problem: LandingProblem) -> None: ...

    def update(self, estimate: Estimate) -> GuidanceCommand: ...
