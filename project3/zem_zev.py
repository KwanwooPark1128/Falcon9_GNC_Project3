"""Fixed-epoch ZEM/ZEV feedback guidance with drag feedforward and explicit saturation.

Owner: Jaehyun. Returns effective engine force in ENU from the navigation estimate.
Vertical braking uses the terminal ZEM/ZEV law. Horizontal ZEM/ZEV tracks a closed-form
zero-terminal-acceleration reference without singular last-tick steering gains.
"""

import json
from math import isfinite, sqrt
from pathlib import Path

from .contracts import GuidanceCommand
from .engine import limit_force
from .horizontal_reference import HorizontalReference
from .model import atmosphere
from .problem import data_digest, load_config

SETTINGS = Path(__file__).parent / "config" / "zem_zev.json"


class ZEMZEVGuidance:
    def __init__(self, config: dict | None = None) -> None:
        self.config = config or load_config()
        if self.config["time"].get("policy") == "optimized":
            raise ValueError("ZEM/ZEV supports the fixed-time comparison only")
        self.settings = json.loads(SETTINGS.read_text(encoding="utf-8"))
        minimum = self.settings["minimum_time_to_go_s"]
        if not isfinite(minimum) or minimum <= 0:
            raise ValueError("minimum_time_to_go_s must be finite and positive")
        low = self.settings["minimum_tracking_horizon_s"]
        high = self.settings["maximum_tracking_horizon_s"]
        if not all(isfinite(value) for value in (low, high)) or not 0 < low <= high:
            raise ValueError("Tracking horizons must be finite, positive and ordered")
        self.settings_sha256 = data_digest(self.settings)

    def initialize(self, problem) -> None:
        self.problem = problem
        tilt = problem.maximum_thrust_tilt_deg - self.settings["tilt_margin_deg"]
        if not 0 < tilt <= problem.maximum_thrust_tilt_deg:
            raise ValueError("Tilt margin must leave a positive command cone")
        self.command_tilt_deg = tilt
        self.horizontal_reference = None

    def update(self, estimate) -> GuidanceCommand:
        remaining = self.problem.time_to_go_s(estimate)
        if remaining <= 1e-9:
            return GuidanceCommand((0, 0, 0), "terminal")
        tau = max(remaining, self.settings["minimum_time_to_go_s"])
        r, v, mass = estimate.position_enu_m, estimate.velocity_enu_mps, estimate.mass_kg
        g = self._gravity(r[2])
        target_r = self.problem.target_position_enu_m
        target_v = self.problem.target_velocity_enu_mps
        zem = [target_r[i] - (r[i] + v[i] * tau + 0.5 * g[i] * tau * tau) for i in range(3)]
        zev = [target_v[i] - (v[i] + g[i] * tau) for i in range(3)]
        acceleration = [6 * zem[i] / tau**2 - 2 * zev[i] / tau for i in range(3)]
        drag = self._drag_acceleration(r[2], v, mass)
        raw = [mass * (acceleration[i] - drag[i]) for i in range(3)]
        if self.horizontal_reference is None:
            self.horizontal_reference = HorizontalReference(
                estimate,
                self.problem.terminal_time_s,
                raw[2],
                drag,
                self.config["initial"]["native_attitude_rpy_deg"],
                target_r,
                target_v,
            )
        reference_r, reference_v, _ = self.horizontal_reference.sample(estimate.time_s)
        step = min(remaining, self.config["comparison"]["guidance_period_s"])
        _, next_v, _ = self.horizontal_reference.sample(estimate.time_s + step)
        tracking_tau = min(
            self.settings["maximum_tracking_horizon_s"],
            max(remaining, self.settings["minimum_tracking_horizon_s"]),
        )
        for j in range(2):
            delta_v = reference_v[j] - v[j]
            delta_zem = reference_r[j] - r[j] + delta_v * tracking_tau
            feedforward = (next_v[j] - reference_v[j]) / step
            acceleration[j] = (
                feedforward + 6 * delta_zem / tracking_tau**2 - 2 * delta_v / tracking_tau
            )
            raw[j] = mass * (acceleration[j] - drag[j])
        force, flags = self._saturate(raw)
        return GuidanceCommand(
            force,
            "ok",
            {
                "tgo_s": float(remaining),
                "tracking_horizon_s": float(tracking_tau),
                "zem_e_m": zem[0],
                "zem_n_m": zem[1],
                "zem_u_m": zem[2],
                "zev_e_mps": zev[0],
                "zev_n_mps": zev[1],
                "zev_u_mps": zev[2],
                "raw_force_norm_n": sqrt(sum(x * x for x in raw)),
                **{
                    f"raw_force_{axis}_n": float(value)
                    for axis, value in zip("enu", raw, strict=True)
                },
                **{
                    f"raw_acceleration_{axis}_mps2": float(value)
                    for axis, value in zip("enu", acceleration, strict=True)
                },
                **flags,
                "settings_sha256": self.settings_sha256,
            },
        )

    def _gravity(self, altitude_m):
        model = self.problem.model
        if model is None:
            return self.problem.gravity_enu_mps2
        return (0.0, 0.0, -model.gravity_mu_m3ps2 / (model.gravity_radius_m + altitude_m) ** 2)

    def _drag_acceleration(self, altitude_m, velocity, mass):
        model = self.problem.model
        if model is None or not self.settings["drag_compensation"]:
            return (0.0, 0.0, 0.0)
        # The shared atmosphere is defined on the troposphere only.
        _, density = atmosphere(min(max(altitude_m, -1000.0), 11000.0), model)
        speed = sqrt(sum(x * x for x in velocity))
        scale = -0.5 * density * model.drag_coefficient * model.reference_area_m2 * speed / mass
        return tuple(scale * x for x in velocity)

    def _saturate(self, raw):
        """Preserve small lateral demands when lifting the command to minimum thrust."""
        return limit_force(raw, self.problem, maximum_tilt_deg=self.command_tilt_deg)
