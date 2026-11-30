"""Estimate-only coast guard; the strict fixed contact epoch is still scored."""

import json
from dataclasses import replace
from math import acos, degrees, isfinite, sqrt
from pathlib import Path

from sim.contact import SOFT_HORIZONTAL_MPS, SOFT_RATE_RADPS, SOFT_SINK_MPS, SOFT_TILT_DEG

SETTINGS = Path(__file__).parent / "config" / "landing_guard.json"


def load_settings():
    settings = json.loads(SETTINGS.read_text(encoding="utf-8"))
    if (
        not all(isfinite(value) and value >= 0 for value in settings.values())
        or settings["observation_horizon_s"] <= 0
        or settings["arming_horizon_s"] <= 0
        or settings["tilt_reserve_deg"] >= SOFT_TILT_DEG
    ):
        raise ValueError("Invalid landing-guard settings")
    return settings


class LandingGuard:
    def __init__(self, problem, period_s):
        self.problem, self.period = problem, period_s
        self.settings = load_settings()

    def apply(self, command, estimate, measurement):
        remaining = self.problem.time_to_go_s(estimate)
        if not 0 < remaining <= self.settings["arming_horizon_s"]:
            return command
        gravity = -self.problem.gravity_enu_mps2[2]
        sigma_r = estimate.position_std_enu_m or (0, 0, 0)
        sigma_v = estimate.velocity_std_enu_mps or (0, 0, 0)
        confidence = self.settings["confidence_sigma"]
        magnitude = sqrt(sum(value * value for value in command.thrust_enu_n))
        acceleration_upper = magnitude / estimate.mass_kg - gravity
        may_ascend = (
            estimate.velocity_enu_mps[2]
            + confidence * sigma_v[2]
            + max(acceleration_upper, 0) * self.period
        ) >= 0
        height = max(
            0.0,
            estimate.position_enu_m[2]
            - self.problem.target_position_enu_m[2]
            + confidence * sigma_r[2],
        )
        sink = abs(estimate.velocity_enu_mps[2]) + confidence * sigma_v[2]
        horizontal = sqrt(sum(x * x for x in estimate.velocity_enu_mps[:2]))
        horizontal += confidence * sqrt(sum(x * x for x in sigma_v[:2]))
        impact_squared = sink**2 + horizontal**2 + 2 * gravity * height
        from core.frames import dcm_from_quat

        axis_up = -float(dcm_from_quat(measurement.q_bn)[2, 0])
        tilt = degrees(acos(min(1.0, max(-1.0, axis_up))))
        rate = sqrt(sum(float(x) ** 2 for x in measurement.w_body))
        safe = (
            impact_squared <= SOFT_SINK_MPS**2
            and horizontal <= SOFT_HORIZONTAL_MPS
            and tilt <= SOFT_TILT_DEG - self.settings["tilt_reserve_deg"]
            and rate <= SOFT_RATE_RADPS
        )
        if not (may_ascend and safe):
            return command
        return replace(
            command,
            thrust_enu_n=(0, 0, 0),
            cutoff_time_s=estimate.time_s,
            diagnostics={
                **command.diagnostics,
                "phase": "fixed_terminal_coast",
                "coast_impact_bound_mps": sqrt(impact_squared),
            },
        )
