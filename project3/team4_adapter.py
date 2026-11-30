"""Clocked ENU/net-force boundary for the Team 4 multirate GNC stack."""

from dataclasses import asdict
from math import isclose
from time import perf_counter

from .contracts import Estimate, Guidance, GuidanceCommand
from .frames import enu_to_ned, ned_to_enu


def estimate_from_navigation(measurement: object) -> Estimate:
    def uncertainty(name):
        value = getattr(measurement, name, None)
        return None if value is None else tuple(abs(x) for x in ned_to_enu(value))

    return Estimate(
        float(measurement.t),
        ned_to_enu(measurement.r_ned),
        ned_to_enu(measurement.v_ned),
        float(measurement.m),
        uncertainty("position_std_ned"),
        uncertainty("velocity_std_ned"),
    )


def thrust_for_team4(command: GuidanceCommand) -> tuple[float, float, float]:
    return enu_to_ned(command.thrust_enu_n)


class Team4GuidanceAdapter:
    """Solve on the guidance clock; return the held force on fast control ticks.

    Episode-local cache and JSON-compatible diagnostics live in GNC memory.
    Neither track() nor duplicate calls at one epoch trigger another solve.
    """

    def __init__(
        self,
        guidance: Guidance,
        period_s: float = 0.1,
        *,
        native_phase=None,
        active_engines=None,
        tilt_max_rad=None,
        pointing_rate_rad_s=None,
        landing_guard=None,
    ) -> None:
        if period_s <= 0:
            raise ValueError("Guidance period must be positive")
        self.guidance = guidance
        self.period_s = period_s
        self.native_phase = native_phase
        self.active_engines = active_engines
        self.tilt_max_rad = tilt_max_rad
        self.pointing_rate_rad_s = pointing_rate_rad_s
        self.landing_guard = landing_guard

    def initial_memory(self):
        return {"guidance_records": [], "project3_cache": {}}

    def __call__(self, x_hat: object, t: float, memory: dict):
        started = perf_counter()
        new_record = False
        estimate = estimate_from_navigation(x_hat)
        if abs(estimate.time_s - float(t)) > 1e-9:
            raise ValueError("Navigation and simulator epochs disagree")
        cache = memory.get("project3_cache", {})
        if t < cache.get("last_call_s", t) - 1e-9:
            raise ValueError("Guidance clock moved backwards")
        slot = round(float(t) / self.period_s)
        on_tick = isclose(float(t), slot * self.period_s, abs_tol=1e-9, rel_tol=0)
        problem = getattr(self.guidance, "problem", None)
        event_terminated = (
            getattr(self.guidance, "config", {}).get("time", {}).get("policy") == "optimized"
        )
        cutoff = cache.get("command", {}).get("cutoff_time_s")
        terminal = (cutoff is not None and t >= cutoff - 1e-9) or (
            not event_terminated and problem is not None and t >= problem.terminal_time_s - 1e-9
        )
        if terminal and cutoff is None and self.landing_guard is not None:
            cutoff = problem.terminal_time_s
        records = list(memory.get("guidance_records", []))
        if on_tick and cache.get("slot") != slot:
            new_record = True
            command = (
                GuidanceCommand((0, 0, 0), "terminal", cutoff_time_s=cutoff)
                if terminal
                else self.guidance.update(estimate)
            )
            if not terminal and self.landing_guard is not None:
                command = self.landing_guard.apply(command, estimate, x_hat)
            elapsed = perf_counter() - started
            records.append(
                {
                    "time_s": estimate.time_s,
                    "estimate": asdict(estimate),
                    "requested_force_enu_n": list(command.thrust_enu_n),
                    "status": command.status,
                    "diagnostics": dict(command.diagnostics),
                    "scheduled_cutoff_s": command.cutoff_time_s,
                    "compute_time_s": elapsed,
                }
            )
            cache = {"slot": slot, "command": asdict(command)}
        elif terminal:
            command = GuidanceCommand((0, 0, 0), "terminal", cutoff_time_s=cutoff)
        elif "command" in cache:
            command = GuidanceCommand(**cache["command"])
        else:
            raise ValueError("First guidance call must lie on the guidance clock")
        cache = {**cache, "last_call_s": float(t)}
        updated = {**memory, "guidance_records": records, "project3_cache": cache}
        force = thrust_for_team4(command)
        result = (
            (force, updated)
            if self.native_phase is None
            else self._pointing_command(force, x_hat, updated)
        )
        if new_record:
            if self.native_phase is not None:
                result[1]["guidance_records"][-1]["limited_force_enu_n"] = list(
                    ned_to_enu(result[0].thrust_vector)
                )
            result[1]["guidance_records"][-1]["compute_time_s"] = perf_counter() - started
        return result

    def _pointing_command(self, force, x_hat, memory):
        """Minimum-rotation pointing avoids a 180-degree yaw/roll jump at vertical."""
        import numpy as np

        from core.frames import dcm_from_quat, quat_conj, quat_mul
        from gnc.guidance.base import as_command

        command = as_command(force, self.native_phase, self.active_engines, self.tilt_max_rad)
        slot = memory["project3_cache"].get("slot")
        previous = memory.get("pointing_cache", {})
        if np.linalg.norm(force) == 0:
            command = command.replace(active_engines=np.zeros_like(self.active_engines))
        if previous.get("slot") == slot:
            return command.replace(
                thrust_vector=dcm_from_quat(previous["q"])[:, 0] * np.linalg.norm(force),
                q_ref=np.asarray(previous["q"]),
                w_ref=np.asarray(previous["rate"]),
            ), memory
        old_q = np.asarray(previous.get("q", x_hat.q_bn), float)
        old_axis = dcm_from_quat(old_q)[:, 0]
        magnitude = np.linalg.norm(force)
        desired = np.asarray(force) / magnitude if magnitude > 0 else old_axis
        cosine = np.clip(old_axis @ desired, -1.0, 1.0)
        delta = np.r_[1 + cosine, np.cross(old_axis, desired)]
        if np.linalg.norm(delta) < 1e-10:
            raise ValueError("Antipodal thrust pointing is outside the landing cone")
        delta /= np.linalg.norm(delta)
        angle = 2 * np.arctan2(np.linalg.norm(delta[1:]), delta[0])
        maximum = (
            self.pointing_rate_rad_s * self.period_s
            if self.pointing_rate_rad_s is not None
            else angle
        )
        if angle > maximum and angle > 1e-12:
            delta = np.r_[
                np.cos(maximum / 2), delta[1:] / np.linalg.norm(delta[1:]) * np.sin(maximum / 2)
            ]
        q_ref = quat_mul(delta, old_q)
        q_ref /= np.linalg.norm(q_ref)
        relative = quat_mul(quat_conj(old_q), q_ref)
        rate = 2 * np.sign(relative[0]) * relative[1:] / self.period_s if previous else np.zeros(3)
        memory = {
            **memory,
            "pointing_cache": {
                "slot": slot,
                "q": q_ref.tolist(),
                "rate": rate.tolist(),
            },
        }
        applied_force = dcm_from_quat(q_ref)[:, 0] * magnitude
        return command.replace(thrust_vector=applied_force, q_ref=q_ref, w_ref=rate), memory

    def track(self, x_hat, t, memory):
        return self(x_hat, t, memory)


def build(ctx):
    """Hydra factory shared by both algorithm entry points and the test reference."""
    from .landing_guard import LandingGuard
    from .optimization import OptimizationGuidance
    from .problem import DEFAULT_CONFIG, load_config, make_problem
    from .reference_guidance import ReferenceGuidance
    from .zem_zev import ZEMZEVGuidance

    config = load_config(getattr(ctx.cfg, "project3_config", str(DEFAULT_CONFIG)))
    methods = {
        "zem_zev": ZEMZEVGuidance,
        "optimization": OptimizationGuidance,
        "reference": ReferenceGuidance,
    }
    method = str(ctx.cfg.project3_method)
    guidance = methods[method](config)
    guidance.initialize(make_problem(config))
    if hasattr(guidance, "prepare") and getattr(ctx, "phase", None) is not None:
        guidance.prepare()
    return Team4GuidanceAdapter(
        guidance,
        config["comparison"]["guidance_period_s"],
        native_phase=getattr(ctx, "phase", None),
        landing_guard=(
            LandingGuard(guidance.problem, config["comparison"]["guidance_period_s"])
            if method != "reference" and config["time"].get("policy") != "optimized"
            else None
        ),
        pointing_rate_rad_s=config["comparison"]["pointing_rate_limit_deg_s"]
        * 3.141592653589793
        / 180,
        active_engines=getattr(ctx, "active_engines", None),
        tilt_max_rad=config["comparison"]["maximum_thrust_tilt_deg"] * 3.141592653589793 / 180,
    )
