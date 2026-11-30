"""One configurable episode: separate truth, sensor, filter and onboard configurations.

Top-level imports are standard library only, so specs can be validated without the
simulator. Logged vectors are ENU, SI. This file defines the data contract between
Plan 1 (integration) and Plan 2 (verification).
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import platform
import subprocess
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path

from .problem import DEFAULT_CONFIG, data_digest, load_config

ROOT = Path(__file__).resolve().parents[1]
METHODS = ("reference", "zem_zev", "optimization")
NAVIGATION = ("identity", "synthetic_eskf")
TRUTH_PREFIXES = ("fault.", "plant.aero.", "plant.actuator.", "plant.vehicle.", "environment.")
NAV_PREFIX = "gnc.navigation."
# Keys read by only one side of SyntheticESKF. Setting one on the other side does nothing.
SENSOR_ONLY = {
    "accel_bias",
    "gyro_bias_deg",
    "accel_scale_factor",
    "gyro_scale_factor",
    "accel_bias_random_walk",
    "gyro_bias_random_walk_deg",
    "gnss_dropout",
    "gnss_outage_start",
    "gnss_outage_end",
    "gnss_outlier_times",
    "gnss_outlier_position_m",
    "gnss_outlier_velocity_mps",
    "radar_range",
    "alignment_error_deg",
    "seed_offset",
}
FILTER_ONLY = {
    "gnss_gate_threshold",
    "radar_gate_threshold",
    "prior_position_sigma",
    "prior_velocity_sigma",
    "prior_position_offset",
    "prior_velocity_offset",
    "gyro_bias_rw_deg",
    "accel_bias_rw",
}


@dataclass(frozen=True)
class EpisodeSpec:
    """Everything that distinguishes one run. Plain, picklable values only."""

    method: str
    navigation: str = "synthetic_eskf"
    seed: int = 0
    case_id: str = "nominal"
    truth_overrides: dict = field(default_factory=dict)
    sensor_overrides: dict = field(default_factory=dict)
    filter_overrides: dict = field(default_factory=dict)
    initial_position_offset_enu_m: tuple = (0.0, 0.0, 0.0)
    initial_velocity_offset_enu_mps: tuple = (0.0, 0.0, 0.0)
    initial_mass_offset_kg: float = 0.0
    mass_estimate_scale: float = 1.0
    time_policy: str = "fixed"

    def __post_init__(self):
        if self.method not in METHODS or self.navigation not in NAVIGATION:
            raise ValueError("Unknown method or navigation")
        if self.time_policy not in {"fixed", "optimized"}:
            raise ValueError("Unknown time policy")
        if self.time_policy == "optimized" and self.method != "optimization":
            raise ValueError("Optimized-time policy is supported only by optimization guidance")
        for key in self.truth_overrides:
            if not key.startswith(TRUTH_PREFIXES):
                raise ValueError(f"Not a truth-side key: {key}")
        for overrides, forbidden, side in (
            (self.sensor_overrides, FILTER_ONLY, "sensor"),
            (self.filter_overrides, SENSOR_ONLY, "filter"),
        ):
            if overrides and self.navigation == "identity":
                raise ValueError("Sensor and filter overrides need synthetic_eskf")
            for key in overrides:
                if not key.startswith(NAV_PREFIX) or key == NAV_PREFIX + "law._target_":
                    raise ValueError(f"Not a navigation setting: {key}")
                if key[len(NAV_PREFIX) :] in forbidden:
                    raise ValueError(f"{key} has no effect on the {side} side")
        for name in ("initial_position_offset_enu_m", "initial_velocity_offset_enu_mps"):
            value = tuple(float(x) for x in getattr(self, name))
            if len(value) != 3 or not all(math.isfinite(x) for x in value):
                raise ValueError(f"{name} needs three finite numbers")
            object.__setattr__(self, name, value)
        if not (math.isfinite(self.mass_estimate_scale) and self.mass_estimate_scale > 0):
            raise ValueError("mass_estimate_scale must be positive")
        if not math.isfinite(self.initial_mass_offset_kg):
            raise ValueError("initial_mass_offset_kg must be finite")


@dataclass
class EpisodeOutput:
    spec: EpisodeSpec
    outcome: str  # completed | preflight_failed | not_implemented | runtime_error
    error: str | None = None
    exception: BaseException | None = None
    score: dict | None = None
    rows: list = field(default_factory=list)
    records: list = field(default_factory=list)
    result: object = None
    covariance: list = field(default_factory=list)
    configs: dict = field(default_factory=dict)
    problem: dict = field(default_factory=dict)
    source_config_sha256: str | None = None


class NavigationWrapper:
    """Generate sensor data with one object and estimate with another."""

    def __init__(self, sensor, filt, mass_scale=1.0):
        self.sensor, self.filter, self.mass_scale = sensor, filt, mass_scale
        self.covariance = []

    def initial_memory(self):
        self.covariance = []
        # IdentityNav has no initial_memory method.
        return self.filter.initial_memory() if hasattr(self.filter, "initial_memory") else {}

    def measure_native(self, state, seed, diagnostics):
        if hasattr(self.sensor, "measure_native"):
            return self.sensor.measure_native(state, seed, diagnostics)
        return self.sensor.measure(state, seed)

    def estimate(self, measurement, act, memory):
        x_hat, memory = self.filter.estimate(measurement, act, memory)
        if "P" in memory:
            self.covariance.append((float(measurement.t), memory["P"][:6, :6].copy()))
        if self.mass_scale != 1.0:
            x_hat = x_hat.replace(m=x_hat.m * self.mass_scale)
        return x_hat, memory


def _apply(cfg, overrides):
    from omegaconf import OmegaConf

    missing = object()
    for key, value in overrides.items():
        if OmegaConf.select(cfg, key, default=missing) is missing:
            raise ValueError(f"Override key does not exist: {key}")
        OmegaConf.update(cfg, key, value, merge=False)


def _offset(cfg, spec):
    from .frames import enu_to_ned

    ic = cfg.scenario.ic
    # Element-wise: "+=" on a config list would APPEND three more numbers.
    for name, delta in (
        ("r_ned", enu_to_ned(spec.initial_position_offset_enu_m)),
        ("v_ned", enu_to_ned(spec.initial_velocity_offset_enu_mps)),
    ):
        ic[name] = [float(a) + b for a, b in zip(ic[name], delta, strict=True)]
    ic.m = float(ic.m) + float(spec.initial_mass_offset_kg)


def run_episode(spec, config_path=DEFAULT_CONFIG, *, t_max=None):
    """Run one episode. Simulation failures are returned, invalid specs raise.

    t_max is for fast tests only; leave it None for any result that is reported.
    """
    from gnc.build import build_gnc, build_nav
    from plant.dynamics import build_plant, ic_from_scenario, initial_state
    from sim.loop import run_simulation

    from .native import compose_native_config
    from .time_selection import resolve_case

    source_digest = data_digest(load_config(config_path))
    try:
        config_path = resolve_case(config_path, spec.time_policy)
    except Exception as error:
        if type(error).__name__ != "PlanningError":
            raise
        return EpisodeOutput(
            spec,
            "preflight_failed",
            f"PlanningError: {error}",
            error,
            problem=load_config(config_path),
            source_config_sha256=source_digest,
        )
    common = load_config(config_path)
    nominal = compose_native_config(
        spec.method, spec.navigation, spec.seed, config_path, spec.time_policy
    )
    if t_max is not None:
        nominal.scenario.horizon.t_max = t_max
    truth, sensor, filt = (copy.deepcopy(nominal) for _ in range(3))
    _apply(truth, spec.truth_overrides)
    _apply(sensor, spec.sensor_overrides)
    _apply(filt, spec.filter_overrides)
    _offset(truth, spec)
    configs = {"nominal": nominal, "truth": truth, "sensor": sensor, "filter": filt}

    # Problems with the spec itself (impossible mass, bad sensor value) raise here.
    truth_bundle = build_plant(truth)
    nominal_bundle = build_plant(nominal)
    state = initial_state(ic_from_scenario(truth.scenario, spec.seed), truth_bundle.params)
    h = nominal.scenario.horizon
    nav = NavigationWrapper(
        build_nav(sensor, None, float(h.nav_dt)),
        build_nav(filt, None, float(h.nav_dt)),
        spec.mass_estimate_scale,
    )
    try:
        gnc = build_gnc(nominal, nominal_bundle.params)
        result = run_simulation(
            truth_bundle,
            state,
            gnc,
            nav,
            t_max=float(h.t_max),
            plant_dt=float(nominal.plant_dt),
            log_dt=float(h.log_dt),
            progress=False,
            record_telemetry=True,
            ctrl_dt=float(h.ctrl_dt),
            nav_dt=h.nav_dt,
            guidance_dt=h.guidance_dt,
            delay_ticks=nominal.gnc.delay_ticks,
            success_pos_tol=nominal.scenario.success.pos_tol,
            success_speed_tol=nominal.scenario.success.speed_tol,
            success_tilt_tol_deg=nominal.scenario.success.tilt_tol_deg,
        )
    except Exception as error:
        # Hydra wraps factory errors: classify by the root cause, not the outer type.
        cause = error
        while cause.__cause__ is not None:
            cause = cause.__cause__
        outcome = {
            "PlanningError": "preflight_failed",
            "NotImplementedError": "not_implemented",
        }.get(type(cause).__name__, "runtime_error")
        return EpisodeOutput(
            spec,
            outcome,
            f"{type(cause).__name__}: {cause}",
            error,
            configs=configs,
            problem=common,
            source_config_sha256=source_digest,
        )

    from .native import score_native_result

    score, rows, records = score_native_result(
        common, nominal, truth_bundle, result, spec.method, spec.seed
    )
    return EpisodeOutput(
        spec,
        "completed",
        None,
        None,
        score,
        rows,
        records,
        result,
        nav.covariance,
        configs,
        problem=common,
        source_config_sha256=source_digest,
    )


def _git(*args):
    try:
        return subprocess.run(
            ["git", *args], cwd=ROOT, capture_output=True, text=True, check=True
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def guidance_settings_hashes():
    """Fingerprint both submitted laws, including changes before a commit."""
    return {
        f"{method}_settings_sha256": data_digest(
            json.loads((ROOT / "project3" / "config" / f"{method}.json").read_text("utf-8"))
        )
        for method in ("optimization", "zem_zev")
    }


def implementation_digest():
    """Keep development resumes from reusing results after uncommitted code changes."""
    digest = hashlib.sha256()
    extensions = {".py", ".cpp", ".h", ".hpp", ".yaml", ".yml", ".json"}
    for folder in ("project3", "src", "configs"):
        for path in sorted((ROOT / folder).rglob("*")):
            if path.is_file() and path.suffix in extensions:
                digest.update(path.relative_to(ROOT).as_posix().encode())
                digest.update(path.read_bytes())
    return digest.hexdigest()


def _series(output):
    """Arrays of series.npz. All vectors ENU; quaternion is the native body-to-NED."""
    import numpy as np

    rows = np.asarray(output.rows, float)
    data = {
        "t": rows[:, 0],
        "r": rows[:, 1:4],
        "v": rows[:, 4:7],
        "mass": rows[:, 7],
        "force": rows[:, 8:11],
        "q_bn": np.asarray(output.result.q_bn, float),
    }
    history = output.result.navigation
    enu = [1, 0, 2]
    sign = np.array([1.0, 1.0, -1.0])
    data["nav_t"] = np.asarray(history.truth.t, float)
    for key, source in (("truth", history.truth), ("est", history.estimate)):
        data[f"nav_{key}_r"] = np.asarray(source.r_ned)[:, enu] * sign
        data[f"nav_{key}_v"] = np.asarray(source.v_ned)[:, enu] * sign
    q_truth = np.asarray(history.truth.q_bn, float)
    q_est = np.asarray(history.estimate.q_bn, float)
    q_truth_n = q_truth / np.maximum(np.linalg.norm(q_truth, axis=1, keepdims=True), 1e-12)
    q_est_n = q_est / np.maximum(np.linalg.norm(q_est, axis=1, keepdims=True), 1e-12)
    q_dot = np.clip(np.abs(np.sum(q_truth_n * q_est_n, axis=1)), 0.0, 1.0)
    data["nav_att_err_deg"] = np.degrees(2.0 * np.arccos(q_dot))
    if output.covariance:
        times = np.array([t for t, _ in output.covariance])
        matrices = np.array([p for _, p in output.covariance])
        if len(times) != len(data["nav_t"]) or not np.allclose(times, data["nav_t"]):
            raise ValueError("Covariance and navigation epochs disagree")
        error = np.hstack(
            [
                history.estimate.r_ned - history.truth.r_ned,
                history.estimate.v_ned - history.truth.v_ned,
            ]
        )
        data["cov_diag"] = np.diagonal(matrices, axis1=1, axis2=2)[:, [1, 0, 2, 4, 3, 5]]
        # Both Down states change sign in ENU, so their covariance is unchanged.
        data["vertical_covariance"] = matrices[:, [2, 5]][:, :, [2, 5]]
        data["nees"] = np.einsum(
            "ni,ni->n", error, np.linalg.solve(matrices, error[..., None])[..., 0]
        )
    records = output.records
    missing = [math.nan] * 3
    data["g_t"] = np.array([r["time_s"] for r in records])
    data["g_est_r"] = np.array([r["estimate"]["position_enu_m"] for r in records])
    data["g_est_v"] = np.array([r["estimate"]["velocity_enu_mps"] for r in records])
    data["g_est_mass"] = np.array([r["estimate"]["mass_kg"] for r in records])
    data["g_requested"] = np.array([r["requested_force_enu_n"] for r in records])
    data["g_limited"] = np.array([r.get("limited_force_enu_n", missing) for r in records])
    data["g_compute_s"] = np.array([r["compute_time_s"] for r in records])
    data["g_status"] = np.array([r["status"] for r in records], dtype=str)
    data["g_failure"] = np.array(
        [str(r["diagnostics"].get("failure", "")) for r in records], dtype=str
    )
    for name in ("raw_force_norm_n", "saturated_min", "saturated_max", "saturated_tilt"):
        data[f"g_{name}"] = np.array([r["diagnostics"].get(name, math.nan) for r in records])
    return data


def _finite(value):
    """Strict JSON: replace NaN and infinity by null."""
    if isinstance(value, dict):
        return {k: _finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def write_episode(output, directory, *, full_logs=False, workers=1):
    """Write manifest.json and summary.json always, series.npz for completed runs."""
    import numpy as np
    from omegaconf import OmegaConf

    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    problem = output.problem or load_config()
    (directory / "problem.json").write_text(
        json.dumps(problem, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    manifest = {
        "schema": 1,
        "spec": asdict(output.spec),
        "outcome": output.outcome,
        "git_commit": _git("rev-parse", "HEAD"),
        "git_dirty": bool(_git("status", "--porcelain", "--untracked-files=no")),
        "config_sha256": output.source_config_sha256 or data_digest(problem),
        "effective_config_sha256": data_digest(problem),
        "implementation_sha256": implementation_digest(),
        **guidance_settings_hashes(),
        "python": platform.python_version(),
        "platform": platform.platform(),
        "processor": platform.processor(),
        "cpu_count": os.cpu_count(),
        "workers": workers,
        "created_utc": datetime.now(timezone.utc).isoformat(),
    }
    summary = {"outcome": output.outcome, "error": output.error, "score": output.score}
    for name, payload in (("manifest", manifest), ("summary", summary)):
        (directory / f"{name}.json").write_text(
            json.dumps(_finite(payload), indent=2, allow_nan=False), encoding="utf-8"
        )
    if output.outcome == "completed":
        np.savez_compressed(directory / "series.npz", **_series(output))
    if full_logs:
        for name, cfg in output.configs.items():
            (directory / f"resolved_config_{name}.yaml").write_text(
                OmegaConf.to_yaml(cfg, resolve=True), encoding="utf-8"
            )
        if output.outcome == "completed":
            from sim.telemetry import write_telemetry

            write_telemetry(output.result, directory)
            (directory / "guidance.json").write_text(
                json.dumps(_finite(output.records), indent=2, allow_nan=False), encoding="utf-8"
            )
