"""One result row per episode directory, plus the interval used for pass rates."""

from __future__ import annotations

import json
import math
from pathlib import Path

LIMIT_POSITION_M = 2.0
LIMIT_SPEED_MPS = 2.0
DIVERGED_POSITION_M = 20.0
DIVERGED_SPEED_MPS = 10.0

# 95% two-sided chi-square(6) bounds for 6-state NEES consistency.
NEES_CHI2_6_LO = 1.2373442457912028
NEES_CHI2_6_HI = 14.44937533544792

_CASES_CACHE: dict[str, dict] | None = None


def _get_cases() -> dict[str, dict]:
    global _CASES_CACHE
    if _CASES_CACHE is None:
        from .cases import SCENARIOS, load_cases

        _CASES_CACHE = load_cases(SCENARIOS) if SCENARIOS.exists() else {}
    return _CASES_CACHE


def _direction_rate(force, times):
    import numpy as np

    size = np.linalg.norm(force, axis=1)
    if len(size) < 2 or not np.isfinite(force).all():
        return None
    dt = np.diff(times)
    valid = (dt > 1e-9) & (size[1:] > 1.0) & (size[:-1] > 1.0)
    if not valid.any():
        return 0.0
    unit = force / np.maximum(size[:, None], 1e-9)
    angle = np.degrees(np.arccos(np.clip(np.sum(unit[1:] * unit[:-1], axis=1), -1, 1)))
    return float(np.max(angle[valid] / dt[valid]))


def _extract_sampled_params(spec: dict, case: dict | None) -> dict[str, float | str]:
    """Extract sampled parameter values for cases that define a `sample` block."""
    if not case or not case.get("sample"):
        return {}
    out: dict[str, float | str] = {}
    sides = {
        "truth": spec.get("truth_overrides", {}),
        "sensor": spec.get("sensor_overrides", {}),
        "filter": spec.get("filter_overrides", {}),
    }
    for target in case["sample"]:
        if ":" in target:
            side, key = target.split(":", 1)
            val = sides.get(side, {}).get(key)
            col_base = f"param_{key.split('.')[-1]}"
        else:
            val = spec.get(target)
            col_base = f"param_{target}"
        if isinstance(val, (list, tuple)):
            for i, elem in enumerate(val):
                out[f"{col_base}_{i}"] = float(elem)
        elif isinstance(val, (int, float)):
            out[col_base] = float(val)
        elif val is not None:
            out[col_base] = str(val)
    return out


def episode_row(directory):
    """Levels L1-L4 and all Plan 2 §4.2 columns. Failed runs have no numbers, only levels."""
    import numpy as np

    from .problem import data_digest, load_config, make_problem

    directory = Path(directory)
    manifest = json.loads((directory / "manifest.json").read_text("utf-8"))
    summary = json.loads((directory / "summary.json").read_text("utf-8"))
    spec = manifest["spec"]
    case = _get_cases().get(spec["case_id"])
    group = case["group"] if case else str(spec["case_id"]).split("_", 1)[0]

    row: dict = {
        "case_id": spec["case_id"],
        "group": group,
        "method": spec["method"],
        "navigation": spec["navigation"],
        "time_policy": spec.get("time_policy", "fixed"),
        "seed": int(spec["seed"]),
        "outcome": summary["outcome"],
        "config_sha256": manifest.get("config_sha256"),
        "optimization_settings_sha256": manifest.get("optimization_settings_sha256"),
        "zem_zev_settings_sha256": manifest.get("zem_zev_settings_sha256"),
        "implementation_sha256": manifest.get("implementation_sha256"),
        "pairing_sha256": data_digest({k: v for k, v in spec.items() if k != "method"}),
        "git_commit": manifest.get("git_commit"),
    }
    row.update(_extract_sampled_params(spec, case))

    if summary["outcome"] != "completed":
        row.update(official_pass=False, terminal_ok=False, soft_contact=False, diverged=True)
        return row

    saved_problem = directory / "problem.json"
    config = load_config(saved_problem) if saved_problem.exists() else load_config()
    problem = make_problem(config)
    score = summary["score"]
    data = np.load(directory / "series.npz")
    t, r, v, mass, force = (data[k] for k in ("t", "r", "v", "mass", "force"))
    error_r = r[-1] - np.asarray(problem.target_position_enu_m)
    error_v = v[-1] - np.asarray(problem.target_velocity_enu_mps)
    position, speed = float(np.linalg.norm(error_r)), float(np.linalg.norm(error_v))
    contact = score.get("native_contact") or {}

    row.update(
        official_pass=bool(score["passed"]),
        terminal_ok=position <= config["evaluation"]["terminal_position_norm_m"]
        and speed <= config["evaluation"]["terminal_speed_mps"],
        soft_contact=contact.get("classification") == "soft",
        contact_quality_passed=bool(score.get("contact_quality_passed", False)),
        diverged=position > DIVERGED_POSITION_M or speed > DIVERGED_SPEED_MPS,
        failed_checks=";".join(k for k, ok in score["checks"].items() if not ok),
    )
    for check_name, check_ok in sorted(score["checks"].items()):
        row[f"check_{check_name}"] = bool(check_ok)

    row.update(
        position_error_m=position,
        speed_error_mps=speed,
        end_time_s=float(t[-1]),
        time_error_s=float(
            score.get("terminal_time_error_s", float(t[-1]) - float(config["time"]["duration_s"]))
        ),
        touchdown_sink_mps=contact.get("sink_mps"),
        touchdown_horizontal_speed_mps=contact.get("horizontal_speed_mps"),
        touchdown_tilt_deg=contact.get("tilt_deg"),
        touchdown_rate_radps=contact.get("rate_radps"),
        commanded_cutoff_time_s=score.get("commanded_cutoff_time_s"),
        coast_duration_s=score.get("coast_duration_s"),
        fuel_used_kg=float(mass[0] - mass[-1]),
    )
    for i, axis in enumerate("enu"):
        row[f"position_error_{axis}_m"] = float(error_r[i])
        row[f"speed_error_{axis}_mps"] = float(error_v[i])

    magnitude = np.linalg.norm(force, axis=1)
    cutoff = score.get("commanded_cutoff_time_s")
    coast = np.zeros(len(t), dtype=bool)
    if row["time_policy"] == "optimized" and cutoff is not None:
        coast = (t >= cutoff - 1e-9) & (magnitude <= 1.0)
    powered = ~coast
    dt = np.diff(t)
    acceleration = magnitude / mass
    row["delta_v_mps"] = float(np.sum(0.5 * (acceleration[1:] + acceleration[:-1]) * dt))

    # Actual plant force against the common envelope (engine on).
    tilt = np.degrees(np.arccos(np.clip(force[:, 2] / np.maximum(magnitude, 1e-9), -1, 1)))
    outside = np.maximum(problem.thrust_min_n - magnitude, magnitude - problem.thrust_max_n)
    excess = tilt - problem.maximum_thrust_tilt_deg
    outside[coast], excess[coast] = 0.0, 0.0
    row.update(
        min_force_n=float(magnitude[powered].min()) if powered.any() else 0.0,
        max_force_n=float(magnitude.max()),
        max_tilt_deg=float(tilt[powered].max()) if powered.any() else 0.0,
        tilt_excess_deg=float(max(excess.max(), 0.0)),
        tilt_violation_s=float(dt[excess[:-1] > 1e-6].sum()),
        force_violation_n=float(max(outside.max(), 0.0)),
        force_violation_s=float(dt[outside[:-1] > 1.0].sum()),
        min_altitude_m=float(r[:, 2].min()),
        max_vertical_speed_mps=float(v[:, 2].max()),
        dry_mass_margin_kg=float(mass[-1] - problem.model.dry_mass_kg),
        minimum_mass_margin_kg=float(mass[-1] - problem.model.minimum_mass_kg),
    )

    # Commanded force is judged separately from what the plant delivered.
    command = data["g_requested"]
    size = np.linalg.norm(command, axis=1)
    command_coast = np.zeros(len(size), dtype=bool)
    if row["time_policy"] == "optimized" and cutoff is not None:
        command_coast = (data["g_t"] >= cutoff - 1e-9) & (size <= 1.0)
    command_powered = ~command_coast
    cmd_tilt = np.degrees(np.arccos(np.clip(command[:, 2] / np.maximum(size, 1e-9), -1.0, 1.0)))
    cmd_tilt_excess = cmd_tilt - problem.maximum_thrust_tilt_deg
    cmd_tilt_excess[command_coast] = 0.0
    command_low_excess = np.where(command_powered, problem.thrust_min_n - size, 0.0)

    limited = data["g_limited"]
    if limited.size and np.all(np.isfinite(limited)):
        req_minus_lim_rms = float(np.sqrt(np.mean(np.sum((command - limited) ** 2, axis=1))))
    else:
        req_minus_lim_rms = None

    g_t = data["g_t"]
    max_dir_rate = _direction_rate(command, g_t)

    failures = [str(x) for x in data["g_failure"]]
    first_fail_idx = next((i for i, msg in enumerate(failures) if msg), None)
    first_failure = failures[first_fail_idx] if first_fail_idx is not None else ""
    first_failure_time_s = float(g_t[first_fail_idx]) if first_fail_idx is not None else None

    g_compute = data["g_compute_s"]
    row.update(
        commanded_force_violation_n=float(
            max(
                np.max(command_low_excess),
                np.max(size - problem.thrust_max_n),
                0.0,
            )
        ),
        commanded_tilt_excess_deg=float(max(cmd_tilt_excess.max(), 0.0)),
        saturated_min_fraction=float(np.mean(size <= problem.command_thrust_min_n + 1.0)),
        saturated_max_fraction=float(np.mean(size >= problem.thrust_max_n - 1.0)),
        saturated_tilt_fraction=float(np.mean(cmd_tilt >= problem.maximum_thrust_tilt_deg - 1e-3)),
        req_minus_lim_rms_n=req_minus_lim_rms,
        max_commanded_dir_rate_degps=max_dir_rate,
        max_limited_dir_rate_degps=_direction_rate(limited, g_t),
        fallback_ticks=int(np.sum(data["g_status"] == "fallback")),
        first_failure_time_s=first_failure_time_s,
        first_failure=first_failure,
        solve_count=score.get("optimization_solves"),
        preparation_time_s=score.get("guidance_preparation_time_s"),
        compute_mean_s=float(np.mean(g_compute)),
        compute_p95_s=float(np.percentile(g_compute, 95)),
        compute_max_s=float(g_compute.max()),
        deadline_misses=int(score["guidance_deadline_misses"]),
    )
    for name in ("saturated_min", "saturated_max", "saturated_tilt"):
        key = f"g_{name}"
        if key in data and np.isfinite(data[key]).any():
            row[f"{name}_fraction"] = float(np.nanmean(data[key]))

    nav_r = np.linalg.norm(data["nav_est_r"] - data["nav_truth_r"], axis=1)
    nav_v = np.linalg.norm(data["nav_est_v"] - data["nav_truth_v"], axis=1)
    if "nees" in data:
        nees = data["nees"]
        nees_cov = float(np.mean((nees >= NEES_CHI2_6_LO) & (nees <= NEES_CHI2_6_HI)))
    else:
        nees_cov = None
    if "nav_att_err_deg" in data:
        att_err = data["nav_att_err_deg"]
        att_rmse = float(np.sqrt(np.mean(att_err**2)))
        att_end = float(att_err[-1])
    else:
        att_rmse = None
        att_end = None
    row.update(
        nav_position_rmse_m=float(np.sqrt(np.mean(nav_r**2))),
        nav_position_end_m=float(nav_r[-1]),
        nav_speed_rmse_mps=float(np.sqrt(np.mean(nav_v**2))),
        nav_speed_end_mps=float(nav_v[-1]),
        nav_attitude_rmse_deg=att_rmse,
        nav_attitude_end_deg=att_end,
        nav_nees_coverage=nees_cov,
    )
    return row


def wilson(passed, total, z=1.959963984540054):
    """95% Wilson score interval for a pass rate."""
    if not 0 <= passed <= total or total == 0:
        raise ValueError("Need 0 <= passed <= total and total > 0")
    p = passed / total
    centre = p + z * z / (2 * total)
    half = z * math.sqrt(p * (1 - p) / total + z * z / (4 * total * total))
    scale = 1 + z * z / total
    return max(0.0, (centre - half) / scale), min(1.0, (centre + half) / scale)
