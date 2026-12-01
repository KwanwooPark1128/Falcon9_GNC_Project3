"""Generate Plan 2 verification figures (F1-F11) strictly from stored campaign logs.

Usage:
    python -m project3.plots results/campaigns/NAME [--methods M ...] [--dpi 150]
"""

from __future__ import annotations

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .analysis import (
    SWEEP_NOMINAL_VALUES,
    analyse_campaign,
    compute_breaking_points,
    compute_failure_breakdown,
    discover_episode_dirs,
)
from .cases import SCENARIOS, load_cases
from .episode import _finite
from .metrics import episode_row
from .problem import load_config, make_problem

METHOD_COLORS: dict[str, str] = {
    "zem_zev": "#0072B2",
    "optimization": "#D55E00",
    "reference": "#009E73",
}
METHOD_LABELS: dict[str, str] = {
    "zem_zev": "ZEM/ZEV",
    "optimization": "Optimization",
    "reference": "Reference (control)",
}
METHOD_STYLES: dict[str, str] = {
    "zem_zev": "-",
    "optimization": "-",
    "reference": "--",
}


def _color(method: str) -> str:
    return METHOD_COLORS.get(method, "#555555")


def _label(method: str) -> str:
    return METHOD_LABELS.get(method, method)


def _style(method: str) -> str:
    return METHOD_STYLES.get(method, "-")


def _ordered_methods(methods: set[str] | list[str]) -> list[str]:
    order = {"zem_zev": 0, "optimization": 1, "reference": 2}
    return sorted(set(methods), key=lambda m: (order.get(m, 99), m))


def _load_campaign_rows(campaign_dir: Path) -> tuple[list[dict], dict[tuple[str, str, int], Path]]:
    ep_dirs = discover_episode_dirs(campaign_dir)
    if not ep_dirs:
        raise ValueError(f"No episode directories found under {campaign_dir}")
    dir_map: dict[tuple[str, str, int], Path] = {}
    rows: list[dict] = []
    csv_path = campaign_dir / "analysis" / "episodes.csv"
    for d in ep_dirs:
        manifest = json.loads((d / "manifest.json").read_text("utf-8"))
        spec = manifest["spec"]
        dir_map[(str(spec["case_id"]), str(spec["method"]), int(spec["seed"]))] = d
    if csv_path.exists():
        with csv_path.open("r", encoding="utf-8", newline="") as stream:
            for raw in csv.DictReader(stream):
                rows.append(_parse_csv_row(raw))
    else:
        rows = [episode_row(d) for d in ep_dirs]
    return rows, dir_map


def _parse_csv_row(raw: dict[str, str]) -> dict:
    out: dict = {}
    for k, v in raw.items():
        if v == "":
            out[k] = None
        elif v in ("True", "False"):
            out[k] = v == "True"
        elif k in ("seed", "fallback_ticks", "deadline_misses", "solve_count"):
            try:
                out[k] = int(float(v))
            except ValueError:
                out[k] = v
        elif k in (
            "case_id",
            "group",
            "method",
            "navigation",
            "time_policy",
            "outcome",
            "git_commit",
            "failed_checks",
            "first_failure",
        ) or k.endswith("_sha256"):
            out[k] = v
        else:
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


def _short_commit(rows: list[dict]) -> str:
    commits = sorted({str(r.get("git_commit") or "")[:7] for r in rows if r.get("git_commit")})
    return ",".join(commits) if commits else "unknown"


def _add_footer(fig, text: str) -> None:
    fig.text(
        0.5,
        0.008,
        text,
        ha="center",
        va="bottom",
        fontsize=8,
        color="#444444",
    )


def _save(fig, path: Path, dpi: int) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    return path


def _pick_nominal_case(rows: list[dict], methods: list[str]) -> tuple[str | None, int]:
    available = {
        (str(r["case_id"]), str(r["method"]), int(r["seed"]))
        for r in rows
        if r.get("outcome") == "completed"
    }
    for cid in ("A_identity", "A_eskf"):
        if any((cid, m, 0) in available for m in methods):
            return cid, 0
    return None, 0


def _load_series_and_problem(ep_dir: Path):
    data = np.load(ep_dir / "series.npz")
    saved_problem = ep_dir / "problem.json"
    cfg = load_config(saved_problem) if saved_problem.exists() else load_config()
    problem = make_problem(cfg)
    return data, cfg, problem


def plot_f01_nominal_histories(
    rows: list[dict],
    dir_map: dict[tuple[str, str, int], Path],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    cid, seed = _pick_nominal_case(rows, methods)
    if cid is None:
        return None
    present = [m for m in methods if (cid, m, seed) in dir_map]
    if not present:
        return None

    fig, axes = plt.subplots(2, 2, figsize=(12, 8.5))
    ax_eu, ax_pos, ax_vel, ax_nav = axes.flat

    for m in present:
        data, _, _ = _load_series_and_problem(dir_map[(cid, m, seed)])
        t, r, v = data["t"], data["r"], data["v"]
        c, lbl, ls = _color(m), _label(m), _style(m)
        ax_eu.plot(r[:, 0], r[:, 2], color=c, ls=ls, lw=1.8, label=lbl)
        ax_pos.plot(t, r[:, 0], color=c, ls=ls, lw=1.4, label=f"{lbl} E")
        ax_pos.plot(t, r[:, 1], color=c, ls=":", lw=1.2, alpha=0.8)
        ax_pos.plot(t, r[:, 2], color=c, ls="-.", lw=1.5, alpha=0.9)
        ax_vel.plot(t, v[:, 0], color=c, ls=ls, lw=1.4, label=f"{lbl} vE")
        ax_vel.plot(t, v[:, 2], color=c, ls="-.", lw=1.5, alpha=0.9, label=f"{lbl} vU")
        nav_err = np.linalg.norm(data["nav_est_r"] - data["nav_truth_r"], axis=1)
        ax_nav.plot(data["nav_t"], nav_err, color=c, ls=ls, lw=1.5, label=lbl)

    ax_eu.scatter([0.0], [0.0], color="black", marker="x", s=50, zorder=5, label="Target")
    ax_eu.set_title("Trajectory Profile (East–Up)")
    ax_eu.set_xlabel("East Position [m]")
    ax_eu.set_ylabel("Altitude Up [m]")
    ax_eu.grid(True, alpha=0.3)
    ax_eu.legend(fontsize=8)

    ax_pos.set_title("Position Histories (solid=E, dot=N, dashdot=U)")
    ax_pos.set_xlabel("Time [s]")
    ax_pos.set_ylabel("Position ENU [m]")
    ax_pos.grid(True, alpha=0.3)
    ax_pos.legend(fontsize=8)

    ax_vel.set_title("Velocity Histories (solid=vE, dashdot=vU)")
    ax_vel.set_xlabel("Time [s]")
    ax_vel.set_ylabel("Velocity ENU [m/s]")
    ax_vel.grid(True, alpha=0.3)
    ax_vel.legend(fontsize=8, ncol=2)

    ax_nav.set_title("Navigation Position Estimation Error ‖r̂ − r‖")
    ax_nav.set_xlabel("Time [s]")
    ax_nav.set_ylabel("Position Error Norm [m]")
    ax_nav.grid(True, alpha=0.3)
    ax_nav.legend(fontsize=8)

    fig.suptitle(f"F1: Nominal Trajectory, Position, Velocity & Estimate ({cid}, seed {seed})")
    _add_footer(
        fig,
        f"Case: {cid} | Methods: {', '.join(present)} | N=1/method | Commit: {_short_commit(rows)}",
    )
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    return _save(fig, out_dir / "F01_nominal_histories.png", dpi)


def plot_f02_thrust_and_acceleration(
    rows: list[dict],
    dir_map: dict[tuple[str, str, int], Path],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    cid, seed = _pick_nominal_case(rows, methods)
    if cid is None:
        return None
    present = [m for m in methods if (cid, m, seed) in dir_map]
    if not present:
        return None

    fig, axes = plt.subplots(2, 2, figsize=(12, 8.5))
    ax_mag, ax_tilt, ax_acc, ax_az = axes.flat
    t_min_kn = t_max_kn = max_tilt = None

    for m in present:
        data, _, prob = _load_series_and_problem(dir_map[(cid, m, seed)])
        t, mass, force = data["t"], data["mass"], data["force"]
        g_t, g_req, g_lim = data["g_t"], data["g_requested"], data["g_limited"]
        t_min_kn = prob.thrust_min_n / 1000.0
        t_max_kn = prob.thrust_max_n / 1000.0
        max_tilt = prob.maximum_thrust_tilt_deg

        f_norm = np.linalg.norm(force, axis=1)
        req_norm = np.linalg.norm(g_req, axis=1)
        c, lbl, ls = _color(m), _label(m), _style(m)

        ax_mag.plot(t, f_norm / 1000.0, color=c, ls=ls, lw=1.7, label=f"{lbl} actual")
        ax_mag.plot(g_t, req_norm / 1000.0, color=c, ls=":", lw=1.2, alpha=0.8, label=f"{lbl} req")
        if g_lim.size and np.all(np.isfinite(g_lim)):
            lim_norm = np.linalg.norm(g_lim, axis=1)
            ax_mag.plot(g_t, lim_norm / 1000.0, color=c, ls="-.", lw=1.0, alpha=0.6)

        powered = f_norm > 1.0
        tilt = np.where(
            powered,
            np.degrees(np.arccos(np.clip(force[:, 2] / np.maximum(f_norm, 1e-9), -1.0, 1.0))),
            np.nan,
        )
        ax_tilt.plot(t, tilt, color=c, ls=ls, lw=1.7, label=lbl)

        acc = f_norm / np.maximum(mass, 1.0)
        ax_acc.plot(t, acc, color=c, ls=ls, lw=1.7, label=lbl)

        horiz = np.hypot(force[:, 0], force[:, 1])
        az = np.where(horiz > 1e3, np.degrees(np.arctan2(force[:, 1], force[:, 0])), np.nan)
        ax_az.plot(t, az, color=c, ls=ls, lw=1.4, label=lbl)

    if t_min_kn is not None and t_max_kn is not None:
        ax_mag.axhline(t_min_kn, color="black", ls="--", lw=1.0, label="Common limits")
        ax_mag.axhline(t_max_kn, color="black", ls="--", lw=1.0)
    ax_mag.set_title("Thrust Magnitude (Actual vs. Requested)")
    ax_mag.set_xlabel("Time [s]")
    ax_mag.set_ylabel("Force [kN]")
    ax_mag.grid(True, alpha=0.3)
    ax_mag.legend(fontsize=7, ncol=2)

    if max_tilt is not None:
        ax_tilt.axhline(max_tilt, color="red", ls="--", lw=1.1, label=f"{max_tilt:.0f}° cone")
        ax_tilt.axhline(5.0, color="gray", ls=":", lw=1.0, label="5° touchdown limit")
    ax_tilt.set_title("Thrust Tilt Angle from Vertical")
    ax_tilt.set_xlabel("Time [s]")
    ax_tilt.set_ylabel("Tilt Angle [deg]")
    ax_tilt.grid(True, alpha=0.3)
    ax_tilt.legend(fontsize=8)

    ax_acc.set_title("Thrust Acceleration Magnitude ‖F‖/m")
    ax_acc.set_xlabel("Time [s]")
    ax_acc.set_ylabel("Acceleration [m/s²]")
    ax_acc.grid(True, alpha=0.3)
    ax_acc.legend(fontsize=8)

    ax_az.set_title("Thrust Azimuth Angle (when ‖F_horiz‖ > 1 kN)")
    ax_az.set_xlabel("Time [s]")
    ax_az.set_ylabel("Azimuth atan2(F_N, F_E) [deg]")
    ax_az.grid(True, alpha=0.3)
    ax_az.legend(fontsize=8)

    fig.suptitle(f"F2: Guidance Acceleration, Thrust Magnitude & Direction ({cid}, seed {seed})")
    _add_footer(
        fig,
        f"Case: {cid} | Methods: {', '.join(present)} | N=1/method | Commit: {_short_commit(rows)}",
    )
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    return _save(fig, out_dir / "F02_thrust_and_acceleration.png", dpi)


def compute_diagnostic_zem_zev(data, problem):
    """Gravity-only diagnostic ZEM and ZEV from logged guidance estimates (Plan 2 §5)."""
    g_t = np.asarray(data["g_t"], dtype=float)
    r_hat = np.asarray(data["g_est_r"], dtype=float)
    v_hat = np.asarray(data["g_est_v"], dtype=float)
    t_f = float(problem.terminal_time_s)
    tgo = np.maximum(t_f - g_t, 0.0)[:, None]
    r_t = np.asarray(problem.target_position_enu_m, dtype=float)[None, :]
    v_t = np.asarray(problem.target_velocity_enu_mps, dtype=float)[None, :]
    g = np.asarray(problem.gravity_enu_mps2, dtype=float)[None, :]
    zem = r_t - (r_hat + v_hat * tgo + 0.5 * g * (tgo**2))
    zev = v_t - (v_hat + g * tgo)
    return g_t, zem, zev


def plot_f03_zem_zev_histories(
    rows: list[dict],
    dir_map: dict[tuple[str, str, int], Path],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    cid, seed = _pick_nominal_case(rows, methods)
    if cid is None:
        return None
    present = [m for m in methods if (cid, m, seed) in dir_map]
    if not present:
        return None

    fig, axes = plt.subplots(2, 2, figsize=(12, 8.5))
    ax_zn, ax_za, ax_vn, ax_va = axes.flat

    for m in present:
        data, _, prob = _load_series_and_problem(dir_map[(cid, m, seed)])
        g_t, zem, zev = compute_diagnostic_zem_zev(data, prob)
        c, lbl, ls = _color(m), _label(m), _style(m)
        ax_zn.plot(g_t, np.linalg.norm(zem, axis=1), color=c, ls=ls, lw=1.8, label=lbl)
        ax_za.plot(g_t, zem[:, 0], color=c, ls=ls, lw=1.4, label=f"{lbl} E")
        ax_za.plot(g_t, zem[:, 2], color=c, ls="-.", lw=1.4, label=f"{lbl} U")
        ax_vn.plot(g_t, np.linalg.norm(zev, axis=1), color=c, ls=ls, lw=1.8, label=lbl)
        ax_va.plot(g_t, zev[:, 0], color=c, ls=ls, lw=1.4, label=f"{lbl} E")
        ax_va.plot(g_t, zev[:, 2], color=c, ls="-.", lw=1.4, label=f"{lbl} U")

    ax_zn.set_title("Diagnostic ‖ZEM‖ vs. Time")
    ax_zn.set_xlabel("Time [s]")
    ax_zn.set_ylabel("‖ZEM‖ [m]")
    ax_zn.grid(True, alpha=0.3)
    ax_zn.legend(fontsize=8)

    ax_za.set_title("Diagnostic ZEM Components (solid=E, dashdot=U)")
    ax_za.set_xlabel("Time [s]")
    ax_za.set_ylabel("ZEM [m]")
    ax_za.grid(True, alpha=0.3)
    ax_za.legend(fontsize=8, ncol=2)

    ax_vn.set_title("Diagnostic ‖ZEV‖ vs. Time")
    ax_vn.set_xlabel("Time [s]")
    ax_vn.set_ylabel("‖ZEV‖ [m/s]")
    ax_vn.grid(True, alpha=0.3)
    ax_vn.legend(fontsize=8)

    ax_va.set_title("Diagnostic ZEV Components (solid=E, dashdot=U)")
    ax_va.set_xlabel("Time [s]")
    ax_va.set_ylabel("ZEV [m/s]")
    ax_va.grid(True, alpha=0.3)
    ax_va.legend(fontsize=8, ncol=2)

    fig.suptitle(f"F3: Diagnostic Gravity-Only ZEM & ZEV Histories ({cid}, seed {seed})")
    _add_footer(
        fig,
        "Diagnostic gravity-only formula (drag excluded; may differ from ZEM/ZEV internal) | "
        f"Case: {cid} | Commit: {_short_commit(rows)}",
    )
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    return _save(fig, out_dir / "F03_zem_zev_histories.png", dpi)


def plot_f04_terminal_scatter(
    rows: list[dict],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    # Prefer A_eskf; fall back to all completed non-diverged runs
    eskf_rows = [
        r for r in rows if r.get("case_id") == "A_eskf" and r.get("outcome") == "completed"
    ]
    title_case = "A_eskf"
    if not eskf_rows:
        eskf_rows = [r for r in rows if r.get("outcome") == "completed"]
        title_case = "All completed cases"
    if not eskf_rows:
        return None

    fig, (ax_p, ax_v) = plt.subplots(1, 2, figsize=(11.5, 5.2))
    theta = np.linspace(0, 2 * np.pi, 200)
    ax_p.plot(2.0 * np.cos(theta), 2.0 * np.sin(theta), "k--", lw=1.1, label="2.0 m limit")
    ax_v.plot(2.0 * np.cos(theta), 2.0 * np.sin(theta), "k--", lw=1.1, label="2.0 m/s limit")

    counts = []
    for m in methods:
        m_rows = [r for r in eskf_rows if r.get("method") == m]
        if not m_rows:
            continue
        counts.append(f"{m}={len(m_rows)}")
        pe = [
            float(r["position_error_e_m"])
            for r in m_rows
            if r.get("position_error_e_m") is not None
        ]
        pn = [
            float(r["position_error_n_m"])
            for r in m_rows
            if r.get("position_error_n_m") is not None
        ]
        ve = [
            float(r["speed_error_e_mps"]) for r in m_rows if r.get("speed_error_e_mps") is not None
        ]
        vn = [
            float(r["speed_error_n_mps"]) for r in m_rows if r.get("speed_error_n_mps") is not None
        ]
        ax_p.scatter(pe, pn, color=_color(m), alpha=0.75, s=36, label=_label(m))
        ax_v.scatter(ve, vn, color=_color(m), alpha=0.75, s=36, label=_label(m))

    for ax, title, xl, yl in (
        (ax_p, "Terminal Horizontal Position Error (E–N)", "East Error [m]", "North Error [m]"),
        (
            ax_v,
            "Terminal Horizontal Velocity Error (E–N)",
            "East Vel Error [m/s]",
            "North Vel Error [m/s]",
        ),
    ):
        ax.axhline(0.0, color="gray", lw=0.6)
        ax.axvline(0.0, color="gray", lw=0.6)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_title(title)
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)

    fig.suptitle(f"F4: Terminal Position & Velocity Error Scatter ({title_case})")
    _add_footer(fig, f"Case: {title_case} | N: {', '.join(counts)} | Commit: {_short_commit(rows)}")
    fig.tight_layout(rect=(0, 0.04, 1, 0.94))
    return _save(fig, out_dir / "F04_terminal_scatter.png", dpi)


def plot_f05_fuel_and_constraints(
    rows: list[dict],
    dir_map: dict[tuple[str, str, int], Path],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    completed = [r for r in rows if r.get("outcome") == "completed"]
    if not completed:
        return None

    fig, axes = plt.subplots(2, 2, figsize=(12, 8.2))
    ax_mass, ax_margin, ax_fuel, ax_dv = axes.flat

    cid, seed = _pick_nominal_case(rows, methods)
    if cid is not None:
        for m in methods:
            if (cid, m, seed) not in dir_map:
                continue
            data, _, prob = _load_series_and_problem(dir_map[(cid, m, seed)])
            t, mass, force = data["t"], data["mass"], data["force"]
            f_norm = np.linalg.norm(force, axis=1)
            margin_kn = np.minimum(f_norm - prob.thrust_min_n, prob.thrust_max_n - f_norm) / 1000.0
            ax_mass.plot(t, mass, color=_color(m), ls=_style(m), lw=1.7, label=_label(m))
            ax_margin.plot(t, margin_kn, color=_color(m), ls=_style(m), lw=1.5, label=_label(m))
        ax_margin.axhline(0.0, color="red", ls="--", lw=1.0, label="Violation boundary")

    ax_mass.set_title(f"Nominal Mass History ({cid or 'n/a'})")
    ax_mass.set_xlabel("Time [s]")
    ax_mass.set_ylabel("Vehicle Mass [kg]")
    ax_mass.grid(True, alpha=0.3)
    ax_mass.legend(fontsize=8)

    ax_margin.set_title(f"Thrust Envelope Margin min(F−Tmin, Tmax−F) ({cid or 'n/a'})")
    ax_margin.set_xlabel("Time [s]")
    ax_margin.set_ylabel("Margin [kN]")
    ax_margin.grid(True, alpha=0.3)
    ax_margin.legend(fontsize=8)

    # Fuel & delta-v boxplots across non-diverged runs with t >= 32.9 s
    valid = [
        r
        for r in completed
        if not bool(r.get("diverged"))
        and r.get("end_time_s") is not None
        and float(r["end_time_s"]) >= 32.9
    ]
    fuel_data, dv_data, labels, colors = [], [], [], []
    for m in methods:
        f_vals = [
            float(r["fuel_used_kg"])
            for r in valid
            if r.get("method") == m and r.get("fuel_used_kg") is not None
        ]
        d_vals = [
            float(r["delta_v_mps"])
            for r in valid
            if r.get("method") == m and r.get("delta_v_mps") is not None
        ]
        if f_vals:
            fuel_data.append(f_vals)
            dv_data.append(d_vals)
            labels.append(f"{_label(m)}\n(n={len(f_vals)})")
            colors.append(_color(m))

    if fuel_data:
        bp_f = ax_fuel.boxplot(fuel_data, tick_labels=labels, patch_artist=True)
        for patch, col in zip(bp_f["boxes"], colors, strict=True):
            patch.set_facecolor(col)
            patch.set_alpha(0.5)
        bp_d = ax_dv.boxplot(dv_data, tick_labels=labels, patch_artist=True)
        for patch, col in zip(bp_d["boxes"], colors, strict=True):
            patch.set_facecolor(col)
            patch.set_alpha(0.5)

    ax_fuel.set_title("Fuel Used (Non-diverged, t_end ≥ 32.9 s)")
    ax_fuel.set_ylabel("Fuel Used [kg]")
    ax_fuel.grid(True, axis="y", alpha=0.3)

    ax_dv.set_title("Total Δv = ∫‖F‖/m dt (Non-diverged, t_end ≥ 32.9 s)")
    ax_dv.set_ylabel("Δv [m/s]")
    ax_dv.grid(True, axis="y", alpha=0.3)

    fig.suptitle("F5: Propellant Usage, Δv & Thrust Constraint Margins")
    _add_footer(fig, f"Valid fuel runs: {len(valid)} | Commit: {_short_commit(rows)}")
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    return _save(fig, out_dir / "F05_fuel_and_constraints.png", dpi)


def plot_f06_compute_time(
    rows: list[dict],
    dir_map: dict[tuple[str, str, int], Path],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    completed = [r for r in rows if r.get("outcome") == "completed"]
    if not completed:
        return None

    fig, (ax_trace, ax_cdf) = plt.subplots(1, 2, figsize=(12, 5.0))
    cid, seed = _pick_nominal_case(rows, methods)
    if cid is not None:
        for m in methods:
            if (cid, m, seed) not in dir_map:
                continue
            data, _, _ = _load_series_and_problem(dir_map[(cid, m, seed)])
            g_t = data["g_t"]
            ct_ms = data["g_compute_s"] * 1000.0
            ax_trace.plot(g_t, ct_ms, color=_color(m), ls=_style(m), lw=1.4, label=_label(m))
            fb = data["g_status"] == "fallback"
            if np.any(fb):
                ax_trace.scatter(g_t[fb], ct_ms[fb], color="red", marker="x", s=28, zorder=5)

    ax_trace.axhline(100.0, color="red", ls="--", lw=1.1, label="100 ms deadline")
    ax_trace.set_yscale("log")
    ax_trace.set_title(f"Per-Tick Compute Time ({cid or 'n/a'}, seed {seed})")
    ax_trace.set_xlabel("Time [s]")
    ax_trace.set_ylabel("Compute Time [ms] (log)")
    ax_trace.grid(True, alpha=0.3)
    ax_trace.legend(fontsize=8)

    for m in methods:
        vals = sorted(
            float(r["compute_p95_s"]) * 1000.0
            for r in completed
            if r.get("method") == m and r.get("compute_p95_s") is not None
        )
        if not vals:
            continue
        y = np.arange(1, len(vals) + 1) / len(vals)
        ax_cdf.step(
            vals,
            y,
            where="post",
            color=_color(m),
            ls=_style(m),
            lw=1.8,
            label=f"{_label(m)} (n={len(vals)})",
        )

    ax_cdf.axvline(100.0, color="red", ls="--", lw=1.1, label="100 ms deadline")
    ax_cdf.set_xscale("log")
    ax_cdf.set_title("Episode p95 Compute Time ECDF (All Completed Runs)")
    ax_cdf.set_xlabel("Episode p95 Compute Time [ms] (log)")
    ax_cdf.set_ylabel("Cumulative Fraction")
    ax_cdf.grid(True, alpha=0.3)
    ax_cdf.legend(fontsize=8)

    fig.suptitle("F6: Guidance Computation Time & Deadline Margin")
    _add_footer(fig, f"Completed runs: {len(completed)} | Commit: {_short_commit(rows)}")
    fig.tight_layout(rect=(0, 0.04, 1, 0.94))
    return _save(fig, out_dir / "F06_compute_time.png", dpi)


def plot_f07_pass_rates(
    summary: dict,
    rows: list[dict],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    cases_dict = summary.get("cases") or {}
    if not cases_dict:
        return None
    case_ids = sorted(cases_dict)
    n_cases = len(case_ids)
    fig_h = max(4.5, 0.35 * n_cases + 1.8)
    fig, (ax_l1, ax_l2) = plt.subplots(1, 2, figsize=(13, fig_h), sharey=True)

    y_base = np.arange(n_cases)
    bar_h = 0.8 / max(len(methods), 1)

    for ax, level, title in (
        (ax_l1, "official_pass", "L1 Official Pass Rate (95% Wilson CI)"),
        (ax_l2, "terminal_ok", "L2 Terminal OK Rate (95% Wilson CI)"),
    ):
        for idx, m in enumerate(methods):
            offset = (idx - (len(methods) - 1) / 2.0) * bar_h
            rates, err_lo, err_hi = [], [], []
            for cid in case_ids:
                entry = cases_dict.get(cid, {}).get(m, {}).get(level)
                if entry and entry.get("n"):
                    r = entry["rate"]
                    lo, hi = entry["ci95"]
                    rates.append(100.0 * r)
                    err_lo.append(100.0 * max(r - lo, 0.0))
                    err_hi.append(100.0 * max(hi - r, 0.0))
                else:
                    rates.append(0.0)
                    err_lo.append(0.0)
                    err_hi.append(0.0)
            ax.barh(
                y_base + offset,
                rates,
                height=bar_h * 0.9,
                color=_color(m),
                alpha=0.82,
                xerr=[err_lo, err_hi],
                capsize=2,
                error_kw={"lw": 0.9, "ecolor": "#222222"},
                label=_label(m),
            )
        ax.set_xlim(0, 105)
        ax.set_xlabel("Pass Rate [%]")
        ax.set_title(title)
        ax.grid(True, axis="x", alpha=0.3)

    ax_l1.set_yticks(y_base)
    ax_l1.set_yticklabels(case_ids, fontsize=8)
    ax_l1.invert_yaxis()
    handles, labels = ax_l2.get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.955),
        ncol=len(methods),
        fontsize=8,
        frameon=True,
    )

    fig.suptitle("F7: Pass Rates by Case & Outcome Level (95% Wilson Intervals)", y=0.99)
    _add_footer(fig, f"Cases: {n_cases} | Commit: {_short_commit(rows)}")
    fig.tight_layout(rect=(0, 0.03, 1, 0.92))
    return _save(fig, out_dir / "F07_pass_rates.png", dpi)


def plot_f08_sweep_curves(
    rows: list[dict],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    cases = load_cases(SCENARIOS) if SCENARIOS.exists() else {}
    bp = compute_breaking_points(rows, cases=cases)
    sweeps = bp.get("sweeps") or {}
    if not sweeps:
        return None

    # Group completed position errors by (sweep, method, value)
    pts: dict[str, dict[str, dict[float, list[float]]]] = defaultdict(
        lambda: defaultdict(lambda: defaultdict(list))
    )
    for r in rows:
        if r.get("outcome") != "completed" or r.get("position_error_m") is None:
            continue
        c = cases.get(str(r["case_id"]))
        if not c or "sweep" not in c:
            continue
        pts[str(c["sweep"])][str(r["method"])][float(c["value"])].append(
            float(r["position_error_m"])
        )

    sweep_names = sorted(pts)
    if not sweep_names:
        return None

    ncols = min(2, len(sweep_names))
    nrows = (len(sweep_names) + ncols - 1) // ncols
    fig, axes = plt.subplots(nrows, ncols, figsize=(6.2 * ncols, 4.0 * nrows), squeeze=False)

    for idx, sw in enumerate(sweep_names):
        ax = axes[idx // ncols][idx % ncols]
        nom = SWEEP_NOMINAL_VALUES.get(sw, 0.0)
        for m in methods:
            vmap = pts[sw].get(m, {})
            if not vmap:
                continue
            xs = sorted(vmap)
            ys = [float(np.median(vmap[x])) for x in xs]
            ax.plot(
                xs, ys, marker="o", ms=4, color=_color(m), ls=_style(m), lw=1.6, label=_label(m)
            )
            # Mark L2 breaking points
            for dname in ("negative", "positive"):
                bval = (
                    sweeps.get(sw, {})
                    .get("methods", {})
                    .get(m, {})
                    .get(dname, {})
                    .get("terminal_ok", {})
                    .get("breaking_value")
                )
                if bval is not None and bval in vmap:
                    ax.scatter(
                        [bval],
                        [float(np.median(vmap[bval]))],
                        color=_color(m),
                        edgecolor="black",
                        marker="X",
                        s=70,
                        zorder=6,
                    )
        ax.axhline(2.0, color="red", ls="--", lw=1.0, label="2.0 m L2 limit")
        ax.axvline(nom, color="gray", ls=":", lw=0.9)
        ax.set_yscale("log")
        ax.set_title(f"Sweep: {sw}")
        ax.set_xlabel("Perturbation Value")
        ax.set_ylabel("Terminal Pos Error [m] (log)")
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=7)

    for idx in range(len(sweep_names), nrows * ncols):
        axes[idx // ncols][idx % ncols].axis("off")

    fig.suptitle("F8: One-Factor Sensitivity Sweeps (X = L2 Breaking Point)")
    _add_footer(fig, f"Sweeps: {len(sweep_names)} | Commit: {_short_commit(rows)}")
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    return _save(fig, out_dir / "F08_sweep_curves.png", dpi)


def plot_f09_tornado_sensitivity(
    rows: list[dict],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    completed = [
        r for r in rows if r.get("outcome") == "completed" and r.get("position_error_m") is not None
    ]
    if not completed:
        return None

    med_by_cm: dict[tuple[str, str], float] = {}
    nav_by_case: dict[str, str] = {}
    grouped: dict[tuple[str, str], list[float]] = defaultdict(list)
    for r in completed:
        cid = str(r["case_id"])
        grouped[(cid, str(r["method"]))].append(float(r["position_error_m"]))
        nav_by_case[cid] = str(r.get("navigation", "identity"))
    for k, vals in grouped.items():
        med_by_cm[k] = float(np.median(vals))

    # Compare non-baseline cases against A_identity (identity nav) or A_eskf (ESKF nav)
    delta_by_case: dict[str, dict[str, float]] = defaultdict(dict)
    for (cid, m), med_val in med_by_cm.items():
        if cid in ("A_identity", "A_eskf"):
            continue
        base_cid = "A_eskf" if nav_by_case.get(cid) == "synthetic_eskf" else "A_identity"
        if (base_cid, m) in med_by_cm:
            delta_by_case[cid][m] = med_val - med_by_cm[(base_cid, m)]

    if not delta_by_case:
        return None

    # Top 15 cases by maximum absolute delta across methods
    ranked = sorted(
        delta_by_case,
        key=lambda cid: max(abs(v) for v in delta_by_case[cid].values()),
        reverse=True,
    )[:15]

    fig_h = max(4.5, 0.42 * len(ranked) + 1.5)
    fig, ax = plt.subplots(figsize=(10.5, fig_h))
    y = np.arange(len(ranked))
    bar_h = 0.8 / max(len(methods), 1)
    for idx, m in enumerate(methods):
        offset = (idx - (len(methods) - 1) / 2.0) * bar_h
        vals = [delta_by_case[cid].get(m, 0.0) for cid in ranked]
        ax.barh(y + offset, vals, height=bar_h * 0.9, color=_color(m), alpha=0.85, label=_label(m))

    ax.axvline(0.0, color="black", lw=0.9)
    max_abs = max(abs(v) for cid in ranked for v in delta_by_case[cid].values())
    if max_abs > 20.0:
        ax.set_xscale("symlog", linthresh=1.0)
        ax.set_xlabel("Δ Median Terminal Position Error vs. Baseline [m] (symlog, linthresh=1 m)")
    else:
        ax.set_xlabel("Δ Median Terminal Position Error vs. Baseline [m]")
    ax.set_yticks(y)
    ax.set_yticklabels(ranked, fontsize=8)
    ax.invert_yaxis()
    ax.set_title("F9: Tornado Chart — Top Perturbation Impacts on Median Position Error")
    ax.grid(True, axis="x", alpha=0.3)
    ax.legend(fontsize=8)
    _add_footer(fig, f"Showing top {len(ranked)} cases | Commit: {_short_commit(rows)}")
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    return _save(fig, out_dir / "F09_tornado_sensitivity.png", dpi)


def plot_f10_mc_dispersion_bands(
    rows: list[dict],
    dir_map: dict[tuple[str, str, int], Path],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    target_cases = [
        cid
        for cid in ("A_eskf", "E_mc", "E_mc_half", "B_mc")
        if any(r.get("case_id") == cid and r.get("outcome") == "completed" for r in rows)
    ]
    if not target_cases:
        return None

    t_grid = np.linspace(0.0, 33.0, 331)
    fig, axes = plt.subplots(
        len(target_cases), 3, figsize=(13.5, 3.8 * len(target_cases)), squeeze=False
    )

    for row_i, cid in enumerate(target_cases):
        ax_alt, ax_spd, ax_thr = axes[row_i]
        for m in methods:
            ep_dirs = [
                dir_map[(cid, m, int(r["seed"]))]
                for r in rows
                if r.get("case_id") == cid
                and r.get("method") == m
                and r.get("outcome") == "completed"
                and (cid, m, int(r["seed"])) in dir_map
            ]
            if not ep_dirs:
                continue
            alts, spds, thrs = [], [], []
            for d in ep_dirs:
                data = np.load(d / "series.npz")
                t = data["t"]
                alts.append(np.interp(t_grid, t, data["r"][:, 2], right=np.nan))
                spds.append(np.interp(t_grid, t, np.linalg.norm(data["v"], axis=1), right=np.nan))
                thrs.append(
                    np.interp(
                        t_grid, t, np.linalg.norm(data["force"], axis=1) / 1000.0, right=np.nan
                    )
                )

            c, lbl, ls = _color(m), f"{_label(m)} (n={len(ep_dirs)})", _style(m)
            for ax, arr in (
                (ax_alt, np.asarray(alts)),
                (ax_spd, np.asarray(spds)),
                (ax_thr, np.asarray(thrs)),
            ):
                with np.errstate(all="ignore"):
                    p5 = np.nanpercentile(arr, 5, axis=0)
                    p50 = np.nanpercentile(arr, 50, axis=0)
                    p95 = np.nanpercentile(arr, 95, axis=0)
                ax.fill_between(t_grid, p5, p95, color=c, alpha=0.18)
                ax.plot(t_grid, p50, color=c, ls=ls, lw=1.6, label=lbl)

        ax_alt.set_title(f"{cid}: Altitude (median, 5–95%)")
        ax_alt.set_xlabel("Time [s]")
        ax_alt.set_ylabel("Altitude [m]")
        ax_spd.set_title(f"{cid}: Speed (median, 5–95%)")
        ax_spd.set_xlabel("Time [s]")
        ax_spd.set_ylabel("Speed [m/s]")
        ax_thr.set_title(f"{cid}: Actual Thrust (median, 5–95%)")
        ax_thr.set_xlabel("Time [s]")
        ax_thr.set_ylabel("Thrust [kN]")
        for ax in (ax_alt, ax_spd, ax_thr):
            ax.grid(True, alpha=0.3)
        ax_alt.legend(fontsize=7)

    fig.suptitle("F10: Monte Carlo & ESKF Dispersion Bands (Median & 5–95% Envelopes)")
    _add_footer(fig, f"Cases: {', '.join(target_cases)} | Commit: {_short_commit(rows)}")
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    return _save(fig, out_dir / "F10_mc_dispersion_bands.png", dpi)


def plot_f11_failure_breakdown(
    rows: list[dict],
    methods: list[str],
    out_dir: Path,
    dpi: int,
) -> Path | None:
    fb = compute_failure_breakdown(rows)
    by_method = fb.get("by_method") or {}
    present = [m for m in methods if m in by_method and by_method[m]["evaluated"] > 0]
    if not present:
        return None

    categories = sorted(
        {cat for m in present for cat in by_method[m]["first_failed_check"]},
        key=lambda c: (0 if c == "passed" else 1, c),
    )
    fig, (ax_chk, ax_solv) = plt.subplots(1, 2, figsize=(13.0, 5.2))
    y = np.arange(len(present))
    left = np.zeros(len(present))
    fail_palette = [
        "#d62728",
        "#ff7f0e",
        "#9467bd",
        "#8c564b",
        "#e377c2",
        "#1f77b4",
        "#bcbd22",
        "#17becf",
        "#7f7f7f",
        "#f7b6d2",
        "#c5b0d5",
        "#ffbb78",
    ]

    fail_idx = 0
    for cat in categories:
        counts = np.array(
            [by_method[m]["first_failed_check"].get(cat, 0) for m in present], dtype=float
        )
        if cat == "passed":
            color = "#2ca02c"
        else:
            color = fail_palette[fail_idx % len(fail_palette)]
            fail_idx += 1
        ax_chk.barh(y, counts, left=left, color=color, label=cat)
        left += counts

    ax_chk.set_yticks(y)
    ax_chk.set_yticklabels([_label(m) for m in present])
    ax_chk.set_xlabel("Episode Count")
    ax_chk.set_title("Outcome by First Failed Check")
    ax_chk.grid(True, axis="x", alpha=0.3)
    ax_chk.legend(
        fontsize=7,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.18),
        ncol=3,
        frameon=True,
    )

    solver_msgs = sorted({msg for m in present for msg in by_method[m]["solver_failures"]})
    if solver_msgs:
        y_s = np.arange(len(solver_msgs))
        bar_h = 0.8 / max(len(present), 1)
        for idx, m in enumerate(present):
            offset = (idx - (len(present) - 1) / 2.0) * bar_h
            vals = [by_method[m]["solver_failures"].get(msg, 0) for msg in solver_msgs]
            ax_solv.barh(y_s + offset, vals, height=bar_h * 0.9, color=_color(m), label=_label(m))
        ax_solv.set_yticks(y_s)
        ax_solv.set_yticklabels([s[:40] for s in solver_msgs], fontsize=7)
        ax_solv.invert_yaxis()
        ax_solv.legend(fontsize=8)
    else:
        ax_solv.text(
            0.5,
            0.5,
            "No solver failure messages recorded",
            ha="center",
            va="center",
            transform=ax_solv.transAxes,
        )
    ax_solv.set_xlabel("Episode Count")
    ax_solv.set_title("Recorded Solver Failure Messages")
    ax_solv.grid(True, axis="x", alpha=0.3)

    fig.suptitle("F11: Failure Mode Breakdown by First Failed Check & Solver Status")
    _add_footer(fig, f"Methods: {', '.join(present)} | Commit: {_short_commit(rows)}")
    fig.tight_layout(rect=(0, 0.08, 1, 0.94))
    return _save(fig, out_dir / "F11_failure_breakdown.png", dpi)


def generate_campaign_figures(
    campaign_dir: Path,
    *,
    methods: list[str] | None = None,
    dpi: int = 150,
    allow_mixed: bool = False,
) -> dict:
    """Generate F1-F11 from stored campaign logs and write figures_manifest.json."""
    campaign_dir = Path(campaign_dir)
    analysis_dir = campaign_dir / "analysis"
    if not (analysis_dir / "summary_by_case.json").exists():
        analyse_campaign(campaign_dir, allow_mixed=allow_mixed)

    summary = json.loads((analysis_dir / "summary_by_case.json").read_text("utf-8"))
    rows, dir_map = _load_campaign_rows(campaign_dir)
    evaluated_methods = _ordered_methods(
        {str(r["method"]) for r in rows if r.get("outcome") != "not_implemented"}
    )
    if methods is not None:
        evaluated_methods = [m for m in _ordered_methods(methods) if m in evaluated_methods]

    out_dir = campaign_dir / "figures"
    out_dir.mkdir(parents=True, exist_ok=True)

    generators = {
        "F01": lambda: plot_f01_nominal_histories(rows, dir_map, evaluated_methods, out_dir, dpi),
        "F02": lambda: plot_f02_thrust_and_acceleration(
            rows, dir_map, evaluated_methods, out_dir, dpi
        ),
        "F03": lambda: plot_f03_zem_zev_histories(rows, dir_map, evaluated_methods, out_dir, dpi),
        "F04": lambda: plot_f04_terminal_scatter(rows, evaluated_methods, out_dir, dpi),
        "F05": lambda: plot_f05_fuel_and_constraints(
            rows, dir_map, evaluated_methods, out_dir, dpi
        ),
        "F06": lambda: plot_f06_compute_time(rows, dir_map, evaluated_methods, out_dir, dpi),
        "F07": lambda: plot_f07_pass_rates(summary, rows, evaluated_methods, out_dir, dpi),
        "F08": lambda: plot_f08_sweep_curves(rows, evaluated_methods, out_dir, dpi),
        "F09": lambda: plot_f09_tornado_sensitivity(rows, evaluated_methods, out_dir, dpi),
        "F10": lambda: plot_f10_mc_dispersion_bands(rows, dir_map, evaluated_methods, out_dir, dpi),
        "F11": lambda: plot_f11_failure_breakdown(rows, evaluated_methods, out_dir, dpi),
    }

    generated: dict[str, str] = {}
    skipped: list[str] = []
    for fid, fn in generators.items():
        path = fn()
        if path is not None:
            generated[fid] = str(path.name)
        else:
            skipped.append(fid)

    manifest = {
        "schema": 1,
        "campaign": campaign_dir.name,
        "methods": evaluated_methods,
        "git_commit": _short_commit(rows),
        "generated": generated,
        "skipped": skipped,
    }
    (out_dir / "figures_manifest.json").write_text(
        json.dumps(_finite(manifest), indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    return manifest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate Plan 2 figures F1-F11 from campaign logs."
    )
    parser.add_argument("campaign_dir", type=Path, help="Path to results/campaigns/<NAME>.")
    parser.add_argument("--methods", nargs="+", default=None, help="Optional subset of methods.")
    parser.add_argument("--dpi", type=int, default=150, help="Output PNG DPI (default: 150).")
    parser.add_argument("--allow-mixed", action="store_true", help="Allow mixed git commits.")
    args = parser.parse_args(argv)
    manifest = generate_campaign_figures(
        args.campaign_dir,
        methods=args.methods,
        dpi=args.dpi,
        allow_mixed=args.allow_mixed,
    )
    print(
        f"Generated {len(manifest['generated'])} figures in {args.campaign_dir / 'figures'} "
        f"(skipped: {manifest['skipped']})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
