"""Navigation accuracy and 6-state ESKF consistency check across seeds.

Usage:
    python -m project3.nav_check --seeds 20 --output results/nav_check
    python -m project3.nav_check --case C_bias_random --seeds 20 --output results/nav_check_bias
    python -m project3.nav_check --seeds 20 --ins-comparison --output results/nav_check
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .cases import expand, load_cases
from .episode import _finite, _git, _series, run_episode

AXES = ("e", "n", "u")


def _summary_stats(values) -> dict[str, float]:
    import numpy as np

    arr = np.asarray(values, dtype=float)
    return {
        "median": float(np.median(arr)),
        "p5": float(np.percentile(arr, 5)),
        "p95": float(np.percentile(arr, 95)),
        "max": float(np.max(arr)),
        "min": float(np.min(arr)),
    }


def evaluate_nav_runs(
    runs: list[tuple[int, dict]],
    *,
    case_id: str = "A_eskf",
    method: str = "reference",
    git_commit: str | None = None,
) -> tuple[dict, dict]:
    """Compute per-seed and aggregate accuracy, 3-sigma coverage, attitude error, and NEES.

    Returns (report_dict, plot_data_dict).
    """
    import numpy as np
    from scipy.stats import chi2

    if not runs:
        raise ValueError("At least one completed navigation run is required")

    n_seeds = len(runs)
    chi2_single = [float(x) for x in chi2.ppf([0.025, 0.975], 6)]
    chi2_mean = [float(x) for x in (chi2.ppf([0.025, 0.975], 6 * n_seeds) / n_seeds)]

    per_seed: list[dict] = []
    min_epochs = min(len(series["nav_t"]) for _, series in runs)

    pos_err_common = []
    vel_err_common = []
    pos_std_common = []
    vel_std_common = []
    att_err_common = []
    nees_common = []
    t_common = np.asarray(runs[0][1]["nav_t"][:min_epochs], dtype=float)
    has_attitude = all("nav_att_err_deg" in data for _, data in runs)

    for seed, data in runs:
        t = np.asarray(data["nav_t"], dtype=float)
        err_r = np.asarray(data["nav_est_r"], dtype=float) - np.asarray(data["nav_truth_r"], float)
        err_v = np.asarray(data["nav_est_v"], dtype=float) - np.asarray(data["nav_truth_v"], float)
        cov_diag = np.asarray(data["cov_diag"], dtype=float)
        std_r = np.sqrt(np.maximum(cov_diag[:, :3], 0.0))
        std_v = np.sqrt(np.maximum(cov_diag[:, 3:6], 0.0))
        nees = np.asarray(data["nees"], dtype=float)

        norm_r = np.linalg.norm(err_r, axis=1)
        norm_v = np.linalg.norm(err_v, axis=1)

        pos_axes = {}
        vel_axes = {}
        for i, axis in enumerate(AXES):
            er = err_r[:, i]
            ev = err_v[:, i]
            pos_axes[axis] = {
                "rmse_m": float(np.sqrt(np.mean(er**2))),
                "max_abs_m": float(np.max(np.abs(er))),
                "end_m": float(er[-1]),
                "coverage_3sigma": float(np.mean(np.abs(er) <= 3.0 * std_r[:, i])),
            }
            vel_axes[axis] = {
                "rmse_mps": float(np.sqrt(np.mean(ev**2))),
                "max_abs_mps": float(np.max(np.abs(ev))),
                "end_mps": float(ev[-1]),
                "coverage_3sigma": float(np.mean(np.abs(ev) <= 3.0 * std_v[:, i])),
            }

        seed_entry = {
            "seed": int(seed),
            "n_epochs": int(len(t)),
            "end_time_s": float(t[-1]),
            "position_norm": {
                "rmse_m": float(np.sqrt(np.mean(norm_r**2))),
                "max_m": float(np.max(norm_r)),
                "end_m": float(norm_r[-1]),
            },
            "velocity_norm": {
                "rmse_mps": float(np.sqrt(np.mean(norm_v**2))),
                "max_mps": float(np.max(norm_v)),
                "end_mps": float(norm_v[-1]),
            },
            "position_axes": pos_axes,
            "velocity_axes": vel_axes,
            "nees": {
                "mean": float(np.mean(nees)),
                "median": float(np.median(nees)),
                "max": float(np.max(nees)),
                "coverage_95": float(
                    np.mean((nees >= chi2_single[0]) & (nees <= chi2_single[1]))
                ),
            },
        }
        if has_attitude:
            att = np.asarray(data["nav_att_err_deg"], dtype=float)
            seed_entry["attitude_deg"] = {
                "rmse_deg": float(np.sqrt(np.mean(att**2))),
                "max_deg": float(np.max(att)),
                "end_deg": float(att[-1]),
            }
            att_err_common.append(att[:min_epochs])

        per_seed.append(seed_entry)
        pos_err_common.append(err_r[:min_epochs])
        vel_err_common.append(err_v[:min_epochs])
        pos_std_common.append(std_r[:min_epochs])
        vel_std_common.append(std_v[:min_epochs])
        nees_common.append(nees[:min_epochs])

    pos_err_arr = np.stack(pos_err_common, axis=0)  # (N, M, 3)
    vel_err_arr = np.stack(vel_err_common, axis=0)
    pos_std_arr = np.stack(pos_std_common, axis=0)
    vel_std_arr = np.stack(vel_std_common, axis=0)
    nees_arr = np.stack(nees_common, axis=0)  # (N, M)
    att_err_arr = np.stack(att_err_common, axis=0) if has_attitude else None
    mean_nees = np.mean(nees_arr, axis=0)

    in_bounds = (mean_nees >= chi2_mean[0]) & (mean_nees <= chi2_mean[1])
    below_bounds = mean_nees < chi2_mean[0]
    above_bounds = mean_nees > chi2_mean[1]

    aggregate = {
        "position_norm_rmse_m": _summary_stats([s["position_norm"]["rmse_m"] for s in per_seed]),
        "position_norm_end_m": _summary_stats([s["position_norm"]["end_m"] for s in per_seed]),
        "velocity_norm_rmse_mps": _summary_stats(
            [s["velocity_norm"]["rmse_mps"] for s in per_seed]
        ),
        "velocity_norm_end_mps": _summary_stats([s["velocity_norm"]["end_mps"] for s in per_seed]),
        "position_axes": {
            axis: {
                "rmse_m": _summary_stats([s["position_axes"][axis]["rmse_m"] for s in per_seed]),
                "end_abs_m": _summary_stats(
                    [abs(s["position_axes"][axis]["end_m"]) for s in per_seed]
                ),
                "coverage_3sigma": _summary_stats(
                    [s["position_axes"][axis]["coverage_3sigma"] for s in per_seed]
                ),
            }
            for axis in AXES
        },
        "velocity_axes": {
            axis: {
                "rmse_mps": _summary_stats(
                    [s["velocity_axes"][axis]["rmse_mps"] for s in per_seed]
                ),
                "end_abs_mps": _summary_stats(
                    [abs(s["velocity_axes"][axis]["end_mps"]) for s in per_seed]
                ),
                "coverage_3sigma": _summary_stats(
                    [s["velocity_axes"][axis]["coverage_3sigma"] for s in per_seed]
                ),
            }
            for axis in AXES
        },
        "per_seed_nees_coverage_95": _summary_stats([s["nees"]["coverage_95"] for s in per_seed]),
        "mean_nees_across_seeds": {
            "common_epochs": int(min_epochs),
            "common_end_time_s": float(t_common[-1]),
            "bounds_95": chi2_mean,
            "overall_mean": float(np.mean(mean_nees)),
            "in_bounds_fraction": float(np.mean(in_bounds)),
            "below_bounds_fraction": float(np.mean(below_bounds)),
            "above_bounds_fraction": float(np.mean(above_bounds)),
        },
    }
    if has_attitude:
        aggregate["attitude_rmse_deg"] = _summary_stats(
            [s["attitude_deg"]["rmse_deg"] for s in per_seed]
        )
        aggregate["attitude_end_deg"] = _summary_stats(
            [s["attitude_deg"]["end_deg"] for s in per_seed]
        )

    report = {
        "schema": 1,
        "case_id": case_id,
        "method": method,
        "git_commit": git_commit,
        "n_seeds": n_seeds,
        "seeds": [int(seed) for seed, _ in runs],
        "chi2_6_bounds_95": chi2_single,
        "chi2_mean_bounds_95": chi2_mean,
        "aggregate": aggregate,
        "per_seed": per_seed,
    }
    plot_data = {
        "t": t_common,
        "pos_err": pos_err_arr,
        "vel_err": vel_err_arr,
        "pos_std": pos_std_arr,
        "vel_std": vel_std_arr,
        "att_err": att_err_arr,
        "nees": nees_arr,
        "mean_nees": mean_nees,
        "chi2_mean": chi2_mean,
        "chi2_single": chi2_single,
    }
    return report, plot_data


def write_nav_figures(report: dict, plot_data: dict, output_dir: Path) -> list[Path]:
    """Generate ENU estimation error, 6-state NEES, and attitude error figures."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    t = plot_data["t"]
    n_seeds = report["n_seeds"]
    commit = (report.get("git_commit") or "unknown")[:8]
    subtitle = (
        f"case={report['case_id']} | method={report['method']} | "
        f"N={n_seeds} seeds | commit={commit}"
    )

    # Figure 1: ENU position and velocity estimation errors with +/-3sigma bounds
    fig, axes = plt.subplots(2, 3, figsize=(13, 7), sharex=True)
    axis_labels = ("East", "North", "Up")
    for col, (label, key) in enumerate(zip(axis_labels, AXES, strict=True)):
        ax_p = axes[0, col]
        err_p = plot_data["pos_err"][:, :, col]
        sig3_p = 3.0 * np.median(plot_data["pos_std"][:, :, col], axis=0)
        for i in range(n_seeds):
            ax_p.plot(t, err_p[i], color="#1f77b4", alpha=0.22, linewidth=0.8)
        ax_p.plot(t, np.median(err_p, axis=0), color="#1f77b4", linewidth=1.6, label="Median")
        ax_p.plot(t, sig3_p, color="#d62728", linestyle="--", linewidth=1.2, label="±3σ (median)")
        ax_p.plot(t, -sig3_p, color="#d62728", linestyle="--", linewidth=1.2)
        cov = report["aggregate"]["position_axes"][key]["coverage_3sigma"]["median"]
        ax_p.set_title(f"{label} position error (3σ cov={cov:.3f})")
        ax_p.set_ylabel("Error [m]" if col == 0 else "")
        ax_p.grid(True, alpha=0.3)
        if col == 0:
            ax_p.legend(loc="upper right", fontsize=8)

        ax_v = axes[1, col]
        err_v = plot_data["vel_err"][:, :, col]
        sig3_v = 3.0 * np.median(plot_data["vel_std"][:, :, col], axis=0)
        for i in range(n_seeds):
            ax_v.plot(t, err_v[i], color="#2ca02c", alpha=0.22, linewidth=0.8)
        ax_v.plot(t, np.median(err_v, axis=0), color="#2ca02c", linewidth=1.6, label="Median")
        ax_v.plot(t, sig3_v, color="#d62728", linestyle="--", linewidth=1.2, label="±3σ (median)")
        ax_v.plot(t, -sig3_v, color="#d62728", linestyle="--", linewidth=1.2)
        cov_v = report["aggregate"]["velocity_axes"][key]["coverage_3sigma"]["median"]
        ax_v.set_title(f"{label} velocity error (3σ cov={cov_v:.3f})")
        ax_v.set_xlabel("Time [s]")
        ax_v.set_ylabel("Error [m/s]" if col == 0 else "")
        ax_v.grid(True, alpha=0.3)
        if col == 0:
            ax_v.legend(loc="upper right", fontsize=8)

    fig.suptitle(f"ESKF ENU Estimation Errors & 3σ Consistency\n{subtitle}", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    err_fig = output_dir / "nav_errors.png"
    fig.savefig(err_fig, dpi=150)
    plt.close(fig)

    # Figure 2: 6-state NEES consistency
    fig2, ax = plt.subplots(figsize=(9, 4.5))
    lo, hi = plot_data["chi2_mean"]
    for i in range(n_seeds):
        ax.plot(t, plot_data["nees"][i], color="#7f7f7f", alpha=0.18, linewidth=0.7)
    ax.plot(
        t, plot_data["mean_nees"], color="#1f77b4", linewidth=1.6, label="Mean NEES across seeds"
    )
    ax.axhline(6.0, color="#2ca02c", linestyle=":", linewidth=1.2, label="Expected E[NEES] = 6")
    ax.axhspan(lo, hi, color="#ff7f0e", alpha=0.15, label=f"95% χ²(6N)/N [{lo:.2f}, {hi:.2f}]")
    ax.axhline(lo, color="#ff7f0e", linestyle="--", linewidth=1.0)
    ax.axhline(hi, color="#ff7f0e", linestyle="--", linewidth=1.0)
    in_frac = report["aggregate"]["mean_nees_across_seeds"]["in_bounds_fraction"]
    ax.set_title(
        f"6-State ESKF NEES Consistency (in-bounds={in_frac:.3f})\n{subtitle}",
        fontsize=10,
    )
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("NEES [-]")
    ax.set_ylim(0.0, min(float(np.percentile(plot_data["mean_nees"], 99) * 2.2 + 5.0), 40.0))
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8)
    fig2.tight_layout()
    nees_fig = output_dir / "nav_nees.png"
    fig2.savefig(nees_fig, dpi=150)
    plt.close(fig2)

    written = [err_fig, nees_fig]

    # Figure 3: Attitude estimation error (when logged)
    if plot_data.get("att_err") is not None:
        fig3, ax3 = plt.subplots(figsize=(9, 4.0))
        att = plot_data["att_err"]
        for i in range(n_seeds):
            ax3.plot(t, att[i], color="#9467bd", alpha=0.22, linewidth=0.8)
        ax3.plot(t, np.median(att, axis=0), color="#9467bd", linewidth=1.6, label="Median")
        ax3.plot(
            t,
            np.percentile(att, 95, axis=0),
            color="#d62728",
            linestyle="--",
            linewidth=1.2,
            label="95th percentile",
        )
        med_rmse = report["aggregate"]["attitude_rmse_deg"]["median"]
        ax3.set_title(
            f"ESKF Attitude Estimation Error (median RMSE={med_rmse:.3f} deg)\n{subtitle}",
            fontsize=10,
        )
        ax3.set_xlabel("Time [s]")
        ax3.set_ylabel("Rotation error [deg]")
        ax3.grid(True, alpha=0.3)
        ax3.legend(loc="upper right", fontsize=8)
        fig3.tight_layout()
        att_fig = output_dir / "nav_attitude.png"
        fig3.savefig(att_fig, dpi=150)
        plt.close(fig3)
        written.append(att_fig)

    return written


def run_nav_check(
    n_seeds: int = 20,
    output_dir: Path = Path("results/nav_check"),
    *,
    case_id: str = "A_eskf",
    ins_comparison: bool = False,
    t_max: float | None = None,
) -> dict:
    """Run an ESKF case with reference for seeds 0..n_seeds-1 and write report + figures."""
    cases = load_cases()
    if case_id not in cases:
        raise ValueError(f"Unknown case_id: {case_id}")
    case = cases[case_id]
    if case["navigation"] != "synthetic_eskf":
        raise ValueError(f"nav_check requires synthetic_eskf navigation, got {case['navigation']}")

    runs: list[tuple[int, dict]] = []
    seed0_output = None
    for seed in range(n_seeds):
        spec = expand(case, "reference", seed)
        out = run_episode(spec, t_max=t_max)
        if out.outcome != "completed":
            raise RuntimeError(
                f"{case_id} seed {seed} did not complete: {out.outcome} ({out.error})"
            )
        if seed == 0:
            seed0_output = out
        runs.append((seed, _series(out)))

    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    report, plot_data = evaluate_nav_runs(
        runs,
        case_id=case_id,
        method="reference",
        git_commit=_git("rev-parse", "HEAD"),
    )

    if ins_comparison and seed0_output is not None:
        from omegaconf import OmegaConf

        from gnc.build import build_nav
        from validation.navigation import write_navigation_comparison

        nav_dt = float(seed0_output.configs["nominal"].scenario.horizon.nav_dt)
        sensor = build_nav(seed0_output.configs["sensor"], None, nav_dt)
        sensor_cfg = OmegaConf.to_container(
            seed0_output.configs["sensor"].gnc.navigation, resolve=True
        )
        comp = write_navigation_comparison(
            seed0_output.result.navigation,
            sensor,
            0,
            output_dir / "ins_vs_eskf",
            scenario=case_id,
            sensor_configuration=sensor_cfg,
        )
        report["ins_vs_eskf_offline"] = {
            "note": (
                "Offline sensor replay on seed 0 truth trajectory; "
                "noise realization is independent of closed-loop runs."
            ),
            "metrics": comp["metrics"],
            "plots": comp["plots"],
        }

    (output_dir / "nav_report.json").write_text(
        json.dumps(_finite(report), indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    write_nav_figures(report, plot_data, output_dir)
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run ESKF navigation accuracy & consistency check."
    )
    parser.add_argument("--case", type=str, default="A_eskf", help="ESKF case ID (default A_eskf).")
    parser.add_argument("--seeds", type=int, default=20, help="Number of seeds (0..N-1).")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("results/nav_check"),
        help="Output directory for nav_report.json and figures.",
    )
    parser.add_argument(
        "--ins-comparison",
        action="store_true",
        help="Also generate offline INS-only vs. ESKF comparison for seed 0.",
    )
    args = parser.parse_args(argv)
    if args.seeds < 1:
        parser.error("--seeds must be >= 1")
    report = run_nav_check(
        args.seeds,
        args.output,
        case_id=args.case,
        ins_comparison=args.ins_comparison,
    )
    agg = report["aggregate"]
    att_line = ""
    if "attitude_rmse_deg" in agg:
        att_line = (
            f"  Att RMSE median: {agg['attitude_rmse_deg']['median']:.3f} deg | "
            f"Att end median: {agg['attitude_end_deg']['median']:.3f} deg "
            f"(max {agg['attitude_end_deg']['max']:.3f} deg)\n"
        )
    print(
        f"Navigation check ({args.case}, {args.seeds} seeds) written to {args.output}\n"
        f"  Pos RMSE median: {agg['position_norm_rmse_m']['median']:.3f} m | "
        f"Pos end median: {agg['position_norm_end_m']['median']:.3f} m "
        f"(max {agg['position_norm_end_m']['max']:.3f} m)\n"
        f"  Vel RMSE median: {agg['velocity_norm_rmse_mps']['median']:.3f} m/s | "
        f"Vel end median: {agg['velocity_norm_end_mps']['median']:.3f} m/s "
        f"(max {agg['velocity_norm_end_mps']['max']:.3f} m/s)\n"
        f"{att_line}"
        f"  Mean NEES in 95% chi2(6N)/N bounds: "
        f"{agg['mean_nees_across_seeds']['in_bounds_fraction']:.3f} "
        f"(overall mean {agg['mean_nees_across_seeds']['overall_mean']:.2f})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
