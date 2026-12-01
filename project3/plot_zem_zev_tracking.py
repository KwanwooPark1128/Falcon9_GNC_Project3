r"""ZEM/ZEV horizontal-tracking diagnostic figure used in the Project 3 report (Section 2.4).

Rebuilds the horizontal reference from the first logged estimate and plots reference tracking,
thrust tilt and the two time-to-go horizons for one full-log episode. From the repository root:

    python -m project3.campaign --cases A_eskf --methods zem_zev --name latex_diagnostics \
        --seeds 0 1 --full-logs --workers 1
    python -m project3.plot_zem_zev_tracking \
        results/campaigns/latex_diagnostics/A_eskf/zem_zev/seed_0 \
        ZEM_ZEV_results/figures/zem_zev_tracking

Writes <output_stem>.pdf and a <output_stem>.json summary of the values quoted in the report.
"""

import json
import sys
from math import atan2, degrees, hypot
from pathlib import Path
from types import SimpleNamespace

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np

from project3.horizontal_reference import HorizontalReference
from project3.problem import load_config, make_problem

PURPLE, GOLD = "#6150a3", "#a44626"


def style():
    mpl.rcParams.update(
        {
            "font.family": "serif",
            "font.serif": ["STIXGeneral", "DejaVu Serif"],
            "mathtext.fontset": "stix",
            "font.size": 8.5,
            "axes.labelsize": 8.5,
            "xtick.labelsize": 7.5,
            "ytick.labelsize": 7.5,
            "legend.fontsize": 7.5,
            "axes.linewidth": 0.6,
            "xtick.major.width": 0.6,
            "ytick.major.width": 0.6,
            "xtick.direction": "in",
            "ytick.direction": "in",
            "xtick.top": True,
            "ytick.right": True,
            "axes.grid": True,
            "grid.color": "#e3e3e3",
            "grid.linewidth": 0.4,
            "legend.frameon": False,
            "pdf.fonttype": 42,
            "savefig.facecolor": "white",
            "lines.linewidth": 1.1,
        }
    )


def tilt(force):
    return degrees(atan2(hypot(force[0], force[1]), force[2]))


def main(episode, stem):
    episode, stem = Path(episode), Path(stem)
    records = json.loads((episode / "guidance.json").read_text(encoding="utf-8"))
    records = [r for r in records if "tracking_horizon_s" in r.get("diagnostics", {})]
    config = load_config()
    problem = make_problem(config)
    terminal = problem.terminal_time_s

    # Rebuild the reference exactly as the law does at its first update.
    first = records[0]
    d0, e0 = first["diagnostics"], first["estimate"]
    mass0 = e0["mass_kg"]
    drag0 = [d0[f"raw_acceleration_{a}_mps2"] - d0[f"raw_force_{a}_n"] / mass0 for a in "enu"]
    estimate0 = SimpleNamespace(
        time_s=e0["time_s"],
        position_enu_m=e0["position_enu_m"],
        velocity_enu_mps=e0["velocity_enu_mps"],
        mass_kg=mass0,
    )
    reference = HorizontalReference(
        estimate0,
        terminal,
        d0["raw_force_u_n"],
        drag0,
        config["initial"]["native_attitude_rpy_deg"],
        problem.target_position_enu_m,
        problem.target_velocity_enu_mps,
    )

    t = np.array([r["time_s"] for r in records])
    est_r = np.array([r["estimate"]["position_enu_m"] for r in records])
    ref = [reference.sample(x) for x in t]
    ref_r = np.array([s[0] for s in ref])
    raw = np.array([[r["diagnostics"][f"raw_force_{a}_n"] for a in "enu"] for r in records])
    lim = np.array([r["limited_force_enu_n"] for r in records])
    tau_c = np.array([r["diagnostics"]["tracking_horizon_s"] for r in records])
    tau = np.array([r["diagnostics"]["tgo_s"] for r in records])
    sat = {
        k: np.array([r["diagnostics"][f"saturated_{k}"] for r in records])
        for k in ("min", "max", "tilt")
    }

    style()
    err = np.hypot(*(ref_r[:, :2] - est_r[:, :2]).T)
    switch = (float(t[np.argmax(tau_c < 18.0)]), float(t[np.argmax(tau_c <= 8.0)]))
    fig, axes = plt.subplots(2, 2, figsize=(6.4, 4.5), sharex=True, constrained_layout=True)

    a = axes[0, 0]
    a.plot(t, ref_r[:, 0], color="k", lw=1.0, label=r"Reference $r_{r,E}$")
    a.plot(t, est_r[:, 0], color=PURPLE, lw=1.0, ls="--", label=r"Estimate $\hat r_E$")
    a.set_ylabel("East position (m)")
    a.legend(loc="upper right", handlelength=2.2)
    ins = a.inset_axes([0.44, 0.36, 0.52, 0.34])
    zoom = t >= 22
    ins.plot(t[zoom], ref_r[zoom, 0], color="k", lw=0.9)
    ins.plot(t[zoom], est_r[zoom, 0], color=PURPLE, lw=0.9, ls="--")
    ins.tick_params(labelsize=6.5)
    ins.grid(False)
    ins.set_title(r"$t\geq22$ s", fontsize=6.5, pad=2)
    for side in ("top", "right"):
        ins.spines[side].set_visible(True)

    a = axes[0, 1]
    a.plot(t, err, color=PURPLE)
    a.set_ylabel(r"Tracking error $\|\delta\mathbf{r}_{EN}\|$ (m)")
    a.set_ylim(bottom=0)

    a = axes[1, 0]
    a.plot(t, [tilt(f) for f in raw], color="k", lw=1.0, label="Requested by guidance")
    a.plot(t, [tilt(f) for f in lim], color=PURPLE, lw=1.0, ls="--", label="After pointing adapter")
    a.axhline(problem.maximum_thrust_tilt_deg - 1.5, color=GOLD, ls=":", lw=0.8)
    a.axhline(problem.maximum_thrust_tilt_deg, color=GOLD, ls="-", lw=0.6)
    a.text(
        32.8,
        problem.maximum_thrust_tilt_deg + 0.5,
        r"limit $30^\circ$",
        color=GOLD,
        fontsize=7,
        ha="right",
        va="bottom",
    )
    a.text(
        32.8,
        problem.maximum_thrust_tilt_deg - 2.0,
        r"command cone $28.5^\circ$",
        color=GOLD,
        fontsize=7,
        ha="right",
        va="top",
    )
    a.set(xlabel="Time (s)", ylabel=r"Thrust tilt from vertical ($^\circ$)", ylim=(0, 36))
    a.legend(loc="lower left")

    a = axes[1, 1]
    a.axvspan(0, switch[0], color="0.93", lw=0)
    a.axvspan(switch[1], t[-1] + 0.1, color="0.93", lw=0)
    a.plot(t, tau, color="k", lw=1.0, label=r"Vertical $\tau$")
    a.plot(t, tau_c, color=PURPLE, lw=1.2, ls="--", label=r"Horizontal $\tau_c$")
    a.text(switch[0] / 2, 19.0, r"$\tau_c=18$ s", ha="center", va="bottom", fontsize=7)
    a.text((switch[1] + t[-1]) / 2, 9.0, r"$\tau_c=8$ s", ha="center", va="bottom", fontsize=7)
    a.set(xlabel="Time (s)", ylabel="Time to go (s)", ylim=(0, 35), xlim=(0, 33.2))
    a.legend(loc="upper right")

    for a, tag in zip(axes.flat, "abcd", strict=True):
        a.text(
            -0.16,
            1.02,
            f"({tag})",
            transform=a.transAxes,
            fontsize=9,
            fontweight="bold",
            va="bottom",
        )

    stem.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(stem.with_suffix(".pdf"))
    summary = {
        "ticks": int(len(t)),
        "max_tracking_error_m": float(err.max()),
        "final_tracking_error_m": float(err[-1]),
        "max_requested_tilt_deg": float(max(tilt(f) for f in raw)),
        "max_pointed_tilt_deg": float(max(tilt(f) for f in lim)),
        "final_pointed_tilt_deg": float(tilt(lim[-1])),
        "saturation_fraction": {k: float(v.mean()) for k, v in sat.items()},
        "tau_c_switch_times_s": list(switch),
    }
    stem.with_suffix(".json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main(*sys.argv[1:3])
