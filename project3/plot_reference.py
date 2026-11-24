"""Plot the saved feasibility check; requires optional Matplotlib dependencies."""

import csv
import json

from .problem import load_config, make_problem
from .verification import ARTIFACTS


def main():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    config = load_config()
    problem = make_problem(config)
    with (ARTIFACTS / "reference_rollout.csv").open(encoding="utf-8") as stream:
        data = np.array([[float(value) for value in row] for row in list(csv.reader(stream))[1:]])
    summary = json.loads((ARTIFACTS / "reference_summary.json").read_text(encoding="utf-8"))
    time, east, up = data[:, 0], data[:, 1], data[:, 3]
    force = np.linalg.norm(data[:, 8:11], axis=1)
    tilt = np.degrees(np.arccos(np.clip(data[:, 10] / force, -1, 1)))
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    figure, axes = plt.subplots(2, 3, figsize=(12, 6.6), constrained_layout=True)
    axes[0, 0].plot(east / 1000, up / 1000)
    axes[0, 0].scatter([0], [0], marker="x", color="black", label="Target")
    axes[0, 0].set(
        xlabel="Ground-track offset [km]", ylabel="Height [km]", title="Nominal model trajectory"
    )
    axes[0, 1].plot(time, data[:, 4], label="Ground track")
    axes[0, 1].plot(time, data[:, 6], label="Up")
    axes[0, 1].set(xlabel="Time [s]", ylabel="Velocity [m/s]", title="Velocity")
    axes[0, 1].legend()
    axes[0, 2].plot(time, force / 1000, color="tab:orange")
    for bound in (problem.thrust_min_n, problem.thrust_max_n):
        axes[0, 2].axhline(bound / 1000, color="black", linestyle="--", linewidth=0.8)
    axes[0, 2].set(xlabel="Time [s]", ylabel="Net thrust [kN]", title="Common force envelope")
    axes[1, 0].plot(time, data[:, 7] / 1000)
    axes[1, 0].axhline(
        problem.model.minimum_mass_kg / 1000, color="black", linestyle="--", linewidth=0.8
    )
    axes[1, 0].set(xlabel="Time [s]", ylabel="Mass [t]", title="Variable mass")
    axes[1, 1].plot(time, tilt)
    axes[1, 1].axhline(
        problem.maximum_thrust_tilt_deg, color="black", linestyle="--", linewidth=0.8
    )
    axes[1, 1].set(xlabel="Time [s]", ylabel="Thrust tilt [deg]", title="Thrust direction")
    result = summary["verification"]
    text = (
        "INDEPENDENT RK4 CHECK\n\n"
        f"Fixed interval: {problem.terminal_time_s:g} s\n"
        f"Position residual: {result['terminal_position_error_m']:.6f} m\n"
        f"Speed residual: {result['terminal_speed_error_mps']:.6f} m/s\n"
        f"Model fuel use: {result['fuel_used_kg']:.1f} kg\n"
        "Steps: 0.01 s and 0.005 s pass\n\n"
        "Flight-informed research model.\n"
        "Not an exact CRS-11 reconstruction.\n"
        "33 s is not a published fuel-optimal time."
    )
    axes[1, 2].axis("off")
    axes[1, 2].text(0, 0.95, text, va="top", fontsize=10, linespacing=1.6)
    for axis in axes.flat[:5]:
        axis.grid(alpha=0.2)
    figure.suptitle(
        "Team B | CRS-11-informed terminal landing | offline feasibility witness", fontsize=14
    )
    figure.savefig(ARTIFACTS / "reference_check.png", dpi=170)
    plt.close(figure)


if __name__ == "__main__":
    main()
