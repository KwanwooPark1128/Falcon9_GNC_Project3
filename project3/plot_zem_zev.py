"""Plot ZEM/ZEV native runs; requires optional Matplotlib dependencies.

python -m project3.plot_zem_zev --nominal results/zem_zev --seeds results/zem_zev_eskf
The seeds directory holds one native output per seed in seed<N>/ subdirectories.
"""

import argparse
import csv
import json
from pathlib import Path

from .problem import load_config, make_problem

RESULTS = Path(__file__).resolve().parents[1] / "ZEM_ZEV_results"
FIGURES = RESULTS / "figures"


def read_run(directory):
    directory = Path(directory)
    with (directory / "trajectory.csv").open(encoding="utf-8") as stream:
        rows = [[float(value) for value in row] for row in list(csv.reader(stream))[1:]]
    guidance = json.loads((directory / "guidance.json").read_text(encoding="utf-8"))
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    return rows, guidance, summary


def plot_nominal(directory, output):
    import matplotlib.pyplot as plt
    import numpy as np

    problem = make_problem(load_config())
    rows, guidance, summary = read_run(directory)
    data = np.array(rows)
    time, east, up = data[:, 0], data[:, 1], data[:, 3]
    actual = np.linalg.norm(data[:, 8:11], axis=1)
    tilt = np.degrees(np.arccos(np.clip(data[:, 10] / np.maximum(actual, 1e-9), -1, 1)))
    tick = np.array([row["time_s"] for row in guidance])
    requested = np.array([row["requested_force_enu_n"] for row in guidance])
    diagnostics = {
        key: np.array([row["diagnostics"][key] for row in guidance])
        for key in (
            "zem_e_m",
            "zem_n_m",
            "zem_u_m",
            "zev_e_mps",
            "zev_n_mps",
            "zev_u_mps",
            "raw_force_norm_n",
            "saturated_min",
            "saturated_max",
            "saturated_tilt",
        )
    }
    figure, axes = plt.subplots(3, 3, figsize=(13, 10), constrained_layout=True)
    axes[0, 0].plot(east, up)
    axes[0, 0].scatter([0], [0], marker="x", color="black")
    axes[0, 0].set(xlabel="East [m]", ylabel="Up [m]", title="Trajectory")
    axes[0, 1].plot(time, data[:, 4], label="East")
    axes[0, 1].plot(time, data[:, 6], label="Up")
    axes[0, 1].set(xlabel="Time [s]", ylabel="Velocity [m/s]", title="Velocity")
    axes[0, 1].legend()
    axes[0, 2].plot(tick, diagnostics["raw_force_norm_n"] / 1000, label="ZEM/ZEV raw", alpha=0.6)
    axes[0, 2].plot(tick, np.linalg.norm(requested, axis=1) / 1000, label="Requested")
    axes[0, 2].plot(time, actual / 1000, label="Actual", linewidth=0.8)
    for bound in (problem.thrust_min_n, problem.thrust_max_n):
        axes[0, 2].axhline(bound / 1000, color="black", linestyle="--", linewidth=0.8)
    axes[0, 2].set(
        xlabel="Time [s]", ylabel="Thrust [kN]", title="Thrust magnitude", ylim=(450, 900)
    )
    axes[0, 2].legend()
    command_tilt = np.degrees(np.arccos(requested[:, 2] / np.linalg.norm(requested, axis=1)))
    axes[1, 0].plot(tick, command_tilt, label="Requested")
    axes[1, 0].plot(time, tilt, label="Actual", linewidth=0.8)
    axes[1, 0].axhline(
        problem.maximum_thrust_tilt_deg, color="black", linestyle="--", linewidth=0.8
    )
    axes[1, 0].set(xlabel="Time [s]", ylabel="Tilt from Up [deg]", title="Thrust direction")
    axes[1, 0].legend()
    axes[1, 1].plot(time, data[:, 7] / 1000)
    axes[1, 1].axhline(problem.model.minimum_mass_kg / 1000, color="black", linestyle="--")
    axes[1, 1].set(xlabel="Time [s]", ylabel="Mass [t]", title="Mass")
    names = ("saturated_min", "saturated_max", "saturated_tilt")
    for row, key in enumerate(names):
        active = tick[diagnostics[key] > 0]
        axes[1, 2].scatter(active, [row] * len(active), marker="|", s=200)
    axes[1, 2].set(
        xlabel="Time [s]",
        xlim=(0, problem.terminal_time_s),
        ylim=(-0.5, 2.5),
        yticks=range(3),
        yticklabels=["thrust min", "thrust max", "tilt cone"],
        title="Saturated guidance ticks",
    )
    for axis, prefix, unit, title in (
        (axes[2, 0], "zem", "m", "ZEM"),
        (axes[2, 1], "zev", "m/s", "ZEV"),
    ):
        for name in ("e", "n", "u"):
            axis.plot(
                tick, diagnostics[f"{prefix}_{name}_{unit.replace('/', 'p')}"], label=name.upper()
            )
        axis.set(
            xlabel="Time [s]", ylabel=f"{title} [{unit}]", title=f"{title} history", yscale="symlog"
        )
        axis.legend()
    text = (
        f"NATIVE RUN: {summary['navigation'].split('.')[-2]}\n\n"
        f"Official pass: {summary['passed']}\n"
        f"Position error: {summary['terminal_position_error_m']:.3f} m\n"
        f"Speed error: {summary['terminal_speed_error_mps']:.3f} m/s\n"
        f"Max actual tilt: {summary['maximum_thrust_tilt_deg']:.2f} deg\n"
        f"Fuel used: {summary['fuel_used_kg']:.0f} kg\n"
        f"Mean compute: {summary['guidance_compute_mean_s'] * 1000:.2f} ms\n\n"
        "ZEM/ZEV and saturation are the law's\ninternal values (guidance.json)."
    )
    axes[2, 2].axis("off")
    axes[2, 2].text(0, 0.95, text, va="top", linespacing=1.6)
    for axis in axes.flat[:8]:
        axis.grid(alpha=0.2)
    navigation = summary["navigation"].split(".")[-2]
    figure.suptitle(
        f"Team B | ZEM/ZEV guidance | native run, {navigation}, seed {summary['seed']}",
        fontsize=14,
    )
    figure.savefig(output, dpi=150)
    plt.close(figure)


def plot_seeds(directory, output):
    import matplotlib.pyplot as plt
    import numpy as np

    runs = sorted(Path(directory).glob("seed*"), key=lambda path: int(path.name[4:]))
    summaries = [read_run(path)[2] for path in runs]
    seeds = [int(path.name[4:]) for path in runs]
    final = np.array([s["terminal_state_enu_si"] for s in summaries])
    passed = np.array([s["passed"] for s in summaries])
    tolerances = {s.get("contact_time_tolerance_s", 0.01) for s in summaries}
    if len(tolerances) != 1:
        raise ValueError("Cannot combine runs with different contact-time windows")
    tolerance = tolerances.pop()
    figure, axes = plt.subplots(2, 2, figsize=(11, 9), constrained_layout=True)
    circle = np.linspace(0, 2 * np.pi, 200)
    for axis, columns, unit in ((axes[0, 0], (0, 1), "m"), (axes[0, 1], (3, 4), "m/s")):
        radius = 2.0 if unit == "m" else 1.0
        axis.plot(radius * np.cos(circle), radius * np.sin(circle), color="black", linestyle="--")
        for ok, colour, label in ((True, "tab:green", "pass"), (False, "tab:red", "fail")):
            mask = passed == ok
            axis.scatter(
                final[mask, columns[0]], final[mask, columns[1]], color=colour, label=label
            )
        axis.set(xlabel=f"East [{unit}]", ylabel=f"North [{unit}]", aspect="equal")
        axis.legend()
    axes[0, 0].set_title("Terminal position (2 m circle)")
    axes[0, 1].set_title("Terminal horizontal velocity (1 m/s contact limit)")
    contact = [(s["first_contact_time_s"] or s["terminal_time_s"]) - 33 for s in summaries]
    axes[1, 0].bar(seeds, contact, color=["tab:green" if p else "tab:red" for p in passed])
    for bound in (-tolerance, tolerance):
        axes[1, 0].axhline(bound, color="black", linestyle="--", linewidth=0.8)
    axes[1, 0].set(
        xlabel="Seed",
        ylabel="Contact time - 33 [s]",
        title=f"Contact epoch (tolerance ±{tolerance:g} s)",
    )
    failures = {}
    for s in summaries:
        for key, ok in s["checks"].items():
            failures[key] = failures.get(key, 0) + (not ok)
    failures = {key: count for key, count in failures.items() if count}
    axes[1, 1].barh(list(failures), list(failures.values()), color="tab:red")
    axes[1, 1].set(
        xlabel="Runs failing the check", title=f"Failed checks ({passed.sum()}/{len(runs)} pass)"
    )
    for axis in axes.flat:
        axis.grid(alpha=0.2)
    figure.suptitle("Team B | ZEM/ZEV guidance | synthetic_eskf seeds", fontsize=14)
    figure.savefig(output, dpi=150)
    plt.close(figure)


def main():
    import matplotlib

    matplotlib.use("Agg")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nominal", type=Path, required=True)
    parser.add_argument("--nominal-eskf", type=Path)
    parser.add_argument("--seeds", type=Path)
    args = parser.parse_args()
    FIGURES.mkdir(parents=True, exist_ok=True)
    plot_nominal(args.nominal, FIGURES / "zem_zev_nominal_identity.png")
    summary = read_run(args.nominal)[2]
    (RESULTS / "nominal_identity_summary.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    if args.nominal_eskf:
        plot_nominal(args.nominal_eskf, FIGURES / "zem_zev_nominal_eskf.png")
    if args.seeds:
        plot_seeds(args.seeds, FIGURES / "zem_zev_eskf_seeds.png")
        write_seed_table(args.seeds, RESULTS / "eskf_seeds.csv")


def write_seed_table(directory, output):
    runs = sorted(Path(directory).glob("seed*"), key=lambda path: int(path.name[4:]))
    with output.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "seed",
                "official_pass",
                "position_error_m",
                "speed_error_mps",
                "max_actual_tilt_deg",
                "contact_minus_33_s",
                "fuel_used_kg",
                "failed_checks",
            ]
        )
        for path in runs:
            s = read_run(path)[2]
            contact = s["first_contact_time_s"]
            writer.writerow(
                [
                    path.name[4:],
                    s["passed"],
                    f"{s['terminal_position_error_m']:.3f}",
                    f"{s['terminal_speed_error_mps']:.3f}",
                    f"{s['maximum_thrust_tilt_deg']:.2f}",
                    "" if contact is None else f"{contact - 33:.3f}",
                    f"{s['fuel_used_kg']:.0f}",
                    " ".join(key for key, ok in s["checks"].items() if not ok),
                ]
            )


if __name__ == "__main__":
    main()
