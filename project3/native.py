"""Run both development entry points through one configured Team 4 pipeline.

python -m project3.native --method reference --navigation identity
python -m project3.native --method optimization --check-config
"""

import argparse
import csv
import json
from math import degrees
from pathlib import Path

from .problem import DEFAULT_CONFIG, data_digest, load_config
from .team4_config import common_overrides

ROOT = Path(__file__).resolve().parents[1]


def compose_native_config(
    method="reference", navigation=None, seed=0, config_path=DEFAULT_CONFIG, time_policy="fixed"
):
    from hydra import compose, initialize_config_dir
    from omegaconf import OmegaConf

    from .time_selection import resolve_case

    if time_policy == "optimized" and method != "optimization":
        raise ValueError("Optimized-time policy is supported only by optimization guidance")
    config_path = resolve_case(config_path, time_policy)
    common = load_config(config_path)
    navigation = navigation or common["comparison"]["navigation_model"]
    if method not in {"reference", "zem_zev", "optimization"}:
        raise ValueError("Unknown Project 3 guidance method")
    if navigation not in {"identity", "synthetic_eskf"}:
        raise ValueError("Select identity diagnosis or synthetic_eskf navigation")
    with initialize_config_dir(version_base=None, config_dir=str(ROOT / "configs")):
        cfg = compose(
            config_name="config",
            overrides=[
                f"gnc/guidance=project3_{method}",
                f"gnc/navigation={navigation}",
            ],
        )
    for path, value in common_overrides(common).items():
        OmegaConf.update(cfg, path, value, merge=False, force_add=True)
    cfg.gnc.guidance.project3_config = str(config_path)
    if method != "reference" and time_policy == "fixed":
        from .landing_guard import load_settings

        cfg.scenario.horizon.t_max = (
            common["time"]["duration_s"] + load_settings()["observation_horizon_s"]
        )
    cfg.seed = int(seed)
    return cfg


def run_native(
    method="reference", navigation=None, seed=0, config_path=DEFAULT_CONFIG, time_policy="fixed"
):
    from sim.run import run_configured

    from .time_selection import resolve_case

    if time_policy == "optimized" and method != "optimization":
        raise ValueError("Optimized-time policy is supported only by optimization guidance")
    config_path = resolve_case(config_path, time_policy)
    config = load_config(config_path)
    cfg = compose_native_config(method, navigation, seed, config_path, time_policy)
    bundle, result = run_configured(cfg)
    score, rows, records = score_native_result(config, cfg, bundle, result, method, seed)
    return cfg, score, rows, records, result


def score_native_result(config, cfg, bundle, result, method, seed):
    """One scoring path for standalone runs and truth/sensor/filter campaigns."""
    from core.frames import dcm_from_quat

    from .evaluation import evaluate_episode
    from .frames import ned_to_enu

    rows = []
    for i, time in enumerate(result.t):
        actual_ned = dcm_from_quat(result.q_bn[i]) @ result.aux["per_tick"][i]["T_body"]
        rows.append(
            (
                float(time),
                *ned_to_enu(result.r_ned[i]),
                *ned_to_enu(result.v_ned[i]),
                float(result.m[i]),
                *ned_to_enu(actual_ned),
            )
        )
    records = result.aux["guidance_records"]
    planned_time = config["time"]["duration_s"]
    if config["time"].get("policy") == "optimized":
        planned_time = next(
            (
                row["diagnostics"]["planned_terminal_time_s"]
                for row in reversed(records)
                if "planned_terminal_time_s" in row["diagnostics"]
            ),
            planned_time,
        )
    cutoff_time = next(
        (row["scheduled_cutoff_s"] for row in records if row.get("scheduled_cutoff_s") is not None),
        None,
    )
    scoring_config = {
        **config,
        "time": {**config["time"], "commanded_cutoff_time_s": cutoff_time},
    }
    score = evaluate_episode(
        scoring_config,
        rows,
        records,
        native_contact={
            "classification": result.landing_class,
            "legacy_success": bool(result.success),
            "termination_reason": int(result.termination_reason),
            "position_error_m": float(result.landing_position_error),
            "speed_mps": float(result.landing_speed),
            "sink_mps": float(result.landing_speed_vertical),
            "horizontal_speed_mps": float(result.landing_speed_horizontal),
            "tilt_deg": degrees(float(result.landing_tilt)),
            "rate_radps": float(result.landing_rate),
        },
    )
    score.update(
        method=method,
        navigation=str(cfg.gnc.navigation.law._target_),
        seed=int(seed),
        config_sha256=data_digest(config),
        native_aero=bundle.meta["aero_model"],
        native_actuator=bundle.meta["actuator_model"],
        time_policy=config["time"].get("policy", "fixed"),
        planned_terminal_time_s=planned_time,
        initial_planned_terminal_time_s=config["time"]["duration_s"],
        commanded_cutoff_time_s=cutoff_time,
        reference_terminal_time_s=config["time"].get(
            "reference_duration_s", config["time"]["duration_s"]
        ),
    )
    if method != "reference" and config["time"].get("policy") != "optimized":
        from .landing_guard import load_settings

        score["landing_guard_settings_sha256"] = data_digest(load_settings())
    if config["time"].get("policy") == "optimized":
        score["time_selection"] = config["time"]["selection"]
    if result.navigation is not None:
        history = result.navigation
        score["final_navigation_error"] = {
            "time_s": float(history.estimate.t[-1]),
            "position_enu_m": list(
                ned_to_enu(history.estimate.r_ned[-1] - history.truth.r_ned[-1])
            ),
            "velocity_enu_mps": list(
                ned_to_enu(history.estimate.v_ned[-1] - history.truth.v_ned[-1])
            ),
        }
    if method == "optimization" and records:
        score["guidance_preparation_time_s"] = records[0]["diagnostics"]["preparation_time_s"]
        score["optimization_settings_sha256"] = records[0]["diagnostics"]["settings_sha256"]
        score["optimization_solves"] = max(
            row["diagnostics"].get("solve_count", 0) for row in records
        )
    return score, rows, records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--method", choices=["reference", "zem_zev", "optimization"], default="reference"
    )
    parser.add_argument("--navigation", choices=["identity", "synthetic_eskf"])
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--time-policy", choices=["fixed", "optimized"], default="fixed")
    parser.add_argument("--output", type=Path, default=ROOT / "results" / "project3")
    parser.add_argument("--check-config", action="store_true")
    parser.add_argument(
        "--replay", action="store_true", help="Export the existing 3D viewer replay"
    )
    args = parser.parse_args()
    from omegaconf import OmegaConf

    if args.check_config:
        cfg = compose_native_config(
            args.method, args.navigation, args.seed, args.config, args.time_policy
        )
        print(OmegaConf.to_yaml(cfg, resolve=True))
        return
    cfg, score, rows, records, result = run_native(
        args.method,
        args.navigation,
        args.seed,
        args.config,
        args.time_policy,
    )
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    effective_problem = load_config(cfg.gnc.guidance.project3_config)
    (output / "problem.json").write_text(json.dumps(effective_problem, indent=2), encoding="utf-8")
    (output / "resolved_config.yaml").write_text(
        OmegaConf.to_yaml(cfg, resolve=True), encoding="utf-8"
    )
    (output / "summary.json").write_text(
        json.dumps(score, indent=2, allow_nan=False), encoding="utf-8"
    )
    (output / "guidance.json").write_text(
        json.dumps(records, indent=2, allow_nan=False), encoding="utf-8"
    )
    with (output / "trajectory.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "time_s",
                "east_m",
                "north_m",
                "up_m",
                "ve_mps",
                "vn_mps",
                "vu_mps",
                "mass_kg",
                "actual_force_e_n",
                "actual_force_n_n",
                "actual_force_u_n",
            ]
        )
        writer.writerows(rows)
    if result.navigation is not None:
        from sim.telemetry import write_telemetry

        write_telemetry(result, output)
    if args.replay:
        from .replay import export_replay

        export_replay(cfg, result, score, output / "replay.json")
    print(json.dumps(score, indent=2, allow_nan=False))
    if not score["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
