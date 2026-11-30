"""Campaign runner for paired, resumable Project 3 verification runs.

Usage:
    python -m project3.campaign --list
    python -m project3.campaign --name NAME [--cases ID ...] [--groups A B ...]
        [--smoke] [--all] [--methods M ...] [--seeds FIRST END]
        [--workers N] [--final] [--full-logs]
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import random
import subprocess
import sys
import tempfile
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

from .cases import SCENARIOS, expand, load_cases
from .cases import seeds as case_seeds
from .episode import (
    METHODS,
    ROOT,
    EpisodeSpec,
    _finite,
    _git,
    guidance_settings_hashes,
    implementation_digest,
)
from .problem import data_digest, load_config

DEFAULT_OUTPUT_ROOT = ROOT / "results" / "campaigns"
SMOKE_SPEC: tuple[tuple[str, tuple[int, ...]], ...] = (
    ("A_identity", (0,)),
    ("A_eskf", (0, 1)),
    ("B_pos_E_p2", (0,)),
    ("C_out_late", (0,)),
    ("D_cd_p0_55", (0,)),
    ("E_mc", (0,)),
)


def physical_cpu_count() -> int:
    """Return the number of physical CPU cores (at least 1)."""
    # Linux: parse physical id + core id from /proc/cpuinfo
    cpuinfo = Path("/proc/cpuinfo")
    if cpuinfo.exists():
        try:
            cores = set()
            phys_id = None
            core_id = None
            for line in cpuinfo.read_text(encoding="utf-8", errors="ignore").splitlines():
                if not line.strip():
                    if phys_id is not None and core_id is not None:
                        cores.add((phys_id, core_id))
                    phys_id = None
                    core_id = None
                    continue
                if ":" in line:
                    key, val = (p.strip() for p in line.split(":", 1))
                    if key == "physical id":
                        phys_id = val
                    elif key == "core id":
                        core_id = val
            if phys_id is not None and core_id is not None:
                cores.add((phys_id, core_id))
            if cores:
                return len(cores)
        except OSError:
            pass
    # Fallback: logical CPUs (conservative half when hyperthreading is likely)
    logical = os.cpu_count() or 1
    return max(1, logical // 2) if logical > 1 else 1


def default_methods(scenarios_path: Path = SCENARIOS) -> list[str]:
    data = json.loads(Path(scenarios_path).read_text(encoding="utf-8"))
    return list(data.get("methods", ["zem_zev", "optimization"]))


def current_hashes() -> dict[str, str | None]:
    return {
        "git_commit": _git("rev-parse", "HEAD"),
        "config_sha256": data_digest(load_config()),
        "implementation_sha256": implementation_digest(),
        **guidance_settings_hashes(),
    }


def _spec_as_json_dict(spec: EpisodeSpec) -> dict:
    """Round-trip through JSON so tuples become lists for manifest comparison."""
    return json.loads(json.dumps(_finite(asdict(spec)), allow_nan=False))


def should_skip_episode(
    directory: Path,
    spec: EpisodeSpec,
    hashes: dict[str, str | None],
) -> bool:
    """Return True if directory already has a matching manifest and required outputs."""
    manifest_path = directory / "manifest.json"
    summary_path = directory / "summary.json"
    if not manifest_path.exists() or not summary_path.exists():
        return False
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return False
    if manifest.get("spec") != _spec_as_json_dict(spec):
        return False
    for key in (
        "git_commit",
        "config_sha256",
        "implementation_sha256",
        "optimization_settings_sha256",
        "zem_zev_settings_sha256",
    ):
        if manifest.get(key) != hashes.get(key):
            return False
    if manifest.get("outcome") == "completed" and not (directory / "series.npz").exists():
        return False
    return True


def write_crash_record(
    spec: EpisodeSpec,
    directory: Path,
    error_message: str,
    *,
    workers: int = 1,
) -> None:
    """Write manifest.json and summary.json for a child process that crashed."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    hashes = current_hashes()
    manifest = {
        "schema": 1,
        "spec": asdict(spec),
        "outcome": "runtime_error",
        "git_commit": hashes["git_commit"],
        "git_dirty": bool(_git("status", "--porcelain", "--untracked-files=no")),
        "config_sha256": hashes["config_sha256"],
        "implementation_sha256": hashes["implementation_sha256"],
        "optimization_settings_sha256": hashes["optimization_settings_sha256"],
        "zem_zev_settings_sha256": hashes["zem_zev_settings_sha256"],
        "python": platform.python_version(),
        "platform": platform.platform(),
        "processor": platform.processor(),
        "cpu_count": os.cpu_count(),
        "workers": workers,
        "created_utc": datetime.now(timezone.utc).isoformat(),
    }
    summary = {"outcome": "runtime_error", "error": error_message, "score": None}
    for name, payload in (("manifest", manifest), ("summary", summary)):
        (directory / f"{name}.json").write_text(
            json.dumps(_finite(payload), indent=2, allow_nan=False), encoding="utf-8"
        )


def check_final_preconditions(*, seed_override: bool) -> None:
    """Refuse --final when seeds are overridden or working tree is not clean."""
    if seed_override:
        raise ValueError("--final cannot be combined with --seeds overrides")
    tracked = _git("status", "--porcelain", "--untracked-files=no")
    if tracked:
        raise ValueError(f"--final refused: modified tracked files present:\n{tracked}")
    untracked_p3 = _git("status", "--porcelain", "--untracked-files=all", "--", "project3")
    if untracked_p3:
        raise ValueError(
            f"--final refused: untracked/modified files under project3/:\n{untracked_p3}"
        )


def select_tasks(
    cases: dict[str, dict],
    methods: list[str],
    *,
    case_ids: list[str] | None = None,
    groups: list[str] | None = None,
    smoke: bool = False,
    run_all: bool = False,
    seed_range: tuple[int, int] | None = None,
    time_policy: str = "fixed",
) -> list[tuple[str, str, int, EpisodeSpec]]:
    """Build ordered list of (case_id, method, seed, EpisodeSpec) tasks."""
    selectors = sum(bool(x) for x in (case_ids, groups, smoke, run_all))
    if len(methods) != len(set(methods)):
        raise ValueError("Guidance methods must be unique")
    if selectors == 0:
        raise ValueError("Specify at least one of --cases, --groups, --smoke, or --all")
    if smoke and (case_ids or groups or run_all):
        raise ValueError("--smoke cannot be combined with --cases, --groups, or --all")
    if seed_range is not None:
        first, end = seed_range
        if first >= end:
            raise ValueError(f"--seeds requires FIRST < END, got {first} {end}")

    for method in methods:
        if method not in METHODS:
            raise ValueError(f"Unknown method: {method}")

    if smoke:
        selected: list[tuple[dict, list[int]]] = []
        for cid, s_list in SMOKE_SPEC:
            if cid not in cases:
                raise ValueError(f"Smoke case missing from scenarios.json: {cid}")
            s = list(range(*seed_range)) if seed_range is not None else list(s_list)
            selected.append((cases[cid], s))
    else:
        chosen_ids: list[str] = []
        seen: set[str] = set()
        if run_all:
            for cid in cases:
                if cid != "E_mc_half" and cid not in seen:
                    chosen_ids.append(cid)
                    seen.add(cid)
        if groups:
            valid_groups = {c["group"] for c in cases.values()}
            unknown_g = set(groups) - valid_groups
            if unknown_g:
                raise ValueError(f"Unknown group(s): {sorted(unknown_g)}")
            for cid, case in cases.items():
                if case["group"] in groups and cid not in seen:
                    chosen_ids.append(cid)
                    seen.add(cid)
        if case_ids:
            for cid in case_ids:
                if cid not in cases:
                    raise ValueError(f"Unknown case id: {cid}")
                if cid not in seen:
                    chosen_ids.append(cid)
                    seen.add(cid)
        selected = []
        for cid in chosen_ids:
            case = cases[cid]
            s = list(range(*seed_range)) if seed_range is not None else list(case_seeds(case))
            selected.append((case, s))

    tasks: list[tuple[str, str, int, EpisodeSpec]] = []
    for case, s_list in selected:
        for method in methods:
            for seed in s_list:
                tasks.append(
                    (case["id"], method, seed, expand(case, method, seed, time_policy=time_policy))
                )
    return tasks


def _run_episode_subprocess(
    spec: EpisodeSpec,
    directory: Path,
    *,
    full_logs: bool = False,
    workers: int = 1,
    t_max: float | None = None,
    worker_module: str = "project3.campaign",
) -> str:
    """Run one episode in an isolated child process; record runtime_error on hard crash."""
    env = os.environ.copy()
    env["OMP_NUM_THREADS"] = "1"
    env["OPENBLAS_NUM_THREADS"] = "1"
    env["MKL_NUM_THREADS"] = "1"
    env["NUMEXPR_NUM_THREADS"] = "1"

    payload = json.dumps(
        {
            "spec": asdict(spec),
            "directory": str(directory),
            "full_logs": bool(full_logs),
            "workers": int(workers),
            "t_max": t_max,
        },
        allow_nan=False,
    )
    proc = subprocess.run(
        [sys.executable, "-m", worker_module, "--_worker"],
        input=payload,
        text=True,
        capture_output=True,
        cwd=str(ROOT),
        env=env,
        check=False,
    )
    summary_path = directory / "summary.json"
    if proc.returncode != 0 or not summary_path.exists():
        stderr = (proc.stderr or "").strip()
        stdout = (proc.stdout or "").strip()
        detail = stderr or stdout or f"child process exited with code {proc.returncode}"
        write_crash_record(
            spec,
            directory,
            f"WorkerCrash(rc={proc.returncode}): {detail}",
            workers=workers,
        )
        return "runtime_error"
    try:
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        return str(summary.get("outcome", "runtime_error"))
    except (OSError, json.JSONDecodeError) as exc:
        write_crash_record(spec, directory, f"CorruptSummary: {exc}", workers=workers)
        return "runtime_error"


def _worker_main() -> int:
    """Entry point for child worker process: read payload from stdin, run & write episode."""
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    from .episode import run_episode, write_episode

    raw = sys.stdin.read()
    job = json.loads(raw)
    spec_dict = job["spec"]
    spec = EpisodeSpec(**spec_dict)
    directory = Path(job["directory"])
    output = run_episode(spec, t_max=job.get("t_max"))
    write_episode(
        output,
        directory,
        full_logs=bool(job.get("full_logs", False)),
        workers=int(job.get("workers", 1)),
    )
    return 0


def run_campaign(
    name: str,
    tasks: list[tuple[str, str, int, EpisodeSpec]],
    *,
    output_root: Path = DEFAULT_OUTPUT_ROOT,
    workers: int = 1,
    full_logs: bool = False,
    final: bool = False,
    t_max: float | None = None,
    worker_module: str = "project3.campaign",
) -> dict:
    """Execute or resume a campaign and write campaign.json."""
    max_workers = physical_cpu_count()
    if not tasks:
        raise ValueError("Campaign needs at least one episode")
    if workers < 1 or workers > max_workers:
        raise ValueError(f"--workers must be between 1 and {max_workers} (physical cores)")
    if final and workers != 1:
        raise ValueError("--final requires --workers 1 for guidance deadline measurements")
    policies = {spec.time_policy for _, _, _, spec in tasks}
    if len(policies) != 1:
        raise ValueError("Use a separate campaign for each time policy")

    campaign_dir = Path(output_root) / name
    campaign_dir.mkdir(parents=True, exist_ok=True)
    for path in campaign_dir.rglob("manifest.json"):
        previous = json.loads(path.read_text("utf-8"))["spec"].get("time_policy", "fixed")
        if previous not in policies:
            raise ValueError("Campaign already contains another time policy; choose a new name")
    hashes = current_hashes()
    created_utc = datetime.now(timezone.utc).isoformat()
    t0 = time.monotonic()

    pending: list[tuple[str, str, int, EpisodeSpec, Path]] = []
    skipped = 0
    outcomes: Counter[str] = Counter()

    for cid, method, seed, spec in tasks:
        ep_dir = campaign_dir / cid / method / f"seed_{seed}"
        if should_skip_episode(ep_dir, spec, hashes):
            skipped += 1
            try:
                summary = json.loads((ep_dir / "summary.json").read_text(encoding="utf-8"))
                outcomes[str(summary.get("outcome", "unknown"))] += 1
            except (OSError, json.JSONDecodeError):
                outcomes["unknown"] += 1
        else:
            pending.append((cid, method, seed, spec, ep_dir))

    executed = 0
    if workers == 1:
        for _cid, _method, _seed, spec, ep_dir in pending:
            outcome = _run_episode_subprocess(
                spec,
                ep_dir,
                full_logs=full_logs,
                workers=workers,
                t_max=t_max,
                worker_module=worker_module,
            )
            outcomes[outcome] += 1
            executed += 1
    else:
        with ThreadPoolExecutor(max_workers=workers) as pool:
            futures = {
                pool.submit(
                    _run_episode_subprocess,
                    spec,
                    ep_dir,
                    full_logs=full_logs,
                    workers=workers,
                    t_max=t_max,
                    worker_module=worker_module,
                ): (cid, method, seed)
                for cid, method, seed, spec, ep_dir in pending
            }
            for fut in as_completed(futures):
                outcome = fut.result()
                outcomes[outcome] += 1
                executed += 1

    elapsed_s = time.monotonic() - t0
    meta = {
        "schema": 1,
        "name": name,
        "created_utc": created_utc,
        "finished_utc": datetime.now(timezone.utc).isoformat(),
        "elapsed_s": round(elapsed_s, 3),
        "git_commit": hashes["git_commit"],
        "git_dirty": bool(_git("status", "--porcelain", "--untracked-files=no")),
        "config_sha256": hashes["config_sha256"],
        "implementation_sha256": hashes["implementation_sha256"],
        "optimization_settings_sha256": hashes["optimization_settings_sha256"],
        "zem_zev_settings_sha256": hashes["zem_zev_settings_sha256"],
        "time_policy": next(iter(policies)),
        "workers": workers,
        "final": final,
        "full_logs": full_logs,
        "methods": sorted({m for _, m, _, _ in tasks}),
        "cases": list(dict.fromkeys(cid for cid, _, _, _ in tasks)),
        "total_episodes": len(tasks),
        "executed": executed,
        "skipped": skipped,
        "outcomes": dict(outcomes),
    }
    (campaign_dir / "campaign.json").write_text(
        json.dumps(_finite(meta), indent=2, allow_nan=False), encoding="utf-8"
    )
    return meta


def verify_repeatability(
    campaign_dir: Path,
    sample_count: int = 5,
    *,
    t_max: float | None = None,
) -> dict:
    """Rerun a deterministic sample of completed episodes serially and compare trajectories/levels.

    Guards against wall-clock non-determinism (Plan 1 INT-8, Plan 2 §6.3).
    """
    import numpy as np

    from .metrics import episode_row

    campaign_dir = Path(campaign_dir)
    completed_dirs: list[Path] = []
    for manifest_path in sorted(campaign_dir.rglob("manifest.json")):
        ep_dir = manifest_path.parent
        summary_path = ep_dir / "summary.json"
        if not summary_path.exists():
            continue
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        if summary.get("outcome") == "completed" and (ep_dir / "series.npz").exists():
            completed_dirs.append(ep_dir)

    if not completed_dirs:
        raise ValueError(f"No completed episodes found under {campaign_dir}")

    n = min(max(1, int(sample_count)), len(completed_dirs))
    rng = random.Random(0)
    chosen = sorted(rng.sample(completed_dirs, n))

    results: list[dict] = []
    exact_matches = 0
    numerical_matches = 0
    level_flips = 0
    common = load_config()
    position_tolerance = common["reference_numerics"]["terminal_position_tolerance_m"]
    velocity_tolerance = common["reference_numerics"]["terminal_velocity_tolerance_mps"]
    with tempfile.TemporaryDirectory(prefix="p3_repeat_") as tmp:
        tmp_root = Path(tmp)
        for idx, ep_dir in enumerate(chosen):
            manifest = json.loads((ep_dir / "manifest.json").read_text(encoding="utf-8"))
            spec = EpisodeSpec(**manifest["spec"])
            rerun_dir = tmp_root / f"ep_{idx}"
            outcome = _run_episode_subprocess(
                spec, rerun_dir, full_logs=False, workers=1, t_max=t_max
            )
            orig_row = episode_row(ep_dir)
            rerun_row = episode_row(rerun_dir)

            max_pos_diff_m = None
            max_velocity_diff_mps = None
            exact = False
            numerical_match = False
            if outcome == "completed":
                with (
                    np.load(ep_dir / "series.npz") as orig_s,
                    np.load(rerun_dir / "series.npz") as rerun_s,
                ):
                    if orig_s["r"].shape == rerun_s["r"].shape:
                        max_pos_diff_m = float(
                            np.max(np.linalg.norm(orig_s["r"] - rerun_s["r"], axis=1))
                        )
                        exact = bool(
                            np.array_equal(orig_s["t"], rerun_s["t"])
                            and np.array_equal(orig_s["r"], rerun_s["r"])
                            and np.array_equal(orig_s["v"], rerun_s["v"])
                        )
                        max_velocity_diff_mps = float(
                            np.linalg.norm(orig_s["v"] - rerun_s["v"], axis=1).max()
                        )
                        numerical_match = bool(
                            np.array_equal(orig_s["t"], rerun_s["t"])
                            and max_pos_diff_m <= position_tolerance
                            and max_velocity_diff_mps <= velocity_tolerance
                        )
                    else:
                        max_pos_diff_m = float("inf")

            flipped_levels = [
                lvl
                for lvl in ("official_pass", "terminal_ok", "diverged")
                if orig_row.get(lvl) != rerun_row.get(lvl)
            ]
            flipped = bool(flipped_levels)
            deadline_only = flipped_levels == ["official_pass"] and orig_row.get(
                "check_guidance_deadline"
            ) != rerun_row.get("check_guidance_deadline")
            if exact:
                exact_matches += 1
            if numerical_match:
                numerical_matches += 1
            if flipped:
                level_flips += 1
            results.append(
                {
                    "case_id": spec.case_id,
                    "method": spec.method,
                    "seed": spec.seed,
                    "rerun_outcome": outcome,
                    "exact_trajectory_match": exact,
                    "max_position_diff_m": max_pos_diff_m,
                    "max_velocity_diff_mps": max_velocity_diff_mps,
                    "within_numerical_tolerances": numerical_match,
                    "level_flipped": flipped,
                    "flipped_levels": flipped_levels,
                    "deadline_only_flip": deadline_only,
                }
            )

    report = {
        "schema": 1,
        "campaign": campaign_dir.name,
        "checked": n,
        "exact_matches": exact_matches,
        "level_flips": level_flips,
        "all_exact": exact_matches == n,
        "numerical_matches": numerical_matches,
        "all_within_numerical_tolerances": numerical_matches == n,
        "position_tolerance_m": position_tolerance,
        "velocity_tolerance_mps": velocity_tolerance,
        "episodes": results,
    }
    (campaign_dir / "repeatability_check.json").write_text(
        json.dumps(_finite(report), indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    return report


def format_case_list(cases: dict[str, dict]) -> str:
    """Format human-readable --list output with group and --all totals."""
    lines = []
    by_group: Counter[str] = Counter()
    all_episodes = 0
    for cid, case in cases.items():
        s_count = len(case_seeds(case))
        by_group[case["group"]] += s_count
        if cid != "E_mc_half":
            all_episodes += s_count
        lines.append(
            f"{cid:28s}  group={case['group']}  nav={case['navigation']:14s}  "
            f"seeds={case['seeds'][0]}..{case['seeds'][1]} ({s_count:3d})  basis={case['basis']}"
        )
    lines.append("")
    lines.append(f"Total cases: {len(cases)}")
    lines.append(f"Episodes per method for --all (excluding E_mc_half): {all_episodes}")
    group_summary = ", ".join(f"{g}: {n}" for g, n in sorted(by_group.items()))
    lines.append(f"Episodes per method by group (including E_mc_half): {group_summary}")
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run paired Project 3 simulation campaigns.")
    parser.add_argument("--list", action="store_true", help="List all configured cases and exit.")
    parser.add_argument("--name", type=str, help="Campaign name under results/campaigns/<NAME>.")
    parser.add_argument("--cases", nargs="+", help="Case IDs to run.")
    parser.add_argument("--groups", nargs="+", help="Case groups to run (e.g. A B C D E).")
    parser.add_argument("--smoke", action="store_true", help="Run the smoke subset.")
    parser.add_argument(
        "--all", dest="run_all", action="store_true", help="Run all cases except E_mc_half."
    )
    parser.add_argument(
        "--methods", nargs="+", help="Guidance methods (default from scenarios.json)."
    )
    parser.add_argument("--time-policy", choices=["fixed", "optimized"], default="fixed")
    parser.add_argument(
        "--seeds", nargs=2, type=int, metavar=("FIRST", "END"), help="Override seed range."
    )
    parser.add_argument(
        "--workers", type=int, default=1, help="Parallel worker processes (<= physical cores)."
    )
    parser.add_argument(
        "--final", action="store_true", help="Require clean git tree and no seed overrides."
    )
    parser.add_argument(
        "--full-logs", action="store_true", help="Write full telemetry and resolved configs."
    )
    parser.add_argument(
        "--verify-serial",
        type=int,
        default=None,
        metavar="N",
        help="Rerun N sampled completed episodes serially to audit repeatability.",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=DEFAULT_OUTPUT_ROOT,
        help=argparse.SUPPRESS,
    )
    parser.add_argument("--_worker", action="store_true", help=argparse.SUPPRESS)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args._worker:
        return _worker_main()

    cases = load_cases()
    if args.list:
        print(format_case_list(cases))
        return 0

    if not args.name:
        parser.error("--name is required unless --list is given")

    if args.verify_serial is not None:
        report = verify_repeatability(args.output_root / args.name, args.verify_serial)
        print(json.dumps(_finite(report), indent=2))
        return 0 if report["level_flips"] == 0 and report["all_within_numerical_tolerances"] else 1

    if args.final:
        check_final_preconditions(seed_override=args.seeds is not None)

    methods = args.methods if args.methods is not None else default_methods()
    seed_range = tuple(args.seeds) if args.seeds is not None else None
    tasks = select_tasks(
        cases,
        methods,
        case_ids=args.cases,
        groups=args.groups,
        smoke=args.smoke,
        run_all=args.run_all,
        seed_range=seed_range,
        time_policy=args.time_policy,
    )
    meta = run_campaign(
        args.name,
        tasks,
        output_root=args.output_root,
        workers=args.workers,
        full_logs=args.full_logs,
        final=args.final,
    )
    print(json.dumps(meta, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
