"""Aggregate campaign episodes into episodes.csv, summary_by_case.json, and comparison.md.

Usage:
    python -m project3.analysis results/campaigns/NAME [--allow-mixed]
"""

from __future__ import annotations

import argparse
import csv
import json
from collections import Counter, defaultdict
from itertools import combinations
from pathlib import Path

from .episode import _finite
from .metrics import episode_row, wilson

LEVEL_KEYS = ("official_pass", "terminal_ok", "soft_contact", "diverged")
FUEL_MIN_END_TIME_S = 32.9
BOOTSTRAP_RESAMPLES = 10_000
BOOTSTRAP_SEED = 0


def _validate_cohort(rows, *, allow_mixed):
    policies = {row.get("time_policy", "fixed") for row in rows}
    if len(policies) > 1:
        raise ValueError("Mixed time policies: analyse fixed and optimized campaigns separately")
    keys = [(r["case_id"], r["method"], int(r["seed"])) for r in rows]
    if len(keys) != len(set(keys)):
        raise ValueError("Duplicate case/method/seed results cannot be paired")
    for field in (
        "config_sha256",
        "implementation_sha256",
        "optimization_settings_sha256",
        "zem_zev_settings_sha256",
    ):
        values = {r[field] for r in rows if r.get(field)}
        if len(values) > 1 and not allow_mixed:
            raise ValueError(f"Mixed {field}; rerun with consistent inputs")


def discover_episode_dirs(campaign_dir: Path) -> list[Path]:
    """Find all episode directories containing manifest.json and summary.json."""
    campaign_dir = Path(campaign_dir)
    dirs = []
    for manifest in sorted(campaign_dir.rglob("manifest.json")):
        ep_dir = manifest.parent
        if (ep_dir / "summary.json").exists():
            dirs.append(ep_dir)
    return dirs


def mcnemar_pvalue(a_pass: list[bool], b_pass: list[bool]) -> tuple[float, int, int]:
    """Exact two-sided McNemar test via binomial test on discordant pairs (b, c).

    b = A passed and B failed; c = A failed and B passed.
    Returns (p_value, b, c). Reports 1.0 when b + c == 0.
    """
    from scipy.stats import binomtest

    if len(a_pass) != len(b_pass):
        raise ValueError("Paired boolean sequences must have equal length")
    b = sum(1 for a, bb in zip(a_pass, b_pass, strict=True) if a and not bb)
    c = sum(1 for a, bb in zip(a_pass, b_pass, strict=True) if not a and bb)
    if b + c == 0:
        return 1.0, b, c
    return float(binomtest(b, b + c, 0.5).pvalue), b, c


def bootstrap_median_ci(
    diffs: list[float],
    *,
    resamples: int = BOOTSTRAP_RESAMPLES,
    seed: int = BOOTSTRAP_SEED,
) -> tuple[float, float, float] | None:
    """Return (median, ci95_low, ci95_high) using deterministic bootstrap resampling."""
    import numpy as np

    if not diffs:
        return None
    arr = np.asarray(diffs, dtype=float)
    med = float(np.median(arr))
    if len(arr) == 1:
        return med, med, med
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(arr), size=(resamples, len(arr)))
    boot_medians = np.median(arr[idx], axis=1)
    lo, hi = np.percentile(boot_medians, [2.5, 97.5])
    return med, float(lo), float(hi)


def _distribution_stats(values: list[float]) -> dict[str, float | None]:
    import numpy as np

    if not values:
        return {"median": None, "p5": None, "p95": None, "worst": None}
    arr = np.asarray(values, dtype=float)
    return {
        "median": float(np.median(arr)),
        "p5": float(np.percentile(arr, 5)),
        "p95": float(np.percentile(arr, 95)),
        "worst": float(np.max(arr)),
    }


def _rate_entry(k: int, n: int) -> dict:
    if n == 0:
        return {"k": 0, "n": 0, "rate": None, "ci95": None}
    lo, hi = wilson(k, n)
    return {"k": int(k), "n": int(n), "rate": k / n, "ci95": [lo, hi]}


def summarize_rows(rows: list[dict], *, allow_mixed: bool = False) -> dict:
    """Build summary_by_case structure from episode rows, checking git commit homogeneity."""
    _validate_cohort(rows, allow_mixed=allow_mixed)
    commits = sorted({str(r["git_commit"]) for r in rows if r.get("git_commit")})
    if len(commits) > 1 and not allow_mixed:
        raise ValueError(
            f"Mixed git commits found ({commits}). Pass --allow-mixed to analyse anyway."
        )

    grouped: dict[str, dict[str, list[dict]]] = defaultdict(lambda: defaultdict(list))
    for row in rows:
        grouped[str(row["case_id"])][str(row["method"])].append(row)

    cases_summary: dict[str, dict[str, dict]] = {}
    not_implemented_list: list[dict] = []

    for cid in sorted(grouped):
        cases_summary[cid] = {}
        for method in sorted(grouped[cid]):
            m_rows = sorted(grouped[cid][method], key=lambda r: int(r["seed"]))
            outcomes = Counter(str(r["outcome"]) for r in m_rows)
            ni_count = outcomes.get("not_implemented", 0)
            if ni_count:
                not_implemented_list.append({"case_id": cid, "method": method, "count": ni_count})
            evaluated = [r for r in m_rows if r["outcome"] != "not_implemented"]
            completed = [r for r in evaluated if r["outcome"] == "completed"]
            n_eval = len(evaluated)

            entry = {
                "runs": len(m_rows),
                "evaluated_runs": n_eval,
                "not_implemented": ni_count,
                "outcomes": dict(sorted(outcomes.items())),
            }
            for level in LEVEL_KEYS:
                k = sum(1 for r in evaluated if bool(r.get(level)))
                entry[level] = _rate_entry(k, n_eval)

            pos_vals = [
                float(r["position_error_m"])
                for r in completed
                if r.get("position_error_m") is not None
            ]
            spd_vals = [
                float(r["speed_error_mps"])
                for r in completed
                if r.get("speed_error_mps") is not None
            ]
            entry["position_error_m"] = _distribution_stats(pos_vals)
            entry["speed_error_mps"] = _distribution_stats(spd_vals)
            cases_summary[cid][method] = entry

    return {
        "schema": 1,
        "time_policy": rows[0].get("time_policy", "fixed") if rows else None,
        "git_commits": commits,
        "mixed_commits": len(commits) > 1,
        "not_implemented": not_implemented_list,
        "cases": cases_summary,
    }


def _fmt_ci(stats: tuple[float, float, float] | None, unit: str = "") -> str:
    if stats is None:
        return "n/a"
    med, lo, hi = stats
    suffix = f" {unit}" if unit else ""
    return f"{med:+.3f} [{lo:+.3f}, {hi:+.3f}]{suffix}"


def compare_paired_rows(
    rows: list[dict],
    *,
    campaign_name: str = "",
    allow_mixed: bool = False,
) -> str:
    """Generate deterministic Markdown paired comparison report."""
    _validate_cohort(rows, allow_mixed=allow_mixed)
    commits = sorted({str(r["git_commit"]) for r in rows if r.get("git_commit")})
    if len(commits) > 1 and not allow_mixed:
        raise ValueError(
            f"Mixed git commits found ({commits}). Pass --allow-mixed to analyse anyway."
        )

    lines = [f"# Paired comparison{f': {campaign_name}' if campaign_name else ''}", ""]
    if rows:
        lines.extend([f"Time policy: `{rows[0].get('time_policy', 'fixed')}`.", ""])
    if len(commits) > 1:
        commit_list = ", ".join(f"`{c}`" for c in commits)
        lines.append(f"> **WARNING: Mixed git commits** (`--allow-mixed`): {commit_list}")
        lines.append("")
    elif commits:
        lines.append(f"Git commit: `{commits[0]}`")
        lines.append("")

    not_impl = sorted(
        {
            (str(r["case_id"]), str(r["method"]))
            for r in rows
            if r.get("outcome") == "not_implemented"
        }
    )
    if not_impl:
        lines.append("## Excluded (`not_implemented`)")
        lines.append("")
        for cid, method in not_impl:
            cnt = sum(
                1
                for r in rows
                if str(r["case_id"]) == cid
                and str(r["method"]) == method
                and r.get("outcome") == "not_implemented"
            )
            lines.append(f"- `{cid}` / `{method}`: {cnt} episode(s) excluded from rates")
        lines.append("")

    evaluated = [r for r in rows if r.get("outcome") != "not_implemented"]
    by_case: dict[str, dict[str, dict[int, dict]]] = defaultdict(lambda: defaultdict(dict))
    for r in evaluated:
        by_case[str(r["case_id"])][str(r["method"])][int(r["seed"])] = r

    methods_all = sorted({str(r["method"]) for r in evaluated})
    if len(methods_all) < 2:
        lines.append("Fewer than two evaluated methods available for paired comparison.")
        lines.append("")
        return "\n".join(lines)

    for method_a, method_b in combinations(methods_all, 2):
        lines.append(f"## `{method_a}` minus `{method_b}`")
        lines.append("")
        lines.append(
            "| Case | Paired N | McNemar p (L1) | McNemar p (L2) | "
            "ΔPos median [95% CI] | ΔSpeed median [95% CI] | "
            "Fuel N | ΔFuel median [95% CI] |"
        )
        lines.append("|---|---:|---:|---:|---|---|---:|---|")
        for cid in sorted(by_case):
            map_a = by_case[cid].get(method_a, {})
            map_b = by_case[cid].get(method_b, {})
            common_seeds = sorted(set(map_a) & set(map_b))
            if not common_seeds:
                continue
            pairs = [(map_a[s], map_b[s]) for s in common_seeds]
            for a, b in pairs:
                if (
                    a.get("pairing_sha256")
                    and b.get("pairing_sha256")
                    and a["pairing_sha256"] != b["pairing_sha256"]
                ):
                    raise ValueError(f"Unpaired scenario inputs for {cid}: {method_a}, {method_b}")
            p_l1, b1, c1 = mcnemar_pvalue(
                [bool(a.get("official_pass")) for a, _ in pairs],
                [bool(b.get("official_pass")) for _, b in pairs],
            )
            p_l2, b2, c2 = mcnemar_pvalue(
                [bool(a.get("terminal_ok")) for a, _ in pairs],
                [bool(b.get("terminal_ok")) for _, b in pairs],
            )
            pos_diffs = [
                float(a["position_error_m"]) - float(b["position_error_m"])
                for a, b in pairs
                if a.get("outcome") == "completed"
                and b.get("outcome") == "completed"
                and a.get("position_error_m") is not None
                and b.get("position_error_m") is not None
            ]
            spd_diffs = [
                float(a["speed_error_mps"]) - float(b["speed_error_mps"])
                for a, b in pairs
                if a.get("outcome") == "completed"
                and b.get("outcome") == "completed"
                and a.get("speed_error_mps") is not None
                and b.get("speed_error_mps") is not None
            ]
            fuel_diffs = [
                float(a["fuel_used_kg"]) - float(b["fuel_used_kg"])
                for a, b in pairs
                if a.get("outcome") == "completed"
                and b.get("outcome") == "completed"
                and not bool(a.get("diverged"))
                and not bool(b.get("diverged"))
                and a.get("end_time_s") is not None
                and b.get("end_time_s") is not None
                and float(a["end_time_s"]) >= FUEL_MIN_END_TIME_S
                and float(b["end_time_s"]) >= FUEL_MIN_END_TIME_S
                and a.get("fuel_used_kg") is not None
                and b.get("fuel_used_kg") is not None
            ]
            pos_ci = bootstrap_median_ci(pos_diffs)
            spd_ci = bootstrap_median_ci(spd_diffs)
            fuel_ci = bootstrap_median_ci(fuel_diffs)
            lines.append(
                f"| `{cid}` | {len(common_seeds)} | {p_l1:.4f} ({b1}/{c1}) | "
                f"{p_l2:.4f} ({b2}/{c2}) | {_fmt_ci(pos_ci, 'm')} | "
                f"{_fmt_ci(spd_ci, 'm/s')} | {len(fuel_diffs)} | {_fmt_ci(fuel_ci, 'kg')} |"
            )
        lines.append("")

    return "\n".join(lines)


def write_episodes_csv(rows: list[dict], path: Path) -> None:
    """Write episode rows with deterministic column ordering."""
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    # Preserve key order from the richest completed row first, then sort any extra keys.
    fieldnames: list[str] = []
    seen: set[str] = set()
    ordered_rows = sorted(rows, key=lambda r: (str(r["case_id"]), str(r["method"]), int(r["seed"])))
    for r in ordered_rows:
        if r.get("outcome") == "completed":
            for k in r:
                if k not in seen:
                    fieldnames.append(k)
                    seen.add(k)
    extra = sorted({k for r in ordered_rows for k in r} - seen)
    fieldnames.extend(extra)

    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for r in ordered_rows:
            writer.writerow({k: r.get(k, "") for k in fieldnames})


def analyse_campaign(campaign_dir: Path, *, allow_mixed: bool = False) -> Path:
    """Run full analysis on a campaign directory and return the analysis/ directory."""
    campaign_dir = Path(campaign_dir)
    ep_dirs = discover_episode_dirs(campaign_dir)
    if not ep_dirs:
        raise ValueError(f"No episode directories found under {campaign_dir}")

    rows = [episode_row(d) for d in ep_dirs]
    rows.sort(key=lambda r: (str(r["case_id"]), str(r["method"]), int(r["seed"])))

    summary = summarize_rows(rows, allow_mixed=allow_mixed)
    comparison = compare_paired_rows(rows, campaign_name=campaign_dir.name, allow_mixed=allow_mixed)

    out_dir = campaign_dir / "analysis"
    out_dir.mkdir(parents=True, exist_ok=True)
    write_episodes_csv(rows, out_dir / "episodes.csv")
    (out_dir / "summary_by_case.json").write_text(
        json.dumps(_finite(summary), indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    (out_dir / "comparison.md").write_text(comparison, encoding="utf-8")
    return out_dir


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Analyse a Project 3 campaign directory.")
    parser.add_argument("campaign_dir", type=Path, help="Path to results/campaigns/<NAME>.")
    parser.add_argument(
        "--allow-mixed",
        action="store_true",
        help="Allow mixing episodes from different git commits.",
    )
    args = parser.parse_args(argv)
    out_dir = analyse_campaign(args.campaign_dir, allow_mixed=args.allow_mixed)
    print(f"Wrote analysis to {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
