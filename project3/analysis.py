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

from .cases import SCENARIOS, load_cases
from .episode import _finite
from .metrics import episode_row, wilson

LEVEL_KEYS = ("official_pass", "terminal_ok", "soft_contact", "diverged")
FUEL_MIN_END_TIME_S = 32.9
BOOTSTRAP_RESAMPLES = 10_000
BOOTSTRAP_SEED = 0

SWEEP_NOMINAL_VALUES: dict[str, float] = {
    "D_thrust": 1.0,
    "D_eff": 1.0,
    "D_isp": 1.0,
    "D_cd": 0.5,
    "D_rho": 1.0,
    "D_gravity": 1.0,
}

MC_CASE_IDS = ("B_mc", "E_mc", "E_mc_half")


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


def compute_breaking_points(
    rows: list[dict],
    cases: dict[str, dict] | None = None,
) -> dict:
    """Find smallest tested perturbation magnitude failing L2 (and L1) per sweep & direction."""
    if cases is None:
        cases = load_cases(SCENARIOS) if SCENARIOS.exists() else {}

    # Group evaluated rows by (sweep, method, value)
    grouped: dict[str, dict[str, dict[float, list[dict]]]] = defaultdict(
        lambda: defaultdict(lambda: defaultdict(list))
    )
    for row in rows:
        if row.get("outcome") == "not_implemented":
            continue
        case = cases.get(str(row["case_id"]))
        if not case or "sweep" not in case or "value" not in case:
            continue
        sweep = str(case["sweep"])
        val = float(case["value"])
        grouped[sweep][str(row["method"])][val].append(row)

    sweeps_out: dict[str, dict] = {}
    for sweep in sorted(grouped):
        nominal = SWEEP_NOMINAL_VALUES.get(sweep, 0.0)
        methods_out: dict[str, dict] = {}
        for method in sorted(grouped[sweep]):
            val_map = grouped[sweep][method]
            directions: dict[str, dict] = {}
            for dir_name, pred in (
                ("negative", lambda v, nom=nominal: v < nom - 1e-12),
                ("positive", lambda v, nom=nominal: v > nom + 1e-12),
            ):
                pts = sorted(
                    (v for v in val_map if pred(v)),
                    key=lambda v, nom=nominal: abs(v - nom),
                )
                if not pts:
                    continue
                dir_entry: dict = {"tested_values": pts}
                for level in ("terminal_ok", "official_pass"):
                    first_fail = None
                    last_pass = None
                    for v in pts:
                        ep_rows = val_map[v]
                        passed_point = all(bool(r.get(level)) for r in ep_rows)
                        if passed_point:
                            if first_fail is None:
                                last_pass = v
                        else:
                            if first_fail is None:
                                first_fail = v
                    dir_entry[level] = {
                        "breaking_value": first_fail,
                        "last_passing_value": last_pass,
                    }
                directions[dir_name] = dir_entry
            methods_out[method] = directions
        sweeps_out[sweep] = {"nominal": nominal, "methods": methods_out}

    return {"schema": 1, "sweeps": sweeps_out}


def _derived_param_series(ep_rows: list[dict]) -> dict[str, list[float | None]]:
    """Collect numeric param_* columns plus vector-norm composites (pos, vel, wind)."""
    import math

    param_cols = sorted({k for r in ep_rows for k in r if k.startswith("param_")})
    series: dict[str, list[float | None]] = {}
    for col in param_cols:
        vals: list[float | None] = []
        any_num = False
        for r in ep_rows:
            v = r.get(col)
            if isinstance(v, (int, float)) and math.isfinite(float(v)):
                vals.append(float(v))
                any_num = True
            else:
                vals.append(None)
        if any_num:
            series[col] = vals

    # Add interpretable vector norms when all 3 components exist
    vector_bases = (
        ("param_initial_position_offset_enu_m", "param_initial_pos_offset_norm_m"),
        ("param_initial_velocity_offset_enu_mps", "param_initial_vel_offset_norm_mps"),
        ("param_mean0", "param_wind_speed_mps"),
    )
    for base, norm_name in vector_bases:
        comp_keys = [f"{base}_{i}" for i in range(3)]
        if all(k in series for k in comp_keys):
            norms: list[float | None] = []
            for idx in range(len(ep_rows)):
                comps = [series[k][idx] for k in comp_keys]
                if all(c is not None for c in comps):
                    norms.append(math.sqrt(sum(float(c) ** 2 for c in comps)))
                else:
                    norms.append(None)
            series[norm_name] = norms
    return series


def compute_mc_sensitivity(
    rows: list[dict],
    case_ids: tuple[str, ...] = MC_CASE_IDS,
) -> dict:
    """Spearman rank correlations and tercile failure rates for Monte Carlo cases."""
    import numpy as np
    from scipy.stats import spearmanr

    grouped: dict[str, dict[str, list[dict]]] = defaultdict(lambda: defaultdict(list))
    for row in rows:
        if row.get("outcome") == "not_implemented":
            continue
        cid = str(row["case_id"])
        if cid in case_ids:
            grouped[cid][str(row["method"])].append(row)

    out_cases: dict[str, dict] = {}
    for cid in sorted(grouped):
        out_cases[cid] = {}
        for method in sorted(grouped[cid]):
            ep_rows = sorted(grouped[cid][method], key=lambda r: int(r["seed"]))
            series = _derived_param_series(ep_rows)
            params_out: list[dict] = []
            for pname, pvals in sorted(series.items()):
                # Gather completed pairs for Spearman correlation
                pos_x, pos_y = [], []
                spd_x, spd_y = [], []
                eval_x, eval_l1, eval_l2 = [], [], []
                for r, x in zip(ep_rows, pvals, strict=True):
                    if x is None:
                        continue
                    eval_x.append(x)
                    eval_l1.append(bool(r.get("official_pass")))
                    eval_l2.append(bool(r.get("terminal_ok")))
                    if r.get("outcome") == "completed":
                        if r.get("position_error_m") is not None:
                            pos_x.append(x)
                            pos_y.append(float(r["position_error_m"]))
                        if r.get("speed_error_mps") is not None:
                            spd_x.append(x)
                            spd_y.append(float(r["speed_error_mps"]))

                if len(eval_x) < 3:
                    continue

                def _spearman(xs: list[float], ys: list[float]) -> dict[str, float | int | None]:
                    if len(xs) < 3 or len(set(xs)) < 2 or len(set(ys)) < 2:
                        return {"rho": None, "pvalue": None, "n": len(xs)}
                    res = spearmanr(xs, ys)
                    return {
                        "rho": float(res.statistic),
                        "pvalue": float(res.pvalue),
                        "n": len(xs),
                    }

                arr_x = np.asarray(eval_x, dtype=float)
                q1, q2 = np.quantile(arr_x, [1.0 / 3.0, 2.0 / 3.0])
                terciles: dict[str, dict] = {}
                masks = {
                    "low": arr_x <= q1,
                    "mid": (arr_x > q1) & (arr_x <= q2),
                    "high": arr_x > q2,
                }
                for tname, mask in masks.items():
                    idxs = np.where(mask)[0]
                    n_t = int(len(idxs))
                    if n_t == 0:
                        terciles[tname] = {
                            "n": 0,
                            "l1_fail_rate": None,
                            "l2_fail_rate": None,
                        }
                    else:
                        l1_fails = sum(1 for i in idxs if not eval_l1[i])
                        l2_fails = sum(1 for i in idxs if not eval_l2[i])
                        terciles[tname] = {
                            "n": n_t,
                            "l1_fail_rate": l1_fails / n_t,
                            "l2_fail_rate": l2_fails / n_t,
                        }

                pos_sp = _spearman(pos_x, pos_y)
                spd_sp = _spearman(spd_x, spd_y)
                params_out.append(
                    {
                        "parameter": pname,
                        "spearman_position_error": pos_sp,
                        "spearman_speed_error": spd_sp,
                        "tercile_bounds": [float(q1), float(q2)],
                        "terciles": terciles,
                    }
                )

            params_out.sort(
                key=lambda item: abs(item["spearman_position_error"]["rho"] or 0.0),
                reverse=True,
            )
            out_cases[cid][method] = {"n": len(ep_rows), "parameters": params_out}

    return {"schema": 1, "cases": out_cases}


def compute_failure_breakdown(rows: list[dict]) -> dict:
    """Aggregate failure modes by first failed check, individual checks, and solver messages."""
    by_method: dict[str, dict] = {}
    by_case: dict[str, dict[str, dict]] = defaultdict(dict)

    def _tally(ep_rows: list[dict]) -> dict:
        outcomes = Counter(str(r.get("outcome")) for r in ep_rows)
        first_check = Counter()
        all_checks = Counter()
        solver_msgs = Counter()
        evaluated = [r for r in ep_rows if r.get("outcome") != "not_implemented"]
        for r in evaluated:
            if r.get("outcome") != "completed":
                first_check[f"outcome:{r.get('outcome')}"] += 1
                continue
            if bool(r.get("official_pass")):
                first_check["passed"] += 1
            else:
                failed_str = str(r.get("failed_checks") or "").strip()
                parts = [p for p in failed_str.split(";") if p]
                first_check[parts[0] if parts else "unknown_failure"] += 1
                for p in parts:
                    all_checks[p] += 1
            msg = str(r.get("first_failure") or "").strip()
            if msg:
                solver_msgs[msg] += 1
        return {
            "runs": len(ep_rows),
            "evaluated": len(evaluated),
            "outcomes": dict(sorted(outcomes.items())),
            "first_failed_check": dict(first_check.most_common()),
            "all_failed_checks": dict(all_checks.most_common()),
            "solver_failures": dict(solver_msgs.most_common()),
        }

    grouped_method: dict[str, list[dict]] = defaultdict(list)
    grouped_case: dict[str, dict[str, list[dict]]] = defaultdict(lambda: defaultdict(list))
    for r in rows:
        grouped_method[str(r["method"])].append(r)
        grouped_case[str(r["case_id"])][str(r["method"])].append(r)

    for method in sorted(grouped_method):
        by_method[method] = _tally(grouped_method[method])
    for cid in sorted(grouped_case):
        for method in sorted(grouped_case[cid]):
            by_case[cid][method] = _tally(grouped_case[cid][method])

    return {"schema": 1, "by_method": by_method, "by_case": dict(by_case)}


def build_report_table(
    rows: list[dict],
    summary: dict,
    breaking_points: dict,
    *,
    campaign_name: str = "",
) -> str:
    """Generate Plan 2 §10 report-ready comparison table across methods."""
    import numpy as np

    evaluated = [r for r in rows if r.get("outcome") != "not_implemented"]
    methods = sorted(
        {str(r["method"]) for r in evaluated},
        key=lambda m: (0 if m == "zem_zev" else (1 if m == "optimization" else 2), m),
    )
    if not methods:
        return "# Report Comparison Table\n\nNo evaluated episodes found.\n"

    by_case_method: dict[tuple[str, str], list[dict]] = defaultdict(list)
    by_method: dict[str, list[dict]] = defaultdict(list)
    for r in evaluated:
        by_case_method[(str(r["case_id"]), str(r["method"]))].append(r)
        by_method[str(r["method"])].append(r)

    def _fmt_rate(cid: str, m: str, level: str) -> str:
        entry = summary.get("cases", {}).get(cid, {}).get(m, {}).get(level)
        if not entry or not entry.get("n"):
            return "n/a"
        lo, hi = entry["ci95"]
        pct = 100.0 * entry["rate"]
        return f"{entry['k']}/{entry['n']} ({pct:.1f}%, [{100 * lo:.0f}–{100 * hi:.0f}%])"

    def _med(ep_rows: list[dict], key: str, fmt: str = "{:.3f}") -> str:
        vals = [
            float(r[key])
            for r in ep_rows
            if r.get("outcome") == "completed" and r.get(key) is not None
        ]
        if not vals:
            return "n/a"
        return fmt.format(float(np.median(vals)))

    def _p95_max(ep_rows: list[dict], key: str, scale: float = 1.0, fmt: str = "{:.2f}") -> str:
        vals = [
            float(r[key]) * scale
            for r in ep_rows
            if r.get("outcome") == "completed" and r.get(key) is not None
        ]
        if not vals:
            return "n/a"
        return f"{fmt.format(float(np.percentile(vals, 95)))} / {fmt.format(float(np.max(vals)))}"

    def _nominal_val(m: str, key: str, fmt: str = "{:.3f}") -> str:
        ep = by_case_method.get(("A_identity", m), [])
        return _med(ep, key, fmt)

    lines = [
        f"# Verification Summary Table{f': {campaign_name}' if campaign_name else ''}",
        "",
        f"Time policy: `{summary.get('time_policy')}` | "
        f"Git commit: `{', '.join(summary.get('git_commits') or ['unknown'])}`",
        "",
        "Note: `reference` (when present) is the offline pipeline control, not a submitted law.",
        "",
        "| Metric | " + " | ".join(f"`{m}`" for m in methods) + " |",
        "|---|" + "|".join("---:" for _ in methods) + "|",
    ]

    table_rows: list[tuple[str, list[str]]] = [
        (
            "Nominal (`A_identity`) pos error (m)",
            [_nominal_val(m, "position_error_m") for m in methods],
        ),
        (
            "Nominal (`A_identity`) speed error (m/s)",
            [_nominal_val(m, "speed_error_mps") for m in methods],
        ),
        (
            "Nominal (`A_identity`) fuel used (kg)",
            [_nominal_val(m, "fuel_used_kg", "{:.1f}") for m in methods],
        ),
        (
            "Nominal (`A_identity`) Δv (m/s)",
            [_nominal_val(m, "delta_v_mps", "{:.1f}") for m in methods],
        ),
        (
            "Nominal (`A_identity`) max tilt (deg)",
            [_nominal_val(m, "max_tilt_deg", "{:.2f}") for m in methods],
        ),
        (
            "Nominal (`A_identity`) touchdown tilt (deg)",
            [_nominal_val(m, "touchdown_tilt_deg", "{:.2f}") for m in methods],
        ),
        (
            "`A_eskf` L1 `official_pass` [95% CI]",
            [_fmt_rate("A_eskf", m, "official_pass") for m in methods],
        ),
        (
            "`A_eskf` L2 `terminal_ok` [95% CI]",
            [_fmt_rate("A_eskf", m, "terminal_ok") for m in methods],
        ),
        (
            "`A_eskf` median pos error (m)",
            [_med(by_case_method.get(("A_eskf", m), []), "position_error_m") for m in methods],
        ),
        (
            "`A_eskf` median speed error (m/s)",
            [_med(by_case_method.get(("A_eskf", m), []), "speed_error_mps") for m in methods],
        ),
        (
            "`E_mc` L1 `official_pass` [95% CI]",
            [_fmt_rate("E_mc", m, "official_pass") for m in methods],
        ),
        (
            "`E_mc` L2 `terminal_ok` [95% CI]",
            [_fmt_rate("E_mc", m, "terminal_ok") for m in methods],
        ),
        ("`E_mc` L4 `diverged`", [_fmt_rate("E_mc", m, "diverged") for m in methods]),
        (
            "All runs compute time p95 / max (ms)",
            [_p95_max(by_method[m], "compute_p95_s", 1000.0) for m in methods],
        ),
        (
            "All runs total deadline misses",
            [str(sum(int(r.get("deadline_misses") or 0) for r in by_method[m])) for m in methods],
        ),
        (
            "All runs episodes with fallback ticks",
            [
                f"{sum(1 for r in by_method[m] if int(r.get('fallback_ticks') or 0) > 0)}"
                f"/{len(by_method[m])}"
                for m in methods
            ],
        ),
    ]
    for label, vals in table_rows:
        lines.append(f"| {label} | " + " | ".join(vals) + " |")
    lines.append("")

    # Breaking points summary table if any sweeps are present
    sweeps = breaking_points.get("sweeps") or {}
    if sweeps:
        lines.extend(
            [
                "## Sweep Breaking Points (L2 `terminal_ok`, smallest failing tested value)",
                "",
                "| Sweep | Direction | Tested Grid | "
                + " | ".join(f"`{m}`" for m in methods)
                + " |",
                "|---|---|---|" + "|".join("---:" for _ in methods) + "|",
            ]
        )
        for sweep, sdata in sorted(sweeps.items()):
            all_dirs = sorted({d for mdata in sdata["methods"].values() for d in mdata})
            for dname in all_dirs:
                grid: list[float] = []
                cells: list[str] = []
                for m in methods:
                    dentry = sdata["methods"].get(m, {}).get(dname)
                    if not dentry:
                        cells.append("n/a")
                        continue
                    if not grid:
                        grid = dentry["tested_values"]
                    bp = dentry["terminal_ok"]["breaking_value"]
                    cells.append("none" if bp is None else f"{bp:g}")
                grid_str = ", ".join(f"{v:g}" for v in grid)
                lines.append(f"| `{sweep}` | {dname} | [{grid_str}] | " + " | ".join(cells) + " |")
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
    breaking_points = compute_breaking_points(rows)
    sensitivity = compute_mc_sensitivity(rows)
    failure_breakdown = compute_failure_breakdown(rows)
    report_table = build_report_table(
        rows, summary, breaking_points, campaign_name=campaign_dir.name
    )

    out_dir = campaign_dir / "analysis"
    out_dir.mkdir(parents=True, exist_ok=True)
    write_episodes_csv(rows, out_dir / "episodes.csv")
    (out_dir / "summary_by_case.json").write_text(
        json.dumps(_finite(summary), indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    (out_dir / "comparison.md").write_text(comparison, encoding="utf-8")
    (out_dir / "breaking_points.json").write_text(
        json.dumps(_finite(breaking_points), indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    (out_dir / "sensitivity.json").write_text(
        json.dumps(_finite(sensitivity), indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    (out_dir / "failure_breakdown.json").write_text(
        json.dumps(_finite(failure_breakdown), indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    (out_dir / "report_table.md").write_text(report_table, encoding="utf-8")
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
