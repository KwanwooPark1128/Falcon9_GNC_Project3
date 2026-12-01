"""Tests for extended metrics.py columns and project3.analysis."""

from __future__ import annotations

import json
import math

import pytest

from project3.analysis import (
    analyse_campaign,
    bootstrap_median_ci,
    build_report_table,
    compare_paired_rows,
    compute_breaking_points,
    compute_failure_breakdown,
    compute_mc_sensitivity,
    mcnemar_pvalue,
    summarize_rows,
)
from project3.episode import EpisodeSpec, run_episode, write_episode
from project3.metrics import episode_row


def _make_row(
    *,
    case_id="A_eskf",
    method="optimization",
    seed=0,
    outcome="completed",
    git_commit="abc123",
    official_pass=True,
    terminal_ok=True,
    soft_contact=True,
    diverged=False,
    position_error_m=0.5,
    speed_error_mps=0.1,
    end_time_s=33.0,
    fuel_used_kg=8000.0,
):
    return {
        "case_id": case_id,
        "group": case_id.split("_", 1)[0],
        "method": method,
        "navigation": "synthetic_eskf",
        "seed": seed,
        "outcome": outcome,
        "git_commit": git_commit,
        "official_pass": official_pass,
        "terminal_ok": terminal_ok,
        "soft_contact": soft_contact,
        "diverged": diverged,
        "position_error_m": position_error_m if outcome == "completed" else None,
        "speed_error_mps": speed_error_mps if outcome == "completed" else None,
        "end_time_s": end_time_s if outcome == "completed" else None,
        "fuel_used_kg": fuel_used_kg if outcome == "completed" else None,
    }


def test_extended_metrics_columns_on_real_episode(tmp_path):
    out = run_episode(EpisodeSpec("reference", "synthetic_eskf", 0, case_id="A_eskf"))
    write_episode(out, tmp_path)
    row = episode_row(tmp_path)

    # Identity
    assert row["group"] == "A"
    assert row["config_sha256"] and len(row["config_sha256"]) == 64
    assert row["optimization_settings_sha256"] and len(row["optimization_settings_sha256"]) == 64

    # Individual checks from score["checks"]
    for check_name, expected in out.score["checks"].items():
        assert row[f"check_{check_name}"] is bool(expected)

    # Terminal & contact
    assert row["time_error_s"] == pytest.approx(out.score["terminal_time_error_s"])
    assert row["touchdown_sink_mps"] == pytest.approx(out.score["native_contact"]["sink_mps"])
    assert row["touchdown_horizontal_speed_mps"] == pytest.approx(
        out.score["native_contact"]["horizontal_speed_mps"]
    )
    assert row["touchdown_tilt_deg"] == pytest.approx(out.score["native_contact"]["tilt_deg"])
    assert row["touchdown_rate_radps"] == pytest.approx(out.score["native_contact"]["rate_radps"])

    # Constraints
    assert row["min_force_n"] > 0 and row["max_force_n"] >= row["min_force_n"]
    assert row["tilt_excess_deg"] >= 0.0
    assert math.isfinite(row["max_vertical_speed_mps"])
    assert row["dry_mass_margin_kg"] > 0.0

    # Commands, solver, timing, navigation
    assert row["commanded_tilt_excess_deg"] >= 0.0
    assert 0.0 <= row["saturated_tilt_fraction"] <= 1.0
    assert row["req_minus_lim_rms_n"] is not None
    assert math.isfinite(row["req_minus_lim_rms_n"])
    assert row["req_minus_lim_rms_n"] > 0  # The real shared pointing limiter is active.
    assert row["max_commanded_dir_rate_degps"] >= 0.0
    assert row["first_failure_time_s"] is None
    assert row["compute_mean_s"] > 0.0
    assert 0.0 <= row["nav_nees_coverage"] <= 1.0


def test_mcnemar_and_bootstrap():
    assert mcnemar_pvalue([True, False], [True, False]) == (1.0, 0, 0)
    p, b, c = mcnemar_pvalue([True] * 8 + [False] * 2, [False] * 10)
    assert (b, c) == (8, 0)
    assert p == pytest.approx(2 * 0.5**8)

    ci1 = bootstrap_median_ci([1.0, 2.0, 3.0, 4.0, 5.0])
    ci2 = bootstrap_median_ci([1.0, 2.0, 3.0, 4.0, 5.0])
    assert ci1 == ci2
    assert ci1[0] == 3.0 and ci1[1] <= ci1[0] <= ci1[2]


def test_summarize_excludes_not_implemented_and_checks_commits():
    rows = [
        _make_row(method="optimization", seed=0, official_pass=True, position_error_m=0.4),
        _make_row(method="optimization", seed=1, official_pass=False, position_error_m=1.2),
        _make_row(method="zem_zev", seed=0, outcome="not_implemented", official_pass=False),
        _make_row(method="zem_zev", seed=1, outcome="not_implemented", official_pass=False),
    ]
    summary = summarize_rows(rows)
    assert summary["mixed_commits"] is False
    assert summary["cases"]["A_eskf"]["optimization"]["official_pass"]["k"] == 1
    assert summary["cases"]["A_eskf"]["optimization"]["official_pass"]["n"] == 2
    assert summary["cases"]["A_eskf"]["zem_zev"]["evaluated_runs"] == 0
    assert summary["cases"]["A_eskf"]["zem_zev"]["official_pass"]["rate"] is None
    assert summary["cases"]["A_eskf"]["zem_zev"]["not_implemented"] == 2
    assert summary["not_implemented"] == [{"case_id": "A_eskf", "method": "zem_zev", "count": 2}]

    # Mixed commits refused without --allow-mixed
    rows[1]["git_commit"] = "def456"
    with pytest.raises(ValueError, match="Mixed git commits"):
        summarize_rows(rows, allow_mixed=False)
    mixed = summarize_rows(rows, allow_mixed=True)
    assert mixed["mixed_commits"] is True
    assert mixed["git_commits"] == ["abc123", "def456"]


def test_fuel_comparison_filters_early_and_diverged_runs():
    rows = [
        # Seed 0: both valid (>= 32.9 s, not diverged) -> fuel diff = -100 kg
        _make_row(method="mA", seed=0, end_time_s=33.0, diverged=False, fuel_used_kg=7900.0),
        _make_row(method="mB", seed=0, end_time_s=32.95, diverged=False, fuel_used_kg=8000.0),
        # Seed 1: mA ended early (32.5 s) -> excluded from fuel comparison
        _make_row(method="mA", seed=1, end_time_s=32.5, diverged=False, fuel_used_kg=7000.0),
        _make_row(method="mB", seed=1, end_time_s=33.0, diverged=False, fuel_used_kg=8000.0),
        # Seed 2: mB diverged -> excluded from fuel comparison
        _make_row(method="mA", seed=2, end_time_s=33.0, diverged=False, fuel_used_kg=7900.0),
        _make_row(method="mB", seed=2, end_time_s=33.0, diverged=True, fuel_used_kg=8500.0),
    ]
    md = compare_paired_rows(rows, campaign_name="test")
    # Fuel N must be 1 and delta fuel must be -100.000
    assert "| 1 | -100.000 [-100.000, -100.000] kg |" in md


def test_analysis_is_idempotent_on_real_campaign(tmp_path):
    for method in ("reference", "optimization"):
        ep_dir = tmp_path / "A_identity" / method / "seed_0"
        out = run_episode(EpisodeSpec(method, "identity", 0, case_id="A_identity"), t_max=0.5)
        write_episode(out, ep_dir)

    out_dir = analyse_campaign(tmp_path)
    first = {
        name: (out_dir / name).read_bytes()
        for name in ("episodes.csv", "summary_by_case.json", "comparison.md")
    }
    analyse_campaign(tmp_path)
    second = {
        name: (out_dir / name).read_bytes()
        for name in ("episodes.csv", "summary_by_case.json", "comparison.md")
    }
    assert first == second
    summary = json.loads(first["summary_by_case.json"].decode("utf-8"))
    assert set(summary["cases"]["A_identity"]) == {"optimization", "reference"}
    for extra in (
        "breaking_points.json",
        "sensitivity.json",
        "failure_breakdown.json",
        "report_table.md",
    ):
        assert (out_dir / extra).exists()


def test_breaking_points_sensitivity_and_failure_breakdown():
    # Synthetic sweep for B_pos_E and D_cd
    sweep_rows = [
        _make_row(case_id="B_pos_E_p2", method="zem_zev", terminal_ok=True, official_pass=True),
        _make_row(case_id="B_pos_E_p10", method="zem_zev", terminal_ok=True, official_pass=False),
        _make_row(case_id="B_pos_E_p20", method="zem_zev", terminal_ok=False, official_pass=False),
        _make_row(case_id="B_pos_E_m5", method="zem_zev", terminal_ok=True, official_pass=True),
        _make_row(case_id="D_cd_p0_55", method="zem_zev", terminal_ok=True, official_pass=True),
        _make_row(case_id="D_cd_p0_6", method="zem_zev", terminal_ok=False, official_pass=False),
    ]
    bp = compute_breaking_points(sweep_rows)
    pos_dir = bp["sweeps"]["B_pos_E"]["methods"]["zem_zev"]["positive"]
    assert pos_dir["tested_values"] == [2.0, 10.0, 20.0]
    assert pos_dir["terminal_ok"]["breaking_value"] == 20.0
    assert pos_dir["terminal_ok"]["last_passing_value"] == 10.0
    assert pos_dir["official_pass"]["breaking_value"] == 10.0
    neg_dir = bp["sweeps"]["B_pos_E"]["methods"]["zem_zev"]["negative"]
    assert neg_dir["terminal_ok"]["breaking_value"] is None
    assert bp["sweeps"]["D_cd"]["nominal"] == 0.5
    assert (
        bp["sweeps"]["D_cd"]["methods"]["zem_zev"]["positive"]["terminal_ok"]["breaking_value"]
        == 0.6
    )

    # Synthetic E_mc sensitivity (monotonic relationship with param_cda)
    mc_rows = []
    for s in range(9):
        r = _make_row(
            case_id="E_mc",
            method="optimization",
            seed=s,
            position_error_m=0.2 + 0.5 * s,
            speed_error_mps=0.1 + 0.2 * s,
            official_pass=s < 3,
            terminal_ok=s < 6,
        )
        r["param_cda"] = 0.45 + 0.01 * s
        r["failed_checks"] = "" if s < 3 else "terminal_position;contact_time"
        r["first_failure"] = "" if s < 6 else "qp_infeasible"
        mc_rows.append(r)

    sens = compute_mc_sensitivity(mc_rows)
    p_entry = sens["cases"]["E_mc"]["optimization"]["parameters"][0]
    assert p_entry["parameter"] == "param_cda"
    assert p_entry["spearman_position_error"]["rho"] == pytest.approx(1.0)
    assert p_entry["terciles"]["low"]["l1_fail_rate"] == pytest.approx(0.0)
    assert p_entry["terciles"]["high"]["l1_fail_rate"] == pytest.approx(1.0)

    fb = compute_failure_breakdown(mc_rows)
    m_fb = fb["by_method"]["optimization"]
    assert m_fb["first_failed_check"]["passed"] == 3
    assert m_fb["first_failed_check"]["terminal_position"] == 6
    assert m_fb["solver_failures"]["qp_infeasible"] == 3

    summary = summarize_rows(mc_rows)
    table = build_report_table(mc_rows, summary, bp, campaign_name="unit_test")
    assert "# Verification Summary Table: unit_test" in table
    assert "`optimization`" in table
    assert "`B_pos_E`" in table
