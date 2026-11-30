"""Tests for project3.nav_check accuracy and NEES consistency reporting."""

from __future__ import annotations

import json

import numpy as np
import pytest

from project3.nav_check import evaluate_nav_runs, run_nav_check, write_nav_figures


def test_evaluate_nav_runs_synthetic_consistency(tmp_path):
    rng = np.random.default_rng(42)
    m_epochs = 200
    t = np.linspace(0.0, 2.0, m_epochs)
    runs = []
    for seed in range(5):
        # Zero-mean unit-variance Gaussian errors -> NEES ~ chi2(6)
        err_r = rng.standard_normal((m_epochs, 3))
        err_v = rng.standard_normal((m_epochs, 3))
        cov_diag = np.ones((m_epochs, 6))
        nees = np.sum(err_r**2, axis=1) + np.sum(err_v**2, axis=1)
        runs.append(
            (
                seed,
                {
                    "nav_t": t,
                    "nav_truth_r": np.zeros((m_epochs, 3)),
                    "nav_truth_v": np.zeros((m_epochs, 3)),
                    "nav_est_r": err_r,
                    "nav_est_v": err_v,
                    "cov_diag": cov_diag,
                    "nees": nees,
                },
            )
        )

    report, plot_data = evaluate_nav_runs(runs, git_commit="deadbeef")
    assert report["n_seeds"] == 5
    agg = report["aggregate"]
    assert 0.85 < agg["mean_nees_across_seeds"]["in_bounds_fraction"] <= 1.0
    assert 4.5 < agg["mean_nees_across_seeds"]["overall_mean"] < 7.5
    for axis in ("e", "n", "u"):
        assert agg["position_axes"][axis]["coverage_3sigma"]["median"] > 0.95

    figs = write_nav_figures(report, plot_data, tmp_path)
    assert all(p.exists() and p.stat().st_size > 1000 for p in figs)


def test_run_nav_check_short(tmp_path):
    report = run_nav_check(
        n_seeds=2,
        output_dir=tmp_path,
        case_id="C_bias_random",
        ins_comparison=True,
        t_max=1.0,
    )
    assert (tmp_path / "nav_report.json").exists()
    assert (tmp_path / "nav_errors.png").exists()
    assert (tmp_path / "nav_nees.png").exists()
    assert (tmp_path / "nav_attitude.png").exists()
    assert (tmp_path / "ins_vs_eskf" / "navigation_comparison.json").exists()
    loaded = json.loads((tmp_path / "nav_report.json").read_text(encoding="utf-8"))
    assert loaded["case_id"] == "C_bias_random"
    assert loaded["n_seeds"] == 2
    assert loaded["aggregate"]["attitude_rmse_deg"]["median"] >= 0.0
    assert "ins_vs_eskf_offline" in loaded
    assert loaded["aggregate"]["mean_nees_across_seeds"]["common_epochs"] > 50
    assert report["per_seed"][0]["position_norm"]["rmse_m"] == pytest.approx(
        loaded["per_seed"][0]["position_norm"]["rmse_m"]
    )
