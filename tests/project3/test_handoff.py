"""Integration contracts shared by guidance owners and campaign maintainers."""

import json
from dataclasses import asdict
from unittest.mock import Mock

import numpy as np
import pytest

from project3.analysis import compare_paired_rows, summarize_rows
from project3.campaign import current_hashes, run_campaign, should_skip_episode
from project3.episode import EpisodeSpec, run_episode, write_episode
from project3.metrics import episode_row
from project3.native import compose_native_config, run_native
from project3.optimization import OptimizationGuidance
from project3.problem import load_config, make_problem
from project3.time_selection import duration_bounds
from project3.zem_zev import ZEMZEVGuidance


def test_fixed_zem_cannot_silently_enter_optimized_policy():
    with pytest.raises(ValueError, match="only by optimization"):
        EpisodeSpec("zem_zev", time_policy="optimized")
    with pytest.raises(ValueError, match="only by optimization"):
        compose_native_config("zem_zev", time_policy="optimized")
    config = load_config()
    config["time"]["policy"] = "optimized"
    with pytest.raises(ValueError, match="fixed-time comparison"):
        ZEMZEVGuidance(config)


def test_optimization_supplies_shared_saturation_diagnostics():
    law = OptimizationGuidance()
    law.initialize(make_problem(law.config))
    law.plan, law.prepared = law._seed(), True
    law.planner = Mock()
    law.planner.solve.return_value = law.plan
    diagnostics = law.update(law.problem.initial_estimate).diagnostics
    required = {"raw_force_norm_n", "saturated_min", "saturated_max", "saturated_tilt"}
    assert required <= diagnostics.keys()
    assert all(isinstance(diagnostics[name], float) for name in required)


def test_resume_checks_zem_settings_and_uncommitted_implementation(tmp_path):
    spec = EpisodeSpec("zem_zev")
    hashes = current_hashes()
    manifest = {
        **hashes,
        "spec": json.loads(json.dumps(asdict(spec))),
        "outcome": "preflight_failed",
    }
    (tmp_path / "summary.json").write_text('{"outcome":"preflight_failed"}', encoding="utf-8")
    for changed in (None, "zem_zev_settings_sha256", "implementation_sha256"):
        payload = {**manifest, **({changed: "changed"} if changed else {})}
        (tmp_path / "manifest.json").write_text(json.dumps(payload), encoding="utf-8")
        assert should_skip_episode(tmp_path, spec, hashes) == (changed is None)


def test_analysis_rejects_mixed_policies_and_duplicate_seeds():
    a = dict(case_id="A_eskf", method="optimization", seed=0, time_policy="fixed")
    with pytest.raises(ValueError, match="Mixed time policies"):
        summarize_rows([a, {**a, "seed": 1, "time_policy": "optimized"}])
    with pytest.raises(ValueError, match="Duplicate"):
        summarize_rows([a, a])
    a.update(outcome="runtime_error", pairing_sha256="a")
    with pytest.raises(ValueError, match="Unpaired scenario inputs"):
        compare_paired_rows([a, {**a, "method": "zem_zev", "pairing_sha256": "b"}])


def test_campaign_refuses_policy_reuse_and_parallel_final(tmp_path, monkeypatch):
    import project3.campaign as campaign

    monkeypatch.setattr(campaign, "physical_cpu_count", lambda: 4)
    spec = EpisodeSpec("optimization", time_policy="optimized")
    tasks = [("A_eskf", "optimization", 0, spec)]
    with pytest.raises(ValueError, match="--workers 1"):
        run_campaign("final", tasks, output_root=tmp_path, workers=2, final=True)
    directory = tmp_path / "mixed" / "old"
    directory.mkdir(parents=True)
    (directory / "manifest.json").write_text('{"spec":{"time_policy":"fixed"}}', encoding="utf-8")
    with pytest.raises(ValueError, match="another time policy"):
        run_campaign("mixed", tasks, output_root=tmp_path)


@pytest.fixture(scope="module")
def optimized_episode(tmp_path_factory):
    directory = tmp_path_factory.mktemp("optimized_episode")
    config = load_config()
    config["time"].update(
        policy="optimized",
        duration_s=30.4,
        reference_duration_s=33,
        selection={"necessary_bounds_s": duration_bounds(config)},
    )
    path = directory / "optimized.json"
    path.write_text(json.dumps(config), encoding="utf-8")
    output = run_episode(EpisodeSpec("optimization", seed=3, time_policy="optimized"), path)
    assert output.outcome == "completed", output.error
    write_episode(output, directory / "episode")
    return output, path, directory / "episode"


def test_optimized_campaign_uses_the_same_score_and_trajectory(optimized_episode):
    output, path, _ = optimized_episode
    _, score, rows, _, _ = run_native("optimization", "synthetic_eskf", 3, path, "optimized")
    actual, expected = np.asarray(rows), np.asarray(output.rows)
    limits = load_config()["reference_numerics"]
    step = load_config()["comparison"]["navigation_period_s"]
    assert abs(actual[-1, 0] - expected[-1, 0]) <= step
    # First contact adds a fractional final tick; compare the common log grid.
    times = np.arange(0, min(actual[-1, 0], expected[-1, 0]), step)
    for columns, tolerance in [
        (slice(1, 4), limits["terminal_position_tolerance_m"]),
        (slice(4, 7), limits["terminal_velocity_tolerance_mps"]),
    ]:
        a = np.column_stack([np.interp(times, actual[:, 0], row) for row in actual[:, columns].T])
        b = np.column_stack(
            [np.interp(times, expected[:, 0], row) for row in expected[:, columns].T]
        )
        assert np.linalg.norm(a - b, axis=1).max() <= tolerance
    assert {**score["checks"], "guidance_deadline": 0} == {
        **output.score["checks"],
        "guidance_deadline": 0,
    }


def test_optimized_metrics_allow_only_executed_coast(optimized_episode):
    output, _, directory = optimized_episode
    row = episode_row(directory)
    # This regression checks coast metrics. Runtime deadlines remain mandatory
    # in the scorer and separately measured five-seed performance benchmark.
    checks = output.score["checks"]
    assert all(value for name, value in checks.items() if name != "guidance_deadline"), checks
    assert output.score["passed"] == all(checks.values())
    assert row["time_policy"] == "optimized"
    assert row["force_violation_s"] == 0
    assert row["tilt_violation_s"] == 0
    assert row["commanded_force_violation_n"] <= 1
    assert row["coast_duration_s"] > 0
    assert row["max_limited_dir_rate_degps"] <= 2.0 + 1e-5
    problem = json.loads((directory / "problem.json").read_text())
    assert problem["time"]["duration_s"] == 30.4
    assert problem["time"]["reference_duration_s"] == 33
