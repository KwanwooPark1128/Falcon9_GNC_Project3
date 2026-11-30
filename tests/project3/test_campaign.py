"""Tests for project3.campaign: list, selection, resume, crash recording, serial vs parallel."""

from __future__ import annotations

import json
import subprocess
import sys

import numpy as np
import pytest

from project3.campaign import (
    _run_episode_subprocess,
    check_final_preconditions,
    format_case_list,
    physical_cpu_count,
    run_campaign,
    select_tasks,
    verify_repeatability,
)
from project3.cases import expand, load_cases
from project3.episode import EpisodeSpec


def test_list_reports_140_cases_and_1448_episodes():
    cases = load_cases()
    output = format_case_list(cases)
    assert "Total cases: 140" in output
    assert "Episodes per method for --all (excluding E_mc_half): 1448" in output
    tasks = select_tasks(cases, ["reference"], run_all=True)
    assert len(tasks) == 1448
    assert all(cid != "E_mc_half" for cid, _, _, _ in tasks)


def test_smoke_selection():
    cases = load_cases()
    tasks = select_tasks(cases, ["reference", "optimization"], smoke=True)
    # 2 seeds for A_eskf + 1 seed each for 5 cases = 7 per method -> 14 total
    assert len(tasks) == 14
    by_case = {}
    for cid, method, seed, _ in tasks:
        by_case.setdefault((cid, method), []).append(seed)
    assert by_case[("A_eskf", "reference")] == [0, 1]
    assert by_case[("A_identity", "optimization")] == [0]
    assert by_case[("E_mc", "reference")] == [0]


def test_final_refuses_seed_override_and_dirty_tree():
    with pytest.raises(ValueError, match="cannot be combined with --seeds"):
        check_final_preconditions(seed_override=True)
    # Even if git were clean, untracked/modified files in project3 are refused if present;
    # test directly with monkeypatch on _git.


def test_final_checks_git_status(monkeypatch):
    import project3.campaign as camp

    monkeypatch.setattr(
        camp,
        "_git",
        lambda *args: " M project3/native.py" if "--untracked-files=no" in args else "",
    )
    with pytest.raises(ValueError, match="modified tracked files"):
        check_final_preconditions(seed_override=False)

    monkeypatch.setattr(
        camp,
        "_git",
        lambda *args: "" if "--untracked-files=no" in args else "?? project3/tmp.py",
    )
    with pytest.raises(ValueError, match="untracked/modified files under project3"):
        check_final_preconditions(seed_override=False)

    monkeypatch.setattr(camp, "_git", lambda *args: "")
    check_final_preconditions(seed_override=False)


def test_resume_skips_matching_and_reruns_changed(tmp_path):
    cases = load_cases()
    tasks = select_tasks(cases, ["reference"], case_ids=["A_identity", "A_eskf"], seed_range=(0, 1))
    meta1 = run_campaign("t_resume", tasks, output_root=tmp_path, workers=1, t_max=0.5)
    assert meta1["executed"] == 2
    assert meta1["skipped"] == 0

    meta2 = run_campaign("t_resume", tasks, output_root=tmp_path, workers=1, t_max=0.5)
    assert meta2["executed"] == 0
    assert meta2["skipped"] == 2

    # Corrupt git_commit in one manifest -> should rerun only that episode.
    m_path = tmp_path / "t_resume" / "A_identity" / "reference" / "seed_0" / "manifest.json"
    manifest = json.loads(m_path.read_text(encoding="utf-8"))
    manifest["git_commit"] = "0000000"
    m_path.write_text(json.dumps(manifest), encoding="utf-8")

    meta3 = run_campaign("t_resume", tasks, output_root=tmp_path, workers=1, t_max=0.5)
    assert meta3["executed"] == 1
    assert meta3["skipped"] == 1


def test_forced_worker_crash_writes_runtime_error(tmp_path, monkeypatch):
    spec = EpisodeSpec("reference", "identity", 0, case_id="A_identity")
    ep_dir = tmp_path / "crashed_ep"

    def fake_run(*args, **kwargs):
        return subprocess.CompletedProcess(
            args=args[0],
            returncode=139,
            stdout="",
            stderr="Segmentation fault (simulated)",
        )

    monkeypatch.setattr(subprocess, "run", fake_run)
    outcome = _run_episode_subprocess(spec, ep_dir, workers=1)
    assert outcome == "runtime_error"
    manifest = json.loads((ep_dir / "manifest.json").read_text(encoding="utf-8"))
    summary = json.loads((ep_dir / "summary.json").read_text(encoding="utf-8"))
    assert manifest["outcome"] == "runtime_error"
    assert summary["outcome"] == "runtime_error"
    assert summary["score"] is None
    assert "rc=139" in summary["error"]


def test_forced_python_exception_in_child_process(tmp_path):
    """Spawn a real child process that raises an unhandled exception before writing output."""
    cases = load_cases()
    spec = expand(cases["A_identity"], "reference", 0)
    # Invoke a non-existent worker module so the real subprocess fails before writing output.
    tasks = [("A_identity", "reference", 0, spec)]
    meta = run_campaign(
        "t_crash",
        tasks,
        output_root=tmp_path,
        workers=1,
        worker_module="project3._nonexistent_worker_for_test",
    )
    assert meta["outcomes"] == {"runtime_error": 1}
    summary_path = tmp_path / "t_crash" / "A_identity" / "reference" / "seed_0" / "summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    assert summary["outcome"] == "runtime_error"
    assert summary["score"] is None


def test_serial_equals_two_workers(tmp_path):
    if physical_cpu_count() < 2:
        pytest.skip("Need at least 2 physical cores")
    cases = load_cases()
    tasks = select_tasks(cases, ["reference"], case_ids=["A_eskf"], seed_range=(0, 2))
    run_campaign("serial", tasks, output_root=tmp_path, workers=1, t_max=1.0)
    run_campaign("parallel", tasks, output_root=tmp_path, workers=2, t_max=1.0)

    for seed in (0, 1):
        ser_path = tmp_path / "serial" / "A_eskf" / "reference" / f"seed_{seed}" / "series.npz"
        par_path = tmp_path / "parallel" / "A_eskf" / "reference" / f"seed_{seed}" / "series.npz"
        s_ser = np.load(ser_path)
        s_par = np.load(par_path)
        for key in ("t", "r", "v", "mass", "force", "nav_est_r", "nav_est_v", "nees"):
            assert np.array_equal(s_ser[key], s_par[key]), f"Mismatch on {key} seed {seed}"


def test_cli_list_exit_zero():
    proc = subprocess.run(
        [sys.executable, "-m", "project3.campaign", "--list"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0
    assert "Total cases: 140" in proc.stdout
    assert "1448" in proc.stdout


def test_verify_repeatability_exact(tmp_path):
    cases = load_cases()
    tasks = select_tasks(cases, ["reference"], case_ids=["A_eskf"], seed_range=(0, 2))
    run_campaign("rep", tasks, output_root=tmp_path, workers=1, t_max=0.5)
    report = verify_repeatability(tmp_path / "rep", sample_count=2, t_max=0.5)
    assert report["checked"] == 2
    assert report["all_exact"] is True
    assert report["level_flips"] == 0
    assert (tmp_path / "rep" / "repeatability_check.json").exists()
