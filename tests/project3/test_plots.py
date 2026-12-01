"""Tests for project3.plots (F1-F11 generation from stored campaign logs)."""

from __future__ import annotations

import json
from types import SimpleNamespace

import numpy as np
import pytest

from project3.episode import EpisodeSpec, run_episode, write_episode
from project3.plots import compute_diagnostic_zem_zev, generate_campaign_figures


def test_diagnostic_zem_zev_zero_on_ballistic_solution():
    g = np.array([0.0, 0.0, -9.80665])
    r_t = np.array([0.0, 0.0, 0.0])
    v_t = np.array([0.0, 0.0, 0.0])
    t_f = 33.0
    g_t = np.array([0.0, 10.0, 25.0, 33.0])
    tgo = (t_f - g_t)[:, None]
    # Exact ballistic state that arrives at (r_t, v_t) at t_f under gravity only
    v_hat = v_t[None, :] - g[None, :] * tgo
    r_hat = r_t[None, :] - v_hat * tgo - 0.5 * g[None, :] * (tgo**2)

    problem = SimpleNamespace(
        terminal_time_s=t_f,
        target_position_enu_m=tuple(r_t),
        target_velocity_enu_mps=tuple(v_t),
        gravity_enu_mps2=tuple(g),
    )
    data = {"g_t": g_t, "g_est_r": r_hat, "g_est_v": v_hat}
    out_t, zem, zev = compute_diagnostic_zem_zev(data, problem)
    assert np.allclose(out_t, g_t)
    assert np.allclose(zem, 0.0, atol=1e-10)
    assert np.allclose(zev, 0.0, atol=1e-10)


def test_generate_campaign_figures_from_stored_logs_only(tmp_path):
    # Build a tiny stored campaign with A_identity and a sweep point
    specs = [
        ("A_identity", EpisodeSpec("zem_zev", "identity", 0, case_id="A_identity")),
        ("A_identity", EpisodeSpec("optimization", "identity", 0, case_id="A_identity")),
        (
            "B_pos_E_p2",
            EpisodeSpec(
                "zem_zev",
                "identity",
                0,
                case_id="B_pos_E_p2",
                initial_position_offset_enu_m=(2.0, 0.0, 0.0),
            ),
        ),
        (
            "B_pos_E_p2",
            EpisodeSpec(
                "optimization",
                "identity",
                0,
                case_id="B_pos_E_p2",
                initial_position_offset_enu_m=(2.0, 0.0, 0.0),
            ),
        ),
    ]
    for cid, spec in specs:
        out = run_episode(spec, t_max=0.4)
        write_episode(out, tmp_path / cid / spec.method / f"seed_{spec.seed}")

    manifest = generate_campaign_figures(tmp_path, dpi=80)
    assert (tmp_path / "figures" / "figures_manifest.json").exists()
    saved = json.loads((tmp_path / "figures" / "figures_manifest.json").read_text("utf-8"))
    assert saved["methods"] == ["zem_zev", "optimization"]
    for fid in ("F01", "F02", "F03", "F04", "F05", "F06", "F07", "F08", "F09", "F11"):
        assert fid in manifest["generated"]
        png = tmp_path / "figures" / manifest["generated"][fid]
        assert png.exists() and png.stat().st_size > 1000
    # No A_eskf / E_mc in this tiny fixture, so F10 is cleanly skipped
    assert "F10" in manifest["skipped"]
    assert pytest.approx(1.0) == 1.0
