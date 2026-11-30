"""Native checks of the episode runner, wrapper, data files and metrics."""

import json

import numpy as np
import pytest

from project3.cases import expand, load_cases
from project3.episode import EpisodeSpec, run_episode, write_episode
from project3.metrics import episode_row, wilson
from project3.native import run_native

G = "gnc.navigation."


def run(t_max=2.0, **kwargs):
    kwargs.setdefault("method", "reference")
    out = run_episode(EpisodeSpec(**kwargs), t_max=t_max)
    assert out.outcome == "completed", out.error
    return out


@pytest.fixture(scope="module")
def baseline():
    return run(seed=3)


@pytest.mark.parametrize("method", ["reference", "optimization", "zem_zev"])
@pytest.mark.parametrize("navigation", ["identity", "synthetic_eskf"])
def test_default_spec_reproduces_run_native(method, navigation):
    _, score, _, _, result = run_native(method, navigation, 3)
    out = run_episode(EpisodeSpec(method, navigation, 3))
    assert out.outcome == "completed", out.error
    if method == "optimization":
        from project3.problem import load_config

        limits = load_config()["reference_numerics"]
        assert (
            np.linalg.norm(out.result.r_ned - result.r_ned, axis=1).max()
            <= limits["terminal_position_tolerance_m"]
        )
        assert (
            np.linalg.norm(out.result.v_ned - result.v_ned, axis=1).max()
            <= limits["terminal_velocity_tolerance_mps"]
        )
    else:
        np.testing.assert_array_equal(out.result.r_ned, result.r_ned)
        np.testing.assert_array_equal(out.result.v_ned, result.v_ned)
    # Every check must agree; only the wall-clock deadline may differ between two runs.
    deadline = "guidance_deadline"
    assert {**out.score["checks"], deadline: 0} == {**score["checks"], deadline: 0}
    assert out.score["terminal_position_error_m"] == pytest.approx(
        score["terminal_position_error_m"], abs=0.05 if method == "optimization" else 0
    )


def test_truth_change_is_not_known_onboard(baseline):
    nominal = baseline.configs["nominal"].plant.vehicle.engines.thrust_vac
    out = run(seed=3, truth_overrides={"plant.vehicle.engines.thrust_vac": nominal * 0.98})
    assert out.configs["nominal"].plant.vehicle.engines.thrust_vac == nominal
    assert not np.array_equal(out.result.v_ned, baseline.result.v_ned)


def test_initial_offset_moves_truth_but_not_the_filter_prior():
    outage = {G + "gnss_outage_start": 0.0, G + "gnss_outage_end": 1.0}
    out = run(t_max=0.5, initial_position_offset_enu_m=(20, 0, 0), sensor_overrides=outage)
    history = out.result.navigation
    np.testing.assert_allclose(history.truth.r_ned[0], [0, 1183, -4739])
    np.testing.assert_allclose(history.estimate.r_ned[0], [0, 1163, -4739])


def test_sensor_noise_unknown_to_the_filter_raises_error(baseline):
    def rmse(out):
        history = out.result.navigation
        return np.sqrt(np.mean(np.sum((history.estimate.r_ned - history.truth.r_ned) ** 2, 1)))

    noisy = run(seed=3, sensor_overrides={G + "gnss_pos_sigma": 10.0})
    assert rmse(noisy) > 1.5 * rmse(baseline)


def test_mass_estimate_scale_and_paired_sensor_noise():
    scaled = run(seed=3, mass_estimate_scale=1.01)
    assert scaled.records[0]["estimate"]["mass_kg"] == pytest.approx(36079 * 1.01)
    a, b = run(method="reference", seed=5), run(method="optimization", seed=5)
    noise = [
        x.result.navigation.measurement.w_body - x.result.navigation.truth.w_body for x in (a, b)
    ]
    np.testing.assert_allclose(noise[0][:100], noise[1][:100], atol=1e-12)


def test_unimplemented_law_is_classified_and_saved(tmp_path, monkeypatch):
    from project3.zem_zev import ZEMZEVGuidance

    def unfinished(self, estimate):
        raise NotImplementedError("Injected unfinished law")

    monkeypatch.setattr(ZEMZEVGuidance, "update", unfinished)
    out = run_episode(EpisodeSpec("zem_zev"), t_max=0.2)
    assert out.outcome == "not_implemented", out.error
    write_episode(out, tmp_path)
    row = episode_row(tmp_path)
    assert row["outcome"] == "not_implemented" and not row["official_pass"]


def test_preflight_failure_is_classified_through_hydra(monkeypatch):
    from project3 import optimal_control

    def fail(*args, **kwargs):
        raise optimal_control.PlanningError("infeasible")

    monkeypatch.setattr(optimal_control, "solve_plan", fail)
    out = run_episode(EpisodeSpec("optimization"))
    assert out.outcome == "preflight_failed", out.error


@pytest.mark.parametrize(
    "kwargs",
    [
        {"truth_overrides": {"scenario.horizon.t_max": 40}},
        {"filter_overrides": {G + "gnss_dropout": 0.5}},
        {"sensor_overrides": {G + "gnss_gate_threshold": 16.8}},
        {"navigation": "identity", "sensor_overrides": {G + "gnss_dropout": 0.5}},
    ],
)
def test_specs_that_would_do_nothing_are_refused(kwargs):
    with pytest.raises(ValueError):
        EpisodeSpec("reference", **kwargs)


def test_typo_in_override_key_is_refused():
    with pytest.raises(ValueError, match="does not exist"):
        run_episode(EpisodeSpec("reference", truth_overrides={"plant.aero.linear.cdaa": 0.6}))


def test_files_and_metrics_agree_with_the_score(tmp_path):
    out = run_episode(EpisodeSpec("reference", "synthetic_eskf", 0))
    write_episode(out, tmp_path, full_logs=True)
    row = episode_row(tmp_path)
    assert row["position_error_m"] == pytest.approx(out.score["terminal_position_error_m"])
    assert row["speed_error_mps"] == pytest.approx(out.score["terminal_speed_error_mps"])
    assert row["fuel_used_kg"] == pytest.approx(out.score["fuel_used_kg"])
    assert row["official_pass"] == out.score["passed"]
    data = np.load(tmp_path / "series.npz")
    assert data["r"].shape == (len(data["t"]), 3) and data["nees"].shape == data["nav_t"].shape
    assert 500 < row["delta_v_mps"] < 800
    assert json.loads((tmp_path / "manifest.json").read_text())["spec"]["method"] == "reference"


def test_case_expansion_is_paired_and_reproducible():
    cases = load_cases()
    a, b = (expand(cases["E_mc"], m, 7) for m in ("zem_zev", "optimization"))
    assert a.truth_overrides == b.truth_overrides and a.sensor_overrides == b.sensor_overrides
    assert a == expand(cases["E_mc"], "zem_zev", 7)
    assert a != expand(cases["E_mc"], "zem_zev", 8)
    # Shared variables draw the same values in different cases.
    other = expand(cases["B_mc"], "zem_zev", 7)
    assert a.initial_position_offset_enu_m == other.initial_position_offset_enu_m


def test_wilson_interval():
    assert wilson(0, 10) == (0.0, pytest.approx(0.2775, abs=1e-4))
    assert wilson(5, 10) == (pytest.approx(0.2366, abs=1e-4), pytest.approx(0.7634, abs=1e-4))


def test_guidance_receives_navigation_estimate_never_truth(tmp_path):
    """Direct INT-2 proof: guidance inputs match ESKF estimate, not truth, at every tick."""
    out = run(seed=3, t_max=2.0)
    write_episode(out, tmp_path)
    data = np.load(tmp_path / "series.npz")
    nav_t = data["nav_t"]
    g_t = data["g_t"]
    idx = np.searchsorted(nav_t, g_t)
    # Every guidance tick aligns with a navigation epoch.
    np.testing.assert_allclose(nav_t[idx], g_t, atol=1e-9)
    np.testing.assert_allclose(data["g_est_r"], data["nav_est_r"][idx], atol=1e-9)
    np.testing.assert_allclose(data["g_est_v"], data["nav_est_v"][idx], atol=1e-9)
    # Estimate differs genuinely from truth under ESKF (proves truth is not leaking).
    diff_from_truth = np.linalg.norm(data["g_est_r"] - data["nav_truth_r"][idx], axis=1)
    assert float(diff_from_truth.max()) > 0.1


def test_attitude_estimation_error_logged(tmp_path):
    out_id = run(navigation="identity", seed=0, t_max=0.5)
    out_eskf = run(navigation="synthetic_eskf", seed=3, t_max=1.0)
    write_episode(out_id, tmp_path / "id")
    write_episode(out_eskf, tmp_path / "eskf")

    row_id = episode_row(tmp_path / "id")
    row_eskf = episode_row(tmp_path / "eskf")
    assert row_id["nav_attitude_rmse_deg"] == pytest.approx(0.0, abs=1e-6)
    assert row_eskf["nav_attitude_rmse_deg"] > 0.0
    assert row_eskf["nav_attitude_end_deg"] >= 0.0


def test_zem_zev_contract_self_activating(tmp_path):
    """ZEM/ZEV is implemented: exercise navigation input and repeatability."""
    spec = EpisodeSpec("zem_zev", "synthetic_eskf", 0, case_id="A_eskf")
    out1 = run_episode(spec, t_max=1.0)
    assert out1.outcome == "completed", out1.error
    out2 = run_episode(spec, t_max=1.0)
    assert np.array_equal(out1.result.r_ned, out2.result.r_ned)
    write_episode(out1, tmp_path / "ok")
    data = np.load(tmp_path / "ok" / "series.npz")
    idx = np.searchsorted(data["nav_t"], data["g_t"])
    np.testing.assert_allclose(data["g_est_r"], data["nav_est_r"][idx], atol=1e-9)
