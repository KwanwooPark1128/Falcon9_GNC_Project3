"""The contact window comes from sensors/physics, independently of landing outcomes."""

import copy
import json

import numpy as np
import pytest
from omegaconf import OmegaConf

from project3.contact_timing import ROOT, SETTINGS, derive_budget, validate_campaign
from project3.problem import load_config


def inputs():
    sensors = OmegaConf.to_container(
        OmegaConf.load(ROOT / "configs/gnc/navigation/synthetic_eskf.yaml")
    )
    settings = json.loads(SETTINGS.read_text(encoding="utf-8"))
    return load_config(), sensors, settings


def test_predeclared_budget_reproduces_common_tolerance():
    config, sensors, settings = inputs()
    original = copy.deepcopy(config)
    result = derive_budget(config, sensors, settings)
    assert result["recommended_tolerance_s"] == result["configured_tolerance_s"] == 0.25
    assert result["height_sigma_budget_m"] >= result["predicted_height_sigma_m"]
    assert result["vertical_speed_sigma_budget_mps"] >= result["predicted_vertical_speed_sigma_mps"]
    assert result["event_time_resolution_s"] == 0.001
    assert "clock_allowances_s" not in result
    assert config == original
    assert config["time"]["duration_s"] == 33


def test_nonlinear_time_budget_satisfies_zero_speed_error_equation():
    result = derive_budget(*inputs())
    t = result["uncertainty_time_s"]
    k = result["coverage_factor"]
    height = result["model_height_reserve_m"] + k * result["projected_sigma_at_root_m"]
    assert 0.5 * result["minimum_vertical_deceleration_mps2"] * t**2 == pytest.approx(height)


@pytest.mark.parametrize("channel", ["radar_sigma", "imu_accel_sigma"])
def test_worse_sensor_noise_cannot_tighten_the_budget(channel):
    config, sensors, settings = inputs()
    original = derive_budget(config, sensors, settings)
    sensors[channel] *= 2
    changed = derive_budget(config, sensors, settings)
    assert changed["unrounded_tolerance_s"] >= original["unrounded_tolerance_s"]
    assert changed["recommended_tolerance_s"] >= original["recommended_tolerance_s"]


def test_covariance_bias_prior_matches_the_actual_filter():
    from gnc.navigation.synthetic_eskf import SyntheticESKF

    _, sensors, settings = inputs()
    nav = SyntheticESKF()
    measurement = type(
        "Initial",
        (),
        dict(
            alignment_valid=True,
            gnss_valid=True,
            r_ned=np.zeros(3),
            v_ned=np.zeros(3),
            q_bn=np.array([1, 0, 0, 0]),
            t=0.0,
            accel_body=np.zeros(3),
            gyro_body=np.zeros(3),
        ),
    )()
    memory = nav._initialize(measurement)
    assert memory["P"][14, 14] == settings["accel_bias_prior_sigma_mps2"] ** 2
    assert memory["P"][0, 0] == sensors["gnss_pos_sigma"] ** 2


def test_full_filter_validation_detects_a_broken_uncertainty_assumption(tmp_path):
    budget = derive_budget(*inputs())
    score = dict(
        method="zem_zev",
        seed=0,
        navigation="synthetic_eskf",
        time_policy="fixed",
        contact_time_tolerance_s=0.25,
        terminal_time_s=33,
    )
    (tmp_path / "summary.json").write_text(json.dumps({"score": score}), encoding="utf-8")
    covariance = np.full((3, 6), 0.03**2)
    radar_times = np.arange(17, 33, 0.05)
    np.savez(
        tmp_path / "navigation.npz",
        measurement_t=radar_times,
        sensor_radar_valid=np.ones(len(radar_times), dtype=bool),
        sensor_gnss_valid=np.ones(len(radar_times), dtype=bool),
    )

    def write_series():
        np.savez(
            tmp_path / "series.npz",
            nav_t=[32, 32.5, 33],
            cov_diag=covariance,
            vertical_covariance=np.array([np.diag(row[[2, 5]]) for row in covariance]),
            t=np.array([32, 32.5, 33]),
            force=np.array([[0, 0, 600000]] * 3),
            nav_est_r=np.zeros((3, 3)),
            nav_truth_r=np.zeros((3, 3)),
            nav_est_v=np.zeros((3, 3)),
            nav_truth_v=np.zeros((3, 3)),
        )

    write_series()
    assert validate_campaign(tmp_path, budget)[0]["assumptions_met"]
    covariance[1, 2] = 0.13**2
    write_series()
    assert not validate_campaign(tmp_path, budget)[0]["assumptions_met"]
    assert budget["recommended_tolerance_s"] == 0.25
