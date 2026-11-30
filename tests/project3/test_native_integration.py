"""Execute real C++ plant, Python control, and Team 4 navigation interfaces."""

import numpy as np
import pytest

from core.frames import dcm_from_quat
from core.interfaces import ActuatorCommand
from plant.dynamics import build_plant, ic_from_scenario
from project3.frames import ned_to_enu
from project3.model import derivative
from project3.native import compose_native_config, run_native
from project3.problem import load_config, make_problem
from sim.run import run_configured


def test_pointing_limiter_keeps_force_and_attitude_consistent_on_fast_ticks():
    from math import radians
    from types import SimpleNamespace

    from gnc.guidance.base import upright_quat
    from project3.contracts import GuidanceCommand
    from project3.team4_adapter import Team4GuidanceAdapter

    class Law:
        def update(self, estimate):
            return GuidanceCommand((200000, 0, 600000))

    adapter = Team4GuidanceAdapter(
        Law(),
        native_phase=0,
        active_engines=np.ones(1),
        tilt_max_rad=radians(30),
        pointing_rate_rad_s=radians(2),
    )
    memory = adapter.initial_memory()
    for time in [0, 0.02, 0.1, 0.12]:
        estimate = SimpleNamespace(
            t=time,
            r_ned=np.array([0, 0, -10]),
            v_ned=np.zeros(3),
            m=30000,
            q_bn=upright_quat(),
        )
        command, memory = adapter(estimate, time, memory)
        direction = command.thrust_vector / np.linalg.norm(command.thrust_vector)
        np.testing.assert_allclose(direction, dcm_from_quat(command.q_ref)[:, 0], atol=1e-12)
    record = memory["guidance_records"][-1]
    assert record["requested_force_enu_n"] != record["limited_force_enu_n"]


@pytest.mark.parametrize("height", [0, 2000, 4739])
def test_matched_native_acceleration_mass_flow_and_pressure(height):
    config = load_config()
    problem = make_problem(config)
    cfg = compose_native_config("reference", "identity")
    bundle = build_plant(cfg)
    state = bundle.make_initial_state(ic_from_scenario(cfg.scenario, 0)).replace(
        r_ned=np.array([10.0, 20.0, -float(height)]),
        v_ned=np.array([20.0, -100.0, 150.0]),
        m=np.asarray(34000.0),
        throttle_act=np.array([0.75]),
    )
    command = ActuatorCommand(np.array([0.75]), np.zeros((1, 2)), np.zeros(4), np.zeros(3))
    rate, aux = bundle.native.rhs(state, command, np.zeros(3))
    force_ned = dcm_from_quat(state.q_bn) @ aux["T_body"]
    expected = derivative(
        (*ned_to_enu(state.r_ned), *ned_to_enu(state.v_ned), float(state.m)),
        ned_to_enu(force_ned),
        problem.model,
    )
    np.testing.assert_allclose(ned_to_enu(rate[2]), expected[3:6], atol=1e-10, rtol=1e-11)
    assert rate[5] == pytest.approx(expected[6], abs=1e-10)
    from gnc.build import default_nominal

    nominal = default_nominal(bundle.params, cfg.gnc.allocation, "ussa_poly")
    assert nominal["pressure_at_altitude"](height) == pytest.approx(
        bundle.native.environment_diagnostics(height)["pressure"],
        abs=1e-8,
    )
    assert aux["main_propellant"] == pytest.approx(34000 - 25600 - 200)


def test_full_native_reference_respects_clock_constraints_and_fixed_epoch():
    _, score, rows, records, _ = run_native("reference", "identity")
    assert score["targeting_passed"], score
    np.testing.assert_allclose([row["time_s"] for row in records], np.arange(330) * 0.1, atol=1e-10)
    assert rows[-1][0] == 33
    assert len(records) == 330
    assert records[0]["diagnostics"]["purpose"].startswith("integration fixture")
    assert "legacy_success" in score["native_contact"]


def test_synthetic_navigation_is_in_the_real_native_loop():
    cfg = compose_native_config("reference", "synthetic_eskf")
    cfg.scenario.horizon.t_max = 1.0  # Interface smoke, not a terminal performance test.
    _, result = run_configured(cfg)
    history = result.navigation
    assert history is not None
    assert np.max(np.abs(history.estimate.r_ned - history.truth.r_ned)) > 0
    records = result.aux["guidance_records"]
    np.testing.assert_allclose([row["time_s"] for row in records], np.arange(10) * 0.1)
    for row in records:
        index = np.argmin(abs(history.estimate.t - row["time_s"]))
        np.testing.assert_allclose(
            row["estimate"]["position_enu_m"],
            ned_to_enu(history.estimate.r_ned[index]),
        )
        assert "compute_time_s" in row


def test_project3_replay_preserves_recorded_pose_and_contact_status(tmp_path):
    import json

    from project3.replay import export_replay

    cfg = compose_native_config("reference", "identity")
    cfg.scenario.horizon.t_max = 0.2
    _, result = run_configured(cfg)
    path = tmp_path / "replay.json"
    result.success = True  # A legacy contact flag cannot override the common Project 3 score.
    export_replay(cfg, result, {"passed": False}, path)
    replay = json.loads(path.read_text())
    assert replay["meta"]["scene"]["kind"] == "land"
    assert replay["meta"]["scene"]["launch_position"] is None
    assert replay["meta"]["project3"]["score"]["passed"] is False
    assert replay["meta"]["project3"]["time_policy"] == "fixed"
    assert replay["meta"]["kpi"]["success"] is False
    assert replay["meta"]["kpi"]["native_contact_success"] is True
    np.testing.assert_allclose(replay["frames"][0]["p"], [0, 4739, 1163])
    assert replay["frames"][-1]["t"] == 0.2
    assert np.linalg.norm(replay["frames"][0]["q"]) == pytest.approx(1)
