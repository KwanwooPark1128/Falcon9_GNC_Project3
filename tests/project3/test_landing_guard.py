"""Fixed-time coast protection must preserve strict contact scoring."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from core.frames import quat_from_euler
from project3.contracts import Estimate, GuidanceCommand
from project3.evaluation import evaluate_episode
from project3.landing_guard import LandingGuard
from project3.native import compose_native_config
from project3.problem import load_config, make_problem
from project3.team4_adapter import Team4GuidanceAdapter


@pytest.fixture
def setup():
    problem = make_problem(load_config())
    guard = LandingGuard(problem, 0.1)
    estimate = Estimate(32.9, (0, 0, 0.02), (0, 0, -0.25), 30000)
    measurement = SimpleNamespace(q_bn=quat_from_euler(0, np.pi / 2, 0), w_body=(0, 0, 0))
    command = GuidanceCommand((0, 0, 600000))
    return guard, estimate, measurement, command


def test_safe_near_rest_cutoff_uses_estimates(setup):
    guard, estimate, measurement, command = setup
    result = guard.apply(command, estimate, measurement)
    assert result.thrust_enu_n == (0, 0, 0)
    assert result.cutoff_time_s == 32.9
    assert result.diagnostics["coast_impact_bound_mps"] < 2
    assert command.thrust_enu_n == (0, 0, 600000)


def test_feasible_throttle_reduction_does_not_cut_the_engine(setup):
    guard, _, measurement, _ = setup
    estimate = Estimate(32.9, (0, 0, 0.04), (0, 0, -0.81), 29400)
    command = GuidanceCommand((0, 0, 527000))
    result = guard.apply(command, estimate, measurement)
    assert guard.problem.command_thrust_min_n <= result.thrust_enu_n[2] <= 527000
    assert result.cutoff_time_s is None
    assert result.diagnostics["phase"] == "fixed_terminal_throttle_cap"
    assert guard._next_vertical_speed(estimate, result.thrust_enu_n[2], 0.1) <= 0


@pytest.mark.parametrize(
    "change",
    [
        {"time_s": 30},
        {"position_enu_m": (0, 0, 3)},
        {"velocity_enu_mps": (1.1, 0, -0.25)},
        {"velocity_std_enu_mps": (0, 0, 1)},
    ],
)
def test_guard_keeps_engine_on_without_a_safe_coast(setup, change):
    guard, estimate, measurement, command = setup
    assert guard.apply(command, replace(estimate, **change), measurement) is command


def test_guard_requires_upright_slow_rotation(setup):
    guard, estimate, measurement, command = setup
    measurement.q_bn = quat_from_euler(0, np.radians(83), 0)
    assert guard.apply(command, estimate, measurement) is command
    measurement.q_bn = quat_from_euler(0, np.pi / 2, 0)
    measurement.w_body = (0, 0.2, 0)
    assert guard.apply(command, estimate, measurement) is command


def test_adapter_latches_cutoff_without_calling_law_again(setup):
    guard, _, measurement, command = setup
    calls = []

    class Law:
        problem = guard.problem

        def update(self, estimate):
            calls.append(estimate.time_s)
            return command

    measurement.r_ned, measurement.v_ned, measurement.m = (0, 0, -0.02), (0, 0, 0.25), 30000
    adapter = Team4GuidanceAdapter(Law(), landing_guard=guard)
    memory = adapter.initial_memory()
    for t in (32.9, 32.92, 33.0):
        measurement.t = t
        force, memory = adapter(measurement, t, memory)
        assert force == (0, 0, 0)
    assert calls == [32.9]
    assert memory["project3_cache"]["command"]["cutoff_time_s"] == 32.9


def test_observation_window_does_not_retime_the_problem():
    cfg = compose_native_config("zem_zev", "synthetic_eskf")
    assert cfg.scenario.horizon.t_max == 34
    assert make_problem(load_config()).terminal_time_s == 33


@pytest.mark.parametrize("method", ["zem_zev", "optimization"])
def test_perfect_navigation_final_hold_meets_nominal_height_reserve(method):
    from dataclasses import asdict

    from _rlv_sim_native import rollout_point_mass

    from project3.native import run_native

    config = load_config()
    _, score, _, records, _ = run_native(method, "identity")
    assert score["contact_quality_passed"]
    last = records[-1]
    estimate = last["estimate"]
    force = last["limited_force_enu_n"]
    rows = rollout_point_mass(
        asdict(make_problem(config).model),
        [*estimate["position_enu_m"], *estimate["velocity_enu_mps"], estimate["mass_kg"]],
        [estimate["time_s"], config["time"]["duration_s"]],
        [force],
        config["comparison"]["plant_step_s"],
    )
    assert abs(rows[-1, 3]) <= config["reference_numerics"]["ground_tolerance_m"]


def test_fixed_coast_remains_a_timing_failure_and_requires_real_shutdown():
    config = load_config()
    config["evaluation"]["terminal_time_tolerance_s"] = 0.01
    initial = make_problem(config).initial_estimate
    config["time"]["commanded_cutoff_time_s"] = 32.9
    rows = [
        (0, *initial.position_enu_m, *initial.velocity_enu_mps, initial.mass_kg, 0, 0, 600000),
        (32.9, 0, 0, 0.02, 0, 0, -0.25, 30000, 0, 0, 0),
        (33.04, 0, 0, 0, 0, 0, -0.5, 30000, 0, 0, 0),
    ]
    contact = dict(
        classification="soft",
        position_error_m=0,
        speed_mps=0.5,
        sink_mps=0.5,
        horizontal_speed_mps=0,
        tilt_deg=0,
        rate_radps=0,
    )
    records = [{"status": "ok", "compute_time_s": 0.001}]
    score = evaluate_episode(config, rows, records, native_contact=contact)
    assert score["contact_quality_passed"]
    assert score["checks"]["common_thrust_bounds"]
    assert score["checks"]["engine_cutoff"]
    assert not score["checks"]["fixed_terminal_epoch"]
    assert not score["passed"]
    rows[-1] = (*rows[-1][:8], 0, 0, 600000)
    assert not evaluate_episode(config, rows, records, native_contact=contact)["checks"][
        "engine_cutoff"
    ]
    config["time"].pop("commanded_cutoff_time_s")
    assert not evaluate_episode(config, rows, records, native_contact=contact)["checks"][
        "common_thrust_bounds"
    ]
