"""Regressions for terminal steering, cutoff events and separate time policies."""

from dataclasses import replace
from unittest.mock import Mock

import numpy as np
import pytest

from project3.contracts import Estimate
from project3.evaluation import evaluate_episode
from project3.optimal_control import Plan
from project3.optimization import OptimizationGuidance
from project3.problem import load_config, make_problem, planning_config
from project3.terminal import TerminalShooting
from project3.time_selection import resolve_case


@pytest.fixture
def optimized():
    config = load_config()
    config["time"].update(policy="optimized", duration_s=30.4, reference_duration_s=33)
    return config, OptimizationGuidance(config).settings


def vertical_plan():
    times = np.arange(0, 40.1, 0.1)
    forces = np.tile([0.0, 0.0, 600000.0], (len(times) - 1, 1))
    rows = np.zeros((len(times), 11))
    rows[:, 0], rows[:, 7], rows[:, 10] = times, 29600, 600000
    return Plan(times, forces, rows, {})


def test_near_rest_cutoff_does_not_require_confident_descent(optimized):
    config, settings = optimized
    terminal = TerminalShooting(planning_config(config, settings), settings)
    estimate = Estimate(
        30,
        (0, 0, 0.06),
        (0, 0, 0),
        29600,
        position_std_enu_m=(0.2, 0.2, 0.063),
        velocity_std_enu_mps=(0.04, 0.04, 0.018),
    )
    force, _ = terminal.solve(estimate, vertical_plan(), (0, 0, 530000))
    assert terminal.cutoff_time_s == estimate.time_s
    assert force == (0, 0, 0)
    assert terminal.failure is None


def test_vertical_feedback_cannot_amplify_small_lateral_steering(optimized):
    config, settings = optimized
    terminal = TerminalShooting(planning_config(config, settings), settings)
    estimate = Estimate(30, (0, 0, 10), (0, 0, -10), 29600)
    force, _ = terminal.solve(estimate, vertical_plan(), (1000, -1000, -1e6))
    tilt = np.degrees(np.arctan2(np.linalg.norm(force[:2]), force[2]))
    assert tilt < 0.2
    assert terminal.cutoff_time_s is None
    assert terminal.problem.command_thrust_min_n <= np.linalg.norm(force)


def test_unsafe_ascent_cuts_thrust_with_visible_failure(optimized):
    config, settings = optimized
    terminal = TerminalShooting(planning_config(config, settings), settings)
    force, diagnostics = terminal.solve(
        Estimate(30, (0, 0, 5), (0, 0, 0.2), 29600), vertical_plan(), (0, 0, 530000)
    )
    assert force == (0, 0, 0)
    assert terminal.cutoff_time_s == 30
    assert diagnostics["terminal_failure"]


def test_cutoff_latch_cannot_be_postponed(optimized):
    config, settings = optimized
    terminal = TerminalShooting(planning_config(config, settings), settings)
    terminal.cutoff_time_s = 29.9
    force, _ = terminal.solve(
        Estimate(30, (0, 0, 10), (0, 0, -10), 29600), vertical_plan(), (0, 0, 530000)
    )
    assert terminal.cutoff_time_s == 29.9
    assert force == (0, 0, 0)


def test_retiming_recomputes_remaining_before_phase_transition(optimized):
    config, _ = optimized
    config["time"]["duration_s"] = 30
    law = OptimizationGuidance(config)
    law.initialize(make_problem(config))
    plan = vertical_plan()
    plan = Plan(plan.times[:303], plan.forces[:302], plan.rollout[:303], {})
    law.plan, law.prepared = plan, True
    law.planner = Mock()
    law.planner.solve.return_value = plan
    law.terminal_controller = Mock()
    law.update(replace(law.problem.initial_estimate, time_s=24))
    assert law.problem.time_to_go_s(
        replace(law.problem.initial_estimate, time_s=24)
    ) == pytest.approx(6.2)
    law.terminal_controller.solve.assert_not_called()


def scored_coast(config):
    config["time"]["commanded_cutoff_time_s"] = 31.2
    initial = make_problem(config).initial_estimate
    rows = [
        (0, *initial.position_enu_m, *initial.velocity_enu_mps, initial.mass_kg, 0, 0, 600000),
        (31.22, 0, 0, 0.002, 0, 0, -0.2, 29600, 0, 0, 0),
        (31.229, 0, 0, 0, 0, 0, -0.2, 29600, 0, 0, 0),
    ]
    contact = dict(
        classification="soft",
        position_error_m=0,
        speed_mps=0.2,
        sink_mps=0.2,
        horizontal_speed_mps=0,
        tilt_deg=0,
        rate_radps=0,
    )
    records = [{"time_s": 31.22, "status": "terminal", "compute_time_s": 0.001}]
    return rows, records, contact


def test_contact_and_33_second_comparison_remain_separate(optimized):
    config, _ = optimized
    rows, records, contact = scored_coast(config)
    score = evaluate_episode(config, rows, records, native_contact=contact)
    assert score["passed"]
    assert not score["fixed_epoch_comparison"]["fixed_terminal_epoch"]
    assert score["terminal_time_error_s"] == pytest.approx(31.229 - 33)
    assert score["coast_duration_s"] == pytest.approx(0.029)
    config["time"]["commanded_cutoff_time_s"] = None
    score = evaluate_episode(config, rows, records, native_contact=contact)
    assert not score["passed"]
    assert not score["checks"]["engine_cutoff"]


def test_engine_off_before_authorized_cutoff_is_rejected(optimized):
    config, _ = optimized
    rows, records, contact = scored_coast(config)
    rows.insert(1, (31.1, 0, 0, 1, 0, 0, -0.2, 29600, 0, 0, 0))
    score = evaluate_episode(config, rows, records, native_contact=contact)
    assert not score["checks"]["common_thrust_bounds"]


def test_fixed_flag_cannot_silently_run_an_optimized_case(optimized, tmp_path):
    import json

    config, _ = optimized
    path = tmp_path / "optimized.json"
    path.write_text(json.dumps(config), encoding="utf-8")
    with pytest.raises(ValueError, match="original comparison config"):
        resolve_case(path, "fixed")


def test_scheduled_cutoff_executes_between_guidance_ticks_without_restart():
    from types import SimpleNamespace

    from project3.contracts import GuidanceCommand
    from project3.team4_adapter import Team4GuidanceAdapter

    law = Mock()
    law.config = {"time": {"policy": "optimized"}}
    law.update.return_value = GuidanceCommand((0, 0, 530000), cutoff_time_s=0.06)
    adapter = Team4GuidanceAdapter(law)
    memory = adapter.initial_memory()
    for time in [0, 0.02, 0.04, 0.06, 0.08, 0.1, 0.12]:
        estimate = SimpleNamespace(t=time, r_ned=(0, 0, -10), v_ned=(0, 0, 1), m=29600)
        force, memory = adapter(estimate, time, memory)
        assert force == ((0, 0, -530000) if time < 0.06 else (0, 0, 0))
    assert law.update.call_count == 1
    assert memory["project3_cache"]["command"]["cutoff_time_s"] == 0.06
