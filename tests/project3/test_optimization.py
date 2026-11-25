"""Numerical-model, planner and guidance failure regressions."""

from dataclasses import replace
from unittest.mock import patch

import numpy as np
import pytest

from project3.contracts import Estimate
from project3.model import rk4_step
from project3.optimal_control import PlanningError, solve_plan
from project3.optimization import OptimizationGuidance
from project3.problem import load_config, make_problem
from project3.symbolic_model import make_step


@pytest.fixture
def law():
    guidance = OptimizationGuidance()
    guidance.initialize(make_problem(guidance.config))
    return guidance


@pytest.mark.parametrize(
    "height,velocity,force",
    [
        (4739.0, [-137.0, 2.0, -288.0], [200000.0, 10000.0, 550000.0]),
        (2000.0, [10.0, -5.0, -100.0], [-50000.0, 20000.0, 650000.0]),
        (10.0, [1.0, 1.0, -5.0], [1000.0, -1000.0, 600000.0]),
    ],
)
def test_symbolic_dynamics_match_independent_model(height, velocity, force):
    model = make_problem(load_config()).model
    state = [10.0, 20.0, height, *velocity, 33000.0]
    actual = np.asarray(make_step(model, 0.1)(state, force)).ravel()
    np.testing.assert_allclose(actual, rk4_step(state, force, 0.1, model), atol=1e-10)


def test_initial_plan_solves_and_passes_independent_rollout(law):
    plan = solve_plan(law.config, law.settings, law.problem.initial_estimate, law._seed())
    assert plan.diagnostics["solver_status"] in {"Solve_Succeeded", "Solved_To_Acceptable_Level"}
    assert plan.diagnostics["terminal_position_error_m"] < 0.05
    assert plan.diagnostics["terminal_speed_error_mps"] < 0.02
    assert plan.times[-1] == 33
    assert len(plan.forces) == 330
    assert plan.diagnostics["predicted_fuel_kg"] > 0


def test_startup_failure_never_executes_reference_seed(law):
    with patch("project3.optimal_control.solve_plan", side_effect=PlanningError("infeasible")):
        command = law.update(law.problem.initial_estimate)
    assert command.status == "solver_failed"
    assert law.plan is None
    assert command.diagnostics["reason"] == "infeasible"


def test_failed_replan_retains_failure_status_and_previous_plan(law):
    seed = law._seed()
    law.plan = seed
    state = replace(law.problem.initial_estimate, time_s=2.0)
    with patch("project3.optimal_control.solve_plan", side_effect=PlanningError("failed")):
        command = law.update(state)
    assert command.status == "fallback"
    assert law.plan is seed


def test_replanning_cadence_and_terminal_guard(law):
    seed = law._seed()
    seed.diagnostics = {"solver_status": "Solve_Succeeded"}
    with patch("project3.optimal_control.solve_plan", return_value=seed) as solve:
        for time in [0.0, 0.1, 1.9, 2.0, 2.1]:
            law.update(replace(law.problem.initial_estimate, time_s=time))
        assert solve.call_count == 2
        command = law.update(replace(law.problem.initial_estimate, time_s=33.0))
        assert command.status == "terminal"
        assert solve.call_count == 2


def test_late_planning_preserves_absolute_epoch(law):
    estimate = Estimate(33.0, (0, 0, 0), (0, 0, 0), 29000.0)
    with pytest.raises(PlanningError, match="guidance clock"):
        solve_plan(law.config, law.settings, estimate, law._seed())


def test_startup_failure_respects_retry_period(law):
    with patch("project3.optimal_control.solve_plan", side_effect=PlanningError("failed")) as solve:
        for time in [0.0, 0.1, 1.9, 2.0]:
            law.update(replace(law.problem.initial_estimate, time_s=time))
        assert solve.call_count == 2


def test_native_optimization_replans_and_reaches_fixed_epoch():
    from project3.native import run_native

    _, score, _, records, _ = run_native("optimization", "identity")
    assert score["passed"], score
    assert score["terminal_time_s"] == 33
    assert score["guidance_updates"] == 330
    assert score["optimization_solves"] > 1
    assert all(row["status"] == "ok" for row in records)
    assert score["optimization_settings_sha256"]
