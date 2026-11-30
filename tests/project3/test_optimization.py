"""Numerical-model, planner and guidance failure regressions."""

from dataclasses import replace
from unittest.mock import Mock, patch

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
    tail = round(law.settings["terminal_vertical_hold_s"] / 0.1)
    np.testing.assert_allclose(plan.forces[-tail:, :2], 0, atol=1e-6)
    angles = np.arctan2(plan.forces[:, :2], plan.forces[:, 2, None])
    np.testing.assert_allclose(angles[1], angles[0], atol=1e-7)
    maximum = np.radians(law.settings["planning_angular_acceleration_deg_s2"]) * 0.1**2
    assert np.max(np.abs(np.diff(angles, n=2, axis=0))) <= maximum + 1e-7


def test_preflight_failure_cannot_start_guidance(law):
    with patch("project3.optimal_control.solve_plan", side_effect=PlanningError("infeasible")):
        with pytest.raises(PlanningError, match="infeasible"):
            law.prepare()
    assert law.plan is None
    assert not law.prepared
    with pytest.raises(RuntimeError, match="prepare"):
        law.update(law.problem.initial_estimate)


def test_failed_replan_retains_failure_status_and_previous_plan(law):
    seed = law._seed()
    law.plan, law.prepared = seed, True
    law.planner = Mock()
    law.planner.solve.side_effect = PlanningError("failed")
    command = law.update(replace(law.problem.initial_estimate, time_s=2.0))
    assert command.status == "fallback"
    assert law.plan is seed


def test_replanning_cadence_and_terminal_guard(law):
    seed = law._seed()
    law.prepared, law.plan = True, seed
    law.planner = Mock()
    law.planner.solve.return_value = seed
    for time in [0.0, 0.1, 1.9, 2.0, 2.1, 28.0, 30.0, 32.9]:
        law.update(replace(law.problem.initial_estimate, time_s=time))
    assert law.planner.solve.call_count == 2
    command = law.update(replace(law.problem.initial_estimate, time_s=33.0))
    assert command.status == "terminal"
    assert law.planner.solve.call_count == 2


def test_late_planning_preserves_absolute_epoch(law):
    estimate = Estimate(33.0, (0, 0, 0), (0, 0, 0), 29000.0)
    with pytest.raises(PlanningError, match="guidance clock"):
        solve_plan(law.config, law.settings, estimate, law._seed())


def test_failed_replan_respects_retry_period(law):
    law.plan, law.prepared = law._seed(), True
    law.planner = Mock()
    law.planner.solve.side_effect = PlanningError("failed")
    for time in [0.0, 0.1, 1.9, 2.0]:
        law.update(replace(law.problem.initial_estimate, time_s=time))
    assert law.planner.solve.call_count == 2


def test_native_fixed_case_keeps_contact_and_strict_epoch_scoring():
    from project3.native import run_native

    _, score, _, records, _ = run_native("optimization", "identity")
    assert score["reference_terminal_time_s"] == 33
    assert score["contact_quality_passed"], score["native_contact"]
    tolerance = load_config()["evaluation"]["terminal_time_tolerance_s"]
    epoch_ok = abs(score["terminal_time_s"] - 33) <= tolerance
    assert score["checks"]["fixed_terminal_epoch"] == epoch_ok
    assert score["passed"] == all(score["checks"].values())
    assert all(
        value
        for name, value in score["checks"].items()
        if name not in {"guidance_status", "fixed_terminal_epoch", "no_early_contact"}
    ), score["checks"]
    assert score["guidance_deadline_misses"] == 0
    assert score["guidance_compute_max_s"] < 0.1
    assert score["guidance_preparation_time_s"] > 0
    assert score["optimization_solves"] > 1
    assert all(row["status"] in {"ok", "fallback"} for row in records)
    assert score["optimization_settings_sha256"]


@pytest.fixture(scope="module")
def prepared_law():
    guidance = OptimizationGuidance()
    guidance.initialize(make_problem(guidance.config))
    guidance.prepare()
    return guidance


def test_reduced_sensitivities_match_nonlinear_finite_differences(prepared_law):
    law = prepared_law
    initial = law.problem.initial_estimate
    _, forces, _, design, jacobian = law.planner._linearize(initial, law.plan)
    propagate, _ = law.planner.functions[len(forces)]
    state = np.r_[initial.position_enu_m, initial.velocity_enu_mps, initial.mass_kg]
    epsilon = 1e-6
    for column in [0, 1, 2, 15]:
        perturbation = law.problem.thrust_max_n * design[:, :, column] * epsilon
        plus = np.asarray(propagate(state, (forces + perturbation).T)).T
        minus = np.asarray(propagate(state, (forces - perturbation).T)).T
        np.testing.assert_allclose(
            (plus - minus) / (2 * epsilon), jacobian[:, :, column], atol=5e-5, rtol=1e-5
        )


def test_nonlinear_rejection_never_replaces_accepted_plan(prepared_law):
    law = prepared_law
    previous = law.plan
    with patch("project3.realtime.check_candidate", side_effect=ValueError("invalid trial")):
        with pytest.raises(PlanningError, match="Invalid nonlinear rollout"):
            law.planner.solve(law.problem.initial_estimate, previous)
    assert law.plan is previous


def test_qp_timeout_is_a_visible_planning_failure(prepared_law):
    law = prepared_law
    with patch("project3.realtime.clarabel.DefaultSolver") as solver:
        solver.return_value.solve.return_value.status = "MaxTime"
        with pytest.raises(PlanningError, match="MaxTime"):
            law.planner.solve(law.problem.initial_estimate, law.plan)


@pytest.mark.parametrize("step", [0.01, 0.005])
def test_native_validation_matches_independent_python_rollout(law, step):
    from project3.planning import check_candidate

    seed = law._seed()
    python_metrics, python_rows = check_candidate(
        law.config, law.problem.initial_estimate, seed.times, seed.forces, step_s=step
    )
    native_metrics, native_rows = check_candidate(
        law.config,
        law.problem.initial_estimate,
        seed.times,
        seed.forces,
        step_s=step,
        backend="native",
    )
    assert native_metrics["accepted"] == python_metrics["accepted"]
    assert native_metrics["checks"] == python_metrics["checks"]
    for field in (
        "terminal_position_error_m",
        "terminal_speed_error_mps",
        "fuel_used_kg",
        "common_bound_violation_n",
        "physical_bound_violation_n",
    ):
        assert native_metrics[field] == pytest.approx(python_metrics[field], abs=1e-6)
    np.testing.assert_allclose(native_rows, python_rows, atol=1e-6, rtol=1e-12)


def test_native_validation_preserves_ground_miss_and_engine_off_mass(law):
    from project3.planning import check_candidate

    state = Estimate(32.8, (0, 0, 1), (0, 0, -10), 36079.0)
    metrics, rows = check_candidate(
        law.config, state, [32.8, 32.9, 33.0], [(0, 0, 0)] * 2, backend="native"
    )
    assert not metrics["accepted"]
    assert not metrics["checks"]["above_ground"]
    assert rows[-1][3] < 0
    assert rows[-1][7] == 36079.0


def test_realtime_correction_rejects_off_grid_epoch(prepared_law):
    law = prepared_law
    estimate = replace(law.problem.initial_estimate, time_s=0.03)
    with pytest.raises(PlanningError, match="prepared guidance grid"):
        law.planner.solve(estimate, law.plan)
