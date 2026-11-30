"""Standard-library checks of the ZEM/ZEV law on the shared 3-DOF model."""

import math
import unittest
from dataclasses import replace

from project3.contracts import Estimate
from project3.model import rk4_step
from project3.problem import load_config, make_problem
from project3.zem_zev import ZEMZEVGuidance

D5_KEYS = {
    "tgo_s",
    "zem_e_m",
    "zem_n_m",
    "zem_u_m",
    "zev_e_mps",
    "zev_n_mps",
    "zev_u_mps",
    "raw_force_norm_n",
    "saturated_min",
    "saturated_max",
    "saturated_tilt",
}


def closed_loop(guidance, model, state, step_s=0.01):
    """Hold each 0.1 s command, integrate the truth model, return rows and commands."""
    problem = guidance.problem
    guidance.initialize(problem)
    period = guidance.config["comparison"]["guidance_period_s"]
    ticks = round(problem.terminal_time_s / period)
    substeps = round(period / step_s)
    rows, commands = [state], []
    for tick in range(ticks):
        estimate = Estimate(tick * period, state[:3], state[3:6], state[6])
        command = guidance.update(estimate)
        commands.append(command)
        for _ in range(substeps):
            state = rk4_step(state, command.thrust_enu_n, step_s, model)
            rows.append(state)
    return rows, commands


class ZEMZEVTest(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.problem = make_problem(self.config)
        self.guidance = ZEMZEVGuidance(self.config)
        self.guidance.initialize(self.problem)
        initial = self.problem.initial_estimate
        self.state = (*initial.position_enu_m, *initial.velocity_enu_mps, initial.mass_kg)

    def assert_lands(self, rows, commands, position_m=0.05, speed_mps=0.05):
        final = rows[-1]
        self.assertLess(math.dist(final[:3], self.problem.target_position_enu_m), position_m)
        self.assertLess(math.dist(final[3:6], self.problem.target_velocity_enu_mps), speed_mps)
        self.assertGreaterEqual(min(row[2] for row in rows), -0.01)
        self.assertLessEqual(max(row[5] for row in rows), 0.02)
        self.assertGreaterEqual(min(row[6] for row in rows), self.problem.model.minimum_mass_kg)
        for command in commands:
            force = command.thrust_enu_n
            magnitude = math.sqrt(sum(x * x for x in force))
            tilt = math.degrees(math.acos(force[2] / magnitude))
            self.assertLessEqual(tilt, self.guidance.command_tilt_deg + 1e-9)
            self.assertGreaterEqual(magnitude, self.problem.command_thrust_min_n - 1e-6)
            self.assertLessEqual(magnitude, self.problem.thrust_max_n + 1e-6)

    def test_nominal_case_lands_at_the_fixed_epoch(self):
        rows, commands = closed_loop(self.guidance, self.problem.model, self.state)
        self.assert_lands(rows, commands)
        self.assertTrue(all(c.status == "ok" for c in commands))

    def test_diagnostics_follow_the_agreed_names_and_types(self):
        command = self.guidance.update(self.problem.initial_estimate)
        self.assertLessEqual(D5_KEYS, set(command.diagnostics))
        for value in command.diagnostics.values():
            self.assertIsInstance(value, float | str)
        self.assertEqual(command.diagnostics["tgo_s"], self.problem.terminal_time_s)

    def test_terminal_epoch_disables_the_engine(self):
        late = Estimate(self.problem.terminal_time_s, (0, 0, 0), (0, 0, 0), 30000)
        command = self.guidance.update(late)
        self.assertEqual(command.status, "terminal")
        self.assertEqual(command.thrust_enu_n, (0, 0, 0))

    def test_gravity_is_compensated_once(self):
        model = replace(self.problem.model, drag_coefficient=0.0)
        problem = replace(self.problem, model=model)
        self.guidance.initialize(problem)
        # This isolated hover case starts upright, unlike the inclined landing case.
        self.guidance.config = {
            **self.config,
            "initial": {**self.config["initial"], "native_attitude_rpy_deg": [0, 90, 0]},
        }
        hover = Estimate(10, (0, 0, 0), (0, 0, 0), 30000)
        force = self.guidance.update(hover).thrust_enu_n
        weight = 30000 * model.gravity_mu_m3ps2 / model.gravity_radius_m**2
        # At rest on target the law only cancels gravity (above the engine floor here).
        self.assertAlmostEqual(force[2], max(weight, problem.command_thrust_min_n), delta=1)
        self.assertAlmostEqual(math.hypot(force[0], force[1]), 0, delta=1e-6)

    def test_drag_feedforward_is_required_for_the_nominal_case(self):
        self.guidance.settings = {**self.guidance.settings, "drag_compensation": False}
        rows, _ = closed_loop(self.guidance, self.problem.model, self.state)
        self.assertGreater(math.dist(rows[-1][3:6], (0, 0, 0)), 2)

    def test_unknown_model_and_initial_errors_are_absorbed(self):
        cases = {
            "drag +20%": (replace(self.problem.model, drag_coefficient=0.6), (0,) * 6),
            "Isp -1%": (
                replace(self.problem.model, vacuum_specific_impulse_s=311 * 0.99),
                (0,) * 6,
            ),
            "start +20 m E, -20 m U": (self.problem.model, (20, 0, -20, 0, 0, 0)),
            "start -2 m/s E, +2 m/s U": (self.problem.model, (0, 0, 0, -2, 0, 2)),
        }
        for name, (truth, offset) in cases.items():
            with self.subTest(name):
                state = tuple(x + dx for x, dx in zip(self.state, (*offset, 0), strict=True))
                rows, commands = closed_loop(self.guidance, truth, state)
                self.assert_lands(rows, commands, position_m=0.5, speed_mps=0.5)

    def test_overestimated_drag_reaches_the_thrust_floor_visibly(self):
        # Known limit: with 20% less true drag the law asks for less than the engine floor.
        truth = replace(self.problem.model, drag_coefficient=0.4)
        rows, commands = closed_loop(self.guidance, truth, self.state)
        self.assertTrue(any(c.diagnostics["saturated_min"] for c in commands))
        self.assertLess(math.dist(rows[-1][:3], (0, 0, 0)), 2)
        self.assertLess(math.dist(rows[-1][3:6], (0, 0, 0)), 2)


if __name__ == "__main__":
    unittest.main()
