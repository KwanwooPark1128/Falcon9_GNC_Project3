"""Terminal steering regressions independent of native landing scores."""

import math
import unittest
from dataclasses import replace

from project3.contracts import Estimate
from project3.engine import bounded_force, limit_force
from project3.horizontal_reference import HorizontalReference
from project3.problem import load_config, make_problem
from project3.zem_zev import ZEMZEVGuidance


class TerminalSteeringTest(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.problem = make_problem(self.config)

    def test_reference_preserves_initial_and_terminal_derivatives(self):
        initial = Estimate(2.0, (30, -20, 100), (-3, 2, -5), 30000)
        target_r, target_v = (4, 5, 0), (0.2, -0.1, 0)
        reference = HorizontalReference(
            initial, 33, 600000, (0, 0, 0), (0, 90, 0), target_r, target_v
        )
        start = reference.sample(2)
        end = reference.sample(33)
        for actual, expected in zip(start, ((30, -20), (-3, 2), (0, 0)), strict=True):
            for a, b in zip(actual, expected, strict=True):
                self.assertAlmostEqual(a, b, places=10)
        for actual, expected in zip(end, (target_r[:2], target_v[:2], (0, 0)), strict=True):
            for a, b in zip(actual, expected, strict=True):
                self.assertAlmostEqual(a, b, places=9)

    def test_thrust_floor_does_not_amplify_small_lateral_correction(self):
        force = bounded_force((1000, -2000, -1), self.problem, maximum_tilt_deg=25)
        self.assertEqual(force[:2], (1000, -2000))
        self.assertAlmostEqual(
            math.sqrt(sum(x * x for x in force)), self.problem.command_thrust_min_n, places=6
        )
        self.assertLess(math.degrees(math.atan2(math.hypot(*force[:2]), force[2])), 1)

    def test_force_projection_still_enforces_engine_and_cone(self):
        for request in ((0, 0, 0), (1e7, -1e7, -1e7), (1e7, 0, 1e7), (1, 2, 3)):
            with self.subTest(request=request):
                force = bounded_force(request, self.problem, maximum_tilt_deg=25)
                magnitude = math.sqrt(sum(x * x for x in force))
                self.assertGreaterEqual(magnitude, self.problem.command_thrust_min_n - 1e-6)
                self.assertLessEqual(magnitude, self.problem.thrust_max_n + 1e-6)
                self.assertLessEqual(
                    math.degrees(math.atan2(math.hypot(*force[:2]), force[2])), 25 + 1e-9
                )

    def test_diagnostics_include_maximum_reached_after_cone_limiting(self):
        _, flags = limit_force((600000, 0, 0), self.problem, maximum_tilt_deg=25)
        self.assertLess(flags["raw_force_norm_n"], self.problem.thrust_max_n)
        self.assertEqual(flags["saturated_max"], 1.0)
        self.assertEqual(flags["saturated_tilt"], 1.0)

    def test_late_horizontal_feedback_has_bounded_noise_gain(self):
        law = ZEMZEVGuidance(self.config)
        law.initialize(self.problem)
        law.update(self.problem.initial_estimate)
        near_ground = Estimate(32.9, (0, 0, 0.1), (0, 0, -1), 30000)
        a = law.update(near_ground)
        b = law.update(replace(near_ground, position_enu_m=(0.1, 0, 0.1)))
        tau = law.settings["minimum_tracking_horizon_s"]
        self.assertEqual(a.diagnostics["tracking_horizon_s"], tau)
        self.assertAlmostEqual(
            b.diagnostics["raw_force_e_n"] - a.diagnostics["raw_force_e_n"],
            -30000 * 6 * 0.1 / tau**2,
            places=7,
        )
