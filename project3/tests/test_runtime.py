"""Regressions for multirate guidance, force conventions, and common scoring."""

import unittest
from types import SimpleNamespace

from project3.contracts import GuidanceCommand
from project3.engine import legacy_lcvx_inputs
from project3.evaluation import evaluate_episode
from project3.model import atmosphere
from project3.problem import load_config, make_problem
from project3.team4_adapter import Team4GuidanceAdapter
from project3.verification import force_at


class RuntimeTest(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.problem = make_problem(self.config)

    def navigation(self, time):
        return SimpleNamespace(
            t=time, r_ned=(0, 1163, -4739), v_ned=(0, -137.078, 288.846), m=36079
        )

    def test_fast_and_duplicate_calls_hold_command_and_preserve_diagnostics(self):
        calls = []

        class Law:
            problem = self.problem

            def update(self, estimate):
                calls.append(estimate.time_s)
                return GuidanceCommand((0, 0, 600000), diagnostics={"solver": "ok"})

        adapter = Team4GuidanceAdapter(Law())
        memory = adapter.initial_memory()
        for time in [0, 0, 0.02, 0.04, 0.06, 0.08, 0.1, 0.1]:
            _, memory = adapter(self.navigation(time), time, memory)
        self.assertEqual(calls, [0, 0.1])
        self.assertEqual(len(memory["guidance_records"]), 2)
        self.assertEqual(memory["guidance_records"][0]["diagnostics"], {"solver": "ok"})
        self.assertGreaterEqual(memory["guidance_records"][0]["compute_time_s"], 0)

    def test_candidate_cannot_change_force_faster_than_the_runtime(self):
        from project3.planning import check_candidate

        with self.assertRaisesRegex(ValueError, "guidance command hold"):
            check_candidate(
                self.config, self.problem.initial_estimate, [0, 0.05, 33], [(0, 0, 600000)] * 2
            )
        with self.assertRaisesRegex(ValueError, "one force"):
            check_candidate(self.config, self.problem.initial_estimate, [33], [])

    def test_terminal_guard_never_calls_the_law(self):
        class Law:
            problem = self.problem

            def update(self, estimate):
                raise AssertionError("Solver called after terminal epoch")

        force, _ = Team4GuidanceAdapter(Law())(self.navigation(33), 33, {})
        self.assertEqual(force, (0, 0, 0))

    def test_legacy_solver_receives_vacuum_bounds_only_once(self):
        for time, height in [(0, 4739), (10, 2000), (32.9, 1)]:
            from dataclasses import replace

            state = replace(
                self.problem.initial_estimate, time_s=time, position_enu_m=(0, 0, height)
            )
            values = legacy_lcvx_inputs(self.problem, state)
            pressure, _ = atmosphere(height, self.problem.model)
            debit = pressure * self.problem.model.nozzle_exit_area_m2
            self.assertAlmostEqual(values["rho_min"] - debit, self.problem.command_thrust_min_n)
            self.assertAlmostEqual(values["rho_max"] - debit, self.problem.thrust_max_n)
            self.assertAlmostEqual(values["tf"], 33 - time)
            self.assertEqual(values["m_dry"], 25800)

    def test_zero_order_hold_does_not_interpolate_force(self):
        profile = {
            "interpolation": "zero_order_hold",
            "times_s": [0, 0.1, 0.2],
            "forces_enu_n": [[1, 2, 3], [4, 5, 6]],
        }
        self.assertEqual(force_at(profile, 0.099), (1, 2, 3))
        self.assertEqual(force_at(profile, 0.1), (4, 5, 6))

    def rows(self, end_time=33, final_mass=29000):
        start = self.problem.initial_estimate
        return [
            (0, *start.position_enu_m, *start.velocity_enu_mps, start.mass_kg, 0, 0, 600000),
            (end_time, 0, 0, 0, 0, 0, 0, final_mass, 0, 0, 600000),
        ]

    def contact(self, **changes):
        return {
            "classification": "soft",
            "legacy_success": True,
            "position_error_m": 0.0,
            "speed_mps": 0.0,
            "sink_mps": 0.0,
            "horizontal_speed_mps": 0.0,
            "tilt_deg": 0.0,
            "rate_radps": 0.0,
            **changes,
        }

    def test_early_native_soft_contact_does_not_satisfy_fixed_time(self):
        result = evaluate_episode(
            self.config,
            self.rows(end_time=31),
            [{"status": "ok", "compute_time_s": 0.001}],
            native_contact=self.contact(),
        )
        self.assertFalse(result["passed"])
        self.assertFalse(result["checks"]["fixed_terminal_epoch"])

    def test_failed_solver_is_reported_even_if_fallback_reaches_target(self):
        result = evaluate_episode(
            self.config, self.rows(), [{"status": "infeasible", "compute_time_s": 0.2}]
        )
        self.assertFalse(result["passed"])
        self.assertFalse(result["checks"]["guidance_status"])
        self.assertEqual(result["guidance_deadline_misses"], 1)

    def test_contact_window_is_inclusive_and_rejects_outside_contacts(self):
        tolerance = self.config["evaluation"]["terminal_time_tolerance_s"]
        self.assertEqual(tolerance, 0.25)
        for offset, expected in [
            (-tolerance, True),
            (tolerance, True),
            (-tolerance - 1e-6, False),
            (tolerance + 1e-6, False),
        ]:
            with self.subTest(offset=offset):
                score = evaluate_episode(
                    self.config,
                    self.rows(end_time=33 + offset),
                    [{"status": "ok", "compute_time_s": 0.001}],
                    native_contact=self.contact(),
                )
                self.assertEqual(score["checks"]["fixed_terminal_epoch"], expected)
                self.assertEqual(score["passed"], expected)
                self.assertEqual(score["contact_time_tolerance_s"], tolerance)

    def test_deadline_miss_fails_even_with_successful_targeting(self):
        result = evaluate_episode(
            self.config, self.rows(), [{"status": "ok", "compute_time_s": 0.101}]
        )
        self.assertFalse(result["passed"])
        self.assertFalse(result["checks"]["guidance_deadline"])

    def test_main_engine_cannot_spend_reserved_rcs_gas(self):
        result = evaluate_episode(
            self.config, self.rows(final_mass=25700), [{"status": "ok", "compute_time_s": 0.001}]
        )
        self.assertFalse(result["checks"]["dry_mass"])

    def test_nonlinear_candidate_checker_accepts_saved_held_controls(self):
        import json

        from project3.planning import check_candidate
        from project3.verification import ARTIFACTS

        profile = json.loads((ARTIFACTS / "reference_controls.json").read_text())
        result, _ = check_candidate(
            self.config, self.problem.initial_estimate, profile["times_s"], profile["forces_enu_n"]
        )
        self.assertTrue(result["accepted"], result)
        forces = [list(value) for value in profile["forces_enu_n"]]
        forces[0] = [0, 0, 0]
        result, _ = check_candidate(
            self.config, self.problem.initial_estimate, profile["times_s"], forces
        )
        self.assertFalse(result["accepted"])
        self.assertFalse(result["checks"]["common_thrust_bounds"])

    def test_matched_nominal_target_and_reserve_pass(self):
        result = evaluate_episode(
            self.config,
            self.rows(),
            [{"status": "ok", "compute_time_s": 0.001}],
            native_contact=self.contact(),
        )
        self.assertTrue(result["passed"], result)

    def test_targeting_above_ground_is_not_a_landing(self):
        rows = self.rows()
        rows[-1] = (33, 0, 0, 0.001, 0, 0, 0, 29000, 0, 0, 600000)
        result = evaluate_episode(
            self.config,
            rows,
            [{"status": "ok", "compute_time_s": 0.001}],
            native_contact=self.contact(),
        )
        self.assertTrue(result["targeting_passed"])
        self.assertFalse(result["checks"]["ground_contact"])
        self.assertFalse(result["passed"])

    def test_contact_pose_and_component_speeds_are_required(self):
        for field, value, check in [
            ("tilt_deg", 9.65, "touchdown_upright"),
            ("rate_radps", 0.11, "touchdown_angular_rate"),
            ("horizontal_speed_mps", 1.1, "touchdown_horizontal_speed"),
            ("sink_mps", 2.1, "touchdown_sink"),
            ("tilt_deg", float("nan"), "touchdown_upright"),
        ]:
            with self.subTest(field=field, value=value):
                result = evaluate_episode(
                    self.config,
                    self.rows(),
                    [{"status": "ok", "compute_time_s": 0.001}],
                    native_contact=self.contact(**{field: value}),
                )
                self.assertFalse(result["checks"][check])
                self.assertFalse(result["passed"])


if __name__ == "__main__":
    unittest.main()
