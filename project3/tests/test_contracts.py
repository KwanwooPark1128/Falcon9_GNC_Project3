import json
import math
import unittest
from dataclasses import FrozenInstanceError, replace
from types import SimpleNamespace

from project3.contracts import Estimate, GuidanceCommand, LandingProblem
from project3.frames import enu_to_ned, ned_to_enu
from project3.model import atmosphere, derivative, physical_thrust_bounds, rk4_step
from project3.problem import data_digest, load_config, make_problem
from project3.team4_adapter import Team4GuidanceAdapter, build
from project3.team4_config import common_overrides
from project3.verification import audit, replay


class ContractsTest(unittest.TestCase):
    def problem(self):
        return LandingProblem(
            Estimate(0, (0, 0, 1), (0, 0, -1), 10),
            5,
            (0, 0, 0),
            (0, 0, 0),
            (0, 0, -9.8),
            0,
            200,
            ("test_fixture",),
        )

    def test_input_is_copied_and_frozen(self):
        position = [1, 2, 3]
        estimate = Estimate(0, position, (0, 0, 0), 10)
        position[0] = 99
        self.assertEqual(estimate.position_enu_m, (1, 2, 3))
        with self.assertRaises(FrozenInstanceError):
            estimate.mass_kg = 20

    def test_invalid_estimates_are_rejected(self):
        for bad in ((math.nan, 0, 0), (1, 2), (math.inf, 0, 0)):
            with self.assertRaises(ValueError):
                Estimate(0, bad, (0, 0, 0), 10)
        with self.assertRaises(ValueError):
            Estimate(0, (0, 0, 0), (0, 0, 0), 0)
        with self.assertRaises(ValueError):
            Estimate(-1, (0, 0, 0), (0, 0, 0), 1)

    def test_absolute_clock_preserves_overrun(self):
        problem = self.problem()
        self.assertEqual(problem.time_to_go_s(Estimate(2, (0, 0, 0), (0, 0, 0), 10)), 3)
        self.assertEqual(problem.time_to_go_s(Estimate(6, (0, 0, 0), (0, 0, 0), 10)), -1)

    def test_source_is_required(self):
        problem = self.problem()
        with self.assertRaises(ValueError):
            replace(problem, source_ids=())

    def test_frames_map_axes_and_preserve_handedness(self):
        self.assertEqual(ned_to_enu((1, 0, 0)), (0, 1, 0))
        self.assertEqual(ned_to_enu((0, 1, 0)), (1, 0, 0))
        self.assertEqual(ned_to_enu((0, 0, 1)), (0, 0, -1))
        self.assertEqual(enu_to_ned(ned_to_enu((1, 2, 3))), (1, 2, 3))

        def cross(a, b):
            return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

        a, b = (1, 2, 3), (4, -2, 1)
        self.assertEqual(ned_to_enu(cross(a, b)), cross(ned_to_enu(a), ned_to_enu(b)))

    def test_adapter_reads_navigation_and_checks_clock(self):
        navigation = SimpleNamespace(t=2, r_ned=(1, 2, -3), v_ned=(4, 5, -6), m=10)
        seen = []

        class Law:
            def update(self, estimate):
                seen.append(estimate)
                return GuidanceCommand((100, 200, 300))

        adapter = Team4GuidanceAdapter(Law())
        force, memory = adapter(navigation, 2, {"tag": 1})
        self.assertEqual(force, (200, 100, -300))
        self.assertEqual(seen[0].position_enu_m, (2, 1, 3))
        self.assertEqual(memory["tag"], 1)
        self.assertEqual(len(memory["guidance_records"]), 1)
        with self.assertRaises(ValueError):
            adapter(navigation, 3, {})

    def test_force_is_not_silently_saturated(self):
        self.assertEqual(GuidanceCommand((1e9, 0, 0)).thrust_enu_n, (1e9, 0, 0))

    def test_json_digest_ignores_platform_line_endings(self):
        self.assertEqual(
            data_digest(json.loads('{\n"a": 1\n}')), data_digest(json.loads('{\r\n"a": 1\r\n}'))
        )


class CommonCaseTest(unittest.TestCase):
    def test_source_snapshot_and_event_interval(self):
        result = audit()
        self.assertTrue(all(result["source_snapshot_matches"].values()))
        self.assertTrue(result["source_geometry_matches"])
        config = load_config()
        self.assertEqual(
            config["time"]["duration_s"],
            config["time"]["source_end_epoch_s"] - config["time"]["source_start_epoch_s"],
        )
        self.assertFalse(result["duration_is_published_fuel_optimum"])

    def test_powered_case_rejects_zero_floor(self):
        config = load_config()
        config["model"]["sea_level_thrust_min_n"] = 0
        with self.assertRaisesRegex(ValueError, "positive thrust floor"):
            make_problem(config)

    def test_common_envelope_fits_physical_engine_throughout_corridor(self):
        config = load_config()
        problem = make_problem(config)
        self.assertGreater(problem.thrust_min_n, 480000)
        for altitude in range(0, 4740, 10):
            low, high = physical_thrust_bounds(altitude, problem.model)
            self.assertGreaterEqual(problem.thrust_min_n + 1e-6, low)
            self.assertLessEqual(problem.thrust_max_n, high + 1e-6)

    def test_native_mapping_reproduces_official_sea_level_anchors(self):
        config = load_config()
        values = common_overrides(config)
        engine = "plant.vehicle.engines."
        vacuum = values[engine + "thrust_vac"]
        pressure_loss = (
            config["model"]["sea_level_pressure_pa"] * config["model"]["nozzle_exit_area_m2"]
        )
        self.assertAlmostEqual(vacuum - pressure_loss, config["model"]["sea_level_thrust_max_n"])
        self.assertAlmostEqual(
            vacuum * values[engine + "throttle_min"] - pressure_loss,
            config["model"]["sea_level_thrust_min_n"],
        )
        self.assertEqual(values["scenario.ic.r_ned"], [0, 1163, -4739])

    def test_both_native_factories_receive_the_same_problem(self):
        problems = []
        for method in ("zem_zev", "optimization"):
            adapter = build(SimpleNamespace(cfg=SimpleNamespace(project3_method=method)))
            problems.append(adapter.guidance.problem)
            self.assertEqual(adapter.guidance.config, load_config())
            if method == "zem_zev":
                with self.assertRaises(NotImplementedError):
                    adapter.guidance.update(problems[-1].initial_estimate)
        self.assertEqual(problems[0], problems[1])

    def test_saved_reference_passes_independent_replay(self):
        result = replay()
        self.assertTrue(result["passed"], result)
        self.assertLess(result["terminal_position_error_m"], 0.05)
        self.assertLess(result["terminal_speed_error_mps"], 0.02)


class DynamicsTest(unittest.TestCase):
    def model(self):
        return make_problem(load_config()).model

    def propagate(self, state, force, model, duration=2, step=0.01):
        for _ in range(round(duration / step)):
            state = rk4_step(state, force, step, model)
        return state

    def test_standard_atmosphere_sea_level_anchor(self):
        pressure, density = atmosphere(0, self.model())
        self.assertAlmostEqual(pressure, 101325)
        self.assertAlmostEqual(density, 1.225, places=6)
        self.assertLess(atmosphere(4739, self.model())[0], pressure)

    def test_ballistic_limit_matches_analytic_motion(self):
        model = replace(
            self.model(),
            drag_coefficient=0,
            nozzle_exit_area_m2=0,
            gravity_radius_m=1e30,
            gravity_mu_m3ps2=self.model().standard_gravity_mps2 * 1e60,
        )
        state = self.propagate((0, 0, 1000, 3, 4, 5, 100), (0, 0, 0), model)
        expected = (
            6,
            8,
            1000 + 10 - 0.5 * model.standard_gravity_mps2 * 4,
            3,
            4,
            5 - 2 * model.standard_gravity_mps2,
            100,
        )
        for actual, value in zip(state, expected, strict=True):
            self.assertAlmostEqual(actual, value, places=9)

    def test_mass_flow_and_impulse_match_rocket_equation(self):
        model = replace(
            self.model(),
            drag_coefficient=0,
            nozzle_exit_area_m2=0,
            gravity_radius_m=1e30,
            gravity_mu_m3ps2=self.model().standard_gravity_mps2 * 1e60,
        )
        force, initial_mass, duration = 1000, 100, 2
        state = self.propagate((0, 0, 1000, 0, 0, 0, initial_mass), (force, 0, 0), model, duration)
        exhaust_speed = model.vacuum_specific_impulse_s * model.standard_gravity_mps2
        expected_mass = initial_mass - force * duration / exhaust_speed
        self.assertAlmostEqual(state[6], expected_mass, places=9)
        self.assertAlmostEqual(
            state[3], exhaust_speed * math.log(initial_mass / expected_mass), places=9
        )

    def test_same_throttle_has_same_mass_flow_at_different_pressures(self):
        model = self.model()
        # Same minimum engine setting: effective thrust changes with altitude.
        rates = []
        for altitude in (0, 4739):
            minimum, _ = physical_thrust_bounds(altitude, model)
            rates.append(derivative((0, 0, altitude, 0, 0, 0, 36079), (0, 0, minimum), model)[6])
        self.assertAlmostEqual(*rates, places=10)

    def test_ground_miss_is_not_clamped(self):
        state = self.propagate((0, 0, 1, 0, 0, -10, 36079), (0, 0, 0), self.model())
        self.assertLess(state[2], 0)
        self.assertLess(state[5], -10)


if __name__ == "__main__":
    unittest.main()
