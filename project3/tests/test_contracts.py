import math
import unittest
from dataclasses import FrozenInstanceError
from types import SimpleNamespace

from project3.contracts import Estimate, GuidanceCommand, LandingProblem
from project3.frames import enu_to_ned, ned_to_enu
from project3.problem import load_config, data_digest
from project3.reference_dynamics import ignition_state, propagate
from project3.team4_adapter import Team4GuidanceAdapter, estimate_from_navigation


class ContractsTest(unittest.TestCase):
    def test_content_hash_is_independent_of_platform_line_endings(self):
        import json
        self.assertEqual(data_digest(json.loads('{\n"a": 1\n}')),
                         data_digest(json.loads('{\r\n"a": 1\r\n}')))

    def problem(self):
        return LandingProblem(Estimate(0, (0, 0, 1), (0, 0, -1), 10), 5,
            (0, 0, 0), (0, 0, 0), (0, 0, -9.8), 0, 200, ("test_fixture",))

    def test_input_is_copied_and_frozen(self):
        p = [1, 2, 3]
        estimate = Estimate(0, p, (0, 0, 0), 10)
        p[0] = 99
        self.assertEqual(estimate.position_enu_m, (1, 2, 3))
        with self.assertRaises(FrozenInstanceError): estimate.mass_kg = 20

    def test_invalid_input_does_not_enter_guidance(self):
        for bad in ((math.nan, 0, 0), (1, 2), (math.inf, 0, 0)):
            with self.assertRaises(ValueError): Estimate(0, bad, (0, 0, 0), 10)
        with self.assertRaises(ValueError): Estimate(0, (0, 0, 0), (0, 0, 0), 0)
        with self.assertRaises(ValueError): Estimate(-1, (0, 0, 0), (0, 0, 0), 1)

    def test_absolute_clock_does_not_reset_or_hide_overrun(self):
        p = self.problem()
        self.assertEqual(p.time_to_go_s(Estimate(2, (0, 0, 0), (0, 0, 0), 10)), 3)
        self.assertEqual(p.time_to_go_s(Estimate(6, (0, 0, 0), (0, 0, 0), 10)), -1)

    def test_source_is_required(self):
        p = self.problem()
        with self.assertRaises(ValueError):
            LandingProblem(p.initial_estimate, p.terminal_time_s, p.target_position_enu_m,
                p.target_velocity_enu_mps, p.gravity_enu_mps2, p.thrust_min_n, p.thrust_max_n, ())

    def test_frames_map_known_axes_and_preserve_handedness(self):
        self.assertEqual(ned_to_enu((1, 0, 0)), (0, 1, 0))
        self.assertEqual(ned_to_enu((0, 1, 0)), (1, 0, 0))
        self.assertEqual(ned_to_enu((0, 0, 1)), (0, 0, -1))
        self.assertEqual(enu_to_ned(ned_to_enu((1, 2, 3))), (1, 2, 3))
        def cross(a,b): return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
        a,b=(1,2,3),(4,-2,1)
        self.assertEqual(ned_to_enu(cross(a,b)), cross(ned_to_enu(a),ned_to_enu(b)))

    def test_adapter_uses_navigation_fields_and_checks_clock(self):
        nav = SimpleNamespace(t=2, r_ned=(1,2,-3), v_ned=(4,5,-6), m=10)
        seen=[]
        class Law:
            def update(self, estimate):
                seen.append(estimate)
                return GuidanceCommand((100,200,300))
        adapter=Team4GuidanceAdapter(Law())
        force,memory=adapter(nav,2,{"tag":1})
        self.assertEqual(force,(200,100,-300))
        self.assertEqual(seen[0].position_enu_m,(2,1,3))
        self.assertEqual(memory,{"tag":1})
        with self.assertRaises(ValueError): adapter(nav,3,{})

    def test_force_is_not_silently_saturated(self):
        self.assertEqual(GuidanceCommand((1e9,0,0)).thrust_enu_n,(1e9,0,0))


class DynamicsTest(unittest.TestCase):
    def config(self):
        config=load_config()
        config["environment"]["sea_level_density_kgpm3"]=0
        return config

    def test_ballistic_motion_matches_analytic_solution(self):
        config=self.config();g=config["environment"]["gravity_mps2"]
        s=propagate((0,0,1000,3,4,5,100), (0,0,0), 3, .07, config)
        for a,b in zip(s,(9,12,1000+15-.5*g*9,3,4,5-3*g,100)):
            self.assertAlmostEqual(a,b,places=9)

    def test_mass_flow_and_impulse_match_rocket_equation(self):
        config=self.config();config["environment"]["gravity_mps2"]=9.80665
        force,m0,time=1000,100,2
        g=config["environment"]["gravity_mps2"];isp=config["vehicle"]["specific_impulse_s"]
        s=propagate((0,0,1000,0,0,0,m0), (force,0,0), time, .01, config)
        expected_mass=m0-force*time/(isp*g)
        self.assertAlmostEqual(s[6],expected_mass,places=9)
        self.assertAlmostEqual(s[3],isp*g*math.log(m0/expected_mass),places=9)

    def test_ground_miss_is_not_clamped(self):
        s=propagate((0,0,1,0,0,-10,100),(0,0,0),1,.02,self.config())
        self.assertLess(s[2],0)
        self.assertLess(s[5],-10)

    def test_source_prefix_converges_and_mass_is_analytic(self):
        config=load_config();a=ignition_state(config,.04);b=ignition_state(config,.02)
        self.assertLess(max(abs(x-y) for x,y in zip(a,b)),1e-6)
        p=config["prefix"];v=config["vehicle"];g=config["environment"]["gravity_mps2"]
        expected=p["initial_mass_kg"]-3*v["thrust_max_n"]*p["boostback_end_s"]/(v["specific_impulse_s"]*g)
        self.assertAlmostEqual(b[6],expected,places=6)


if __name__ == "__main__": unittest.main()
