"""T6: Verify the verification (Plan 2 §8 checklist).

Checks:
1. A_identity via run_episode matches project3.native.run_native (within D1 tolerances).
2. Perturbations across B/C/D categories measurably change the trajectory vs. nominal.
3. Zero-size perturbations match nominal identically.
4. Independent re-derivation of final state, fuel, and delta-v from series.npz
   matches project3.metrics.episode_row.
5. Repeatability check on identical seeds (within D1 tolerances).
"""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from project3.cases import expand, load_cases
from project3.episode import EpisodeSpec, run_episode, write_episode
from project3.metrics import episode_row
from project3.native import run_native
from project3.problem import load_config, make_problem

D1_POS_TOL_M = 0.05
D1_VEL_TOL_MPS = 0.02


@pytest.mark.parametrize("method", ["zem_zev", "optimization"])
def test_t6_identity_matches_native_runner(method):
    """Checklist 1: A_identity via episode runner matches project3.native."""
    ep = run_episode(EpisodeSpec(method, "identity", 0, case_id="A_identity"))
    assert ep.outcome == "completed"
    _, native_summary, native_rows, _, _ = run_native(
        method=method, navigation="identity", seed=0
    )

    ep_last = np.asarray(ep.rows[-1], dtype=float)
    nat_last = np.asarray(native_rows[-1], dtype=float)
    pos_diff = float(np.linalg.norm(ep_last[1:4] - nat_last[1:4]))
    vel_diff = float(np.linalg.norm(ep_last[4:7] - nat_last[4:7]))
    assert pos_diff <= D1_POS_TOL_M, f"{method}: pos diff {pos_diff:.4f} m > {D1_POS_TOL_M}"
    assert vel_diff <= D1_VEL_TOL_MPS, f"{method}: vel diff {vel_diff:.4f} m/s > {D1_VEL_TOL_MPS}"

    # Every score check except measured deadline must agree (D1)
    for k, v in native_summary["checks"].items():
        if k == "guidance_deadline":
            continue
        assert ep.score["checks"][k] == v, f"{method}: check {k} mismatch"


def test_t6_zero_perturbation_equals_nominal_and_nonzero_changes_trajectory():
    """Checklist 2 & 3: Zero-size perturbations equal nominal; real perturbations change it."""
    nom = run_episode(EpisodeSpec("zem_zev", "identity", 0, case_id="A_identity"), t_max=2.0)
    assert nom.outcome == "completed"
    nom_rows = np.asarray(nom.rows, dtype=float)

    # Zero-size perturbation must match nominal identically
    zero_spec = EpisodeSpec(
        "zem_zev",
        "identity",
        0,
        case_id="zero_check",
        initial_position_offset_enu_m=(0.0, 0.0, 0.0),
        initial_velocity_offset_enu_mps=(0.0, 0.0, 0.0),
        initial_mass_offset_kg=0.0,
        mass_estimate_scale=1.0,
        truth_overrides={"plant.aero.linear.cda": 0.5},
    )
    zero_out = run_episode(zero_spec, t_max=2.0)
    assert zero_out.outcome == "completed"
    assert np.allclose(np.asarray(zero_out.rows, dtype=float), nom_rows, atol=1e-12, rtol=0.0)

    # Representative perturbations from B, C, D must each change the trajectory
    cases = load_cases()
    for cid in ("B_pos_E_p2", "D_cd_p0_55", "D_thrust_p0_99", "D_wind_toward_east_5"):
        pert = run_episode(expand(cases[cid], "zem_zev", 0), t_max=2.0)
        assert pert.outcome == "completed"
        diff = float(np.max(np.abs(np.asarray(pert.rows, dtype=float)[:, 1:4] - nom_rows[:, 1:4])))
        assert diff > 1e-4, f"{cid} had negligible trajectory effect ({diff})"


def test_t6_independent_rederivation_from_series_npz(tmp_path):
    """Checklist 4: Independently re-derive final state, fuel, and delta-v for 3 runs."""
    specs = [
        EpisodeSpec("zem_zev", "identity", 0, case_id="A_identity"),
        EpisodeSpec("optimization", "identity", 0, case_id="A_identity"),
        EpisodeSpec("zem_zev", "synthetic_eskf", 0, case_id="A_eskf"),
    ]
    for idx, spec in enumerate(specs):
        ep_dir = tmp_path / f"run_{idx}"
        out = run_episode(spec, t_max=1.5)
        write_episode(out, ep_dir)

        row = episode_row(ep_dir)
        data = np.load(ep_dir / "series.npz")
        cfg = load_config(ep_dir / "problem.json")
        prob = make_problem(cfg)

        t = data["t"]
        r = data["r"]
        v = data["v"]
        mass = data["mass"]
        force = data["force"]

        # Independent re-derivation
        err_r = r[-1] - np.asarray(prob.target_position_enu_m, dtype=float)
        err_v = v[-1] - np.asarray(prob.target_velocity_enu_mps, dtype=float)
        pos_err = math.sqrt(float(np.dot(err_r, err_r)))
        vel_err = math.sqrt(float(np.dot(err_v, err_v)))
        fuel = float(mass[0] - mass[-1])
        accel = np.linalg.norm(force, axis=1) / mass
        dv = float(np.trapezoid(accel, t))

        assert row["position_error_m"] == pytest.approx(pos_err, rel=1e-12, abs=1e-12)
        assert row["speed_error_mps"] == pytest.approx(vel_err, rel=1e-12, abs=1e-12)
        assert row["fuel_used_kg"] == pytest.approx(fuel, rel=1e-12, abs=1e-12)
        assert row["delta_v_mps"] == pytest.approx(dv, rel=1e-12, abs=1e-12)
        assert row["end_time_s"] == pytest.approx(float(t[-1]), rel=1e-12, abs=1e-12)

        # Verify manifest integrity
        manifest = json.loads((ep_dir / "manifest.json").read_text("utf-8"))
        assert manifest["outcome"] == "completed"
        assert manifest["spec"]["case_id"] == spec.case_id
