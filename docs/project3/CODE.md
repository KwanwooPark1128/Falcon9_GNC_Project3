# Code and development commands

## Main files

| File | Purpose |
|---|---|
| project3/config/benchmark.json | Shared numerical settings, assumptions and sources |
| project3/contracts.py, problem.py | Immutable inputs, common constraints and derived control-hold force margin |
| project3/model.py | Variable-mass 3-DOF physics with standard atmosphere and matched inverse-square gravity |
| project3/optimization.py | Preflight, fast replanning and trajectory tracking |
| project3/realtime.py | Reduced sequential QP, sensitivities and nonlinear acceptance |
| project3/time_selection.py | Preflight duration optimization and guidance-grid refinement |
| project3/terminal.py | Terminal thrust shooting and irreversible coast cutoff |
| project3/native_validation.py | Vectorized feasibility metrics for the native candidate replay |
| project3/benchmark.py | Repeated native timing and targeting measurements |
| project3/zem_zev.py | Fixed-epoch ZEM/ZEV feedback guidance ([ZEM_ZEV.md](ZEM_ZEV.md)) |
| project3/engine.py | Net/vacuum conversions, legacy LCvx inputs and explicit force projection |
| project3/planning.py | Nonlinear held-force candidate rollout and feasibility check |
| project3/team4_adapter.py | Solve cadence, command cache, diagnostics and continuous native pointing |
| project3/team4_config.py | Shared parameters applied to the native pipeline |
| project3/native.py | One method-selecting native runner and output writer |
| project3/episode.py | Separate truth/sensor/filter/onboard runner (`EpisodeSpec`, `run_episode`, `write_episode`) |
| project3/cases.py, config/scenarios.json | 140 scenario definitions and reproducible paired seed expansion |
| project3/metrics.py | Per-episode metric extraction (L1–L4, constraints, commands, solver, nav) and Wilson CI |
| project3/campaign.py | Paired, resumable subprocess campaign runner (`--list`, `--smoke`, `--all`, `--final`) |
| project3/analysis.py | Campaign aggregation (`episodes.csv`, `summary_by_case.json`, `comparison.md`, `breaking_points.json`, `sensitivity.json`, `failure_breakdown.json`, `report_table.md`) |
| project3/plots.py | Verification figure generator (`F01`–`F11` and `figures_manifest.json` from stored logs) |
| project3/contact_timing.py | Correlated vertical sensor-state contact-time budget and campaign validation ([CONTACT_TIMING.md](CONTACT_TIMING.md)) |
| project3/nav_check.py | Multi-seed ESKF accuracy, 3σ coverage and 6-state NEES consistency check |
| project3/evaluation.py | Contact/path/runtime scoring and separate fixed-epoch comparison |
| project3/generate_reference.py | Offline feasible integration fixture using the actual zero-order hold |
| project3/reference_guidance.py | Diagnostic follower; not online optimization or ZEM/ZEV |
| src/native/plant.cpp | Team 4 C++ physics, including explicitly selected point_mass drag |
| src/core/atmosphere.py | Allocator pressure matching the native standard atmosphere |
| src/gnc/navigation/synthetic_eskf.py | Team 4 sensor/ESKF implementation |
| tests/project3/ | Real native parity, full reference and sensor/navigation integration checks |

## Install and run

From the repository root, with Python 3.10+ and a C++20 compiler:

```console
python -m pip install -e ".[dev,optimization]"
python -m project3.native --method reference --navigation identity --output results/project3_reference
python -m project3.native --method optimization --check-config
```

The check-config command resolves the setup without invoking guidance. Both laws are implemented; see [OPTIMIZATION.md](OPTIMIZATION.md) and [ZEM_ZEV.md](ZEM_ZEV.md). Run:

```console
python -m project3.native --method optimization --navigation synthetic_eskf --output results/project3_optimization
python -m project3.native --method zem_zev --navigation synthetic_eskf --output results/project3_zem_zev
```

Both laws receive the same problem and pipeline. Outputs include summary.json, guidance.json, trajectory.csv, resolved_config.yaml and, for synthetic navigation, timestamped navigation/sensor telemetry. Non-ok solver/fallback statuses remain visible in the score.

The reference runner is a deterministic integration fixture with identity navigation. Its tracking gains and interior reference reserves are declared in configuration. Synthetic-navigation uncertainty runs may fail targeting or path constraints; those failures are retained.

## Optimization implementation

See [OPTIMIZATION.md](OPTIMIZATION.md) for the implemented nonlinear formulation, settings, failure handling and runtime limits.

Add `--time-policy optimized` to the optimization runner or benchmark to select duration before flight and terminate on actual contact. The default remains the unchanged 33 s fixed comparison. Use the original comparison configuration with `--time-policy fixed`; passing an optimized generated configuration with that flag is rejected.

## Alternative legacy solver inputs

The shared model is nonlinear because of drag, changing mass and pressure. The minimum force norm is a nonconvex constraint. Choose a nonlinear formulation or explicit successive approximations; an SOCP solver status alone does not validate the original problem.

Each entry point receives the resolved shared configuration as self.config and the immutable model/target as self.problem. Use those objects when validating a candidate; do not reload default parameters in a law.

For the fixed comparison, maximize final mass at the absolute 33 s epoch. The separate optimized policy selects an absolute powered-phase epoch. Neither policy restarts a 33 s horizon on each update.

```python
from project3.engine import legacy_lcvx_inputs
from project3.planning import check_candidate

kwargs = legacy_lcvx_inputs(problem, estimate)
# Existing Team 4 solve_pdg additionally needs N and a solver backend.
# kwargs contains VACUUM bounds shifted once at the frozen planning pressure.
# Its predicted NED forces must be converted to ENU before common validation.
# The old frozen-pressure/specific-thrust model remains an approximation.

metrics, rollout = check_candidate(
    config, estimate, absolute_times_s, effective_forces_enu_n
)
if not metrics["accepted"]:
    # Refine/replan or return a declared failure/fallback status.
    ...
```

Supply one actual force per interval, each 0.1 s (only a final partial interval may be shorter), ending exactly at epoch 33. Numerical acceptance uses the tight offline tolerances (0.05 m / 0.02 m/s); this is a 3-DOF candidate check, and actual attitude/control tracking still requires native execution. The checker integrates the original nonlinear physics with the held force, checks actual norm/cone/ground/mass constraints and reports final mass/terminal residuals. It never accepts a relaxed thrust slack in place of the real force norm.

## Native model and controls

The matched baseline selects native point_mass aerodynamics: constant Cᴅ, zero lift/aerodynamic moment and zero fin area. Native attitude, mass properties, engine backpressure, control and allocation still run. Standard-atmosphere pressure is used consistently in allocation and the plant. The structural/RCS budgets and gravity constants are shared.

Ideal actuator response is the initial integration baseline. Table aerodynamics or realistic actuator lag are separate declared model-mismatch experiments; they must not silently replace the matched baseline. Save the resolved native configuration for every such case.

The common pointing reference uses minimum rotations through vertical and a 2 deg/s designed slew limit. The existing PD controller remains common to both laws. This does not certify real Falcon 9 attitude-control performance.

## Checks and regeneration

```console
python -m unittest discover -s project3/tests -v
python -m project3 audit
python -m project3 verify
python -m pytest tests/project3/test_native_integration.py tests/sim/test_multirate.py tests/gnc/test_allocation.py -q
```

The first three commands need only the standard library and saved reference. The native tests build/use the real extension and exercise actual sensors/navigation, cadence and physical-model parity.

To regenerate the offline reference and figure:

```console
python -m pip install -r requirements-project3-reference.txt
python -m project3.generate_reference --cold-start
python -m project3.plot_reference
```

A continuous collocation solution is only a seed. Final reference controls are refined against 0.1 s held commands and independently replayed at 0.01 and 0.005 s. No new outputs replace accepted artifacts if either replay fails. Saved references can warm-start regeneration but never bypass validation.

The integration fixture reserves 5% of the common force span and uses a 25° planning cone to leave tracking authority. Those reserves are not restrictions on either submitted guidance law and do not claim fuel optimality over the full common constraint set.

## Integration, campaigns, analysis and navigation check

See [Plan 1](PLAN_1_INTEGRATION.md) for the integration architecture, [Plan 2](PLAN_2_VERIFICATION.md) for the verification and robustness methodology, and [PROGRESS.md](PROGRESS.md) for recorded campaign runs and results.

```console
python -m project3.campaign --list
python -m project3.campaign --name smoke --smoke --methods reference optimization --workers 2
python -m project3.campaign --name smoke --verify-serial 3
python -m project3.analysis results/campaigns/smoke
python -m project3.plots results/campaigns/smoke
python -m project3.nav_check --seeds 20 --ins-comparison --output results/nav_check
python -m project3.nav_check --case C_bias_random --seeds 20 --output results/nav_check_bias
python -m project3.contact_timing --campaign results/campaigns/timing_v2/A_eskf
```

`project3.campaign` runs each episode in an isolated child process with `OMP_NUM_THREADS=1` and `OPENBLAS_NUM_THREADS=1`, supports resumable runs, records crashes as `runtime_error`, audits repeatability with `--verify-serial N`, and enforces clean git state with `--final`. `project3.analysis` aggregates completed and failed runs into `episodes.csv`, `summary_by_case.json`, `comparison.md` (paired exact McNemar test and seeded bootstrap 95% CIs), `breaking_points.json`, `sensitivity.json`, `failure_breakdown.json`, and `report_table.md`. `project3.plots` generates figures `F01`–`F11` strictly from stored logs. `project3.nav_check` evaluates closed-loop ESKF position, velocity, and attitude accuracy, 3σ bounds, 6-state NEES consistency across seeds, and optional offline INS-only vs. ESKF comparison (`--ins-comparison`).


## 3D flight replay

The Three.js viewer in viz/ is inherited from the Team 4 baseline (30fa6c4); it was already present in upstream commit a088665. Project 3 adds the replay export bridge, using recorded position, quaternion and engine data.

```console
python -m project3.native --method optimization --navigation identity --replay --output results/project3_visual
python scripts/view_replay.py results/project3_visual --system
```

Select Chase to follow the rocket, Orbit to rotate around it, or Pad for a ground view. Playback and replay export are post-processing; they do not affect guidance timing or certify physical touchdown. Project 3 selects a stationary ground scene. Existing model credits remain visible.
