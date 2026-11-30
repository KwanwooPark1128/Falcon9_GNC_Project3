# Plan 1: Simulator and navigation integration

Historical diagnosis: references below to the former ±0.01 s rule describe earlier experiments. The current common window is defined in [CONTACT_TIMING.md](CONTACT_TIMING.md).

Matchplan for Team B, Project 3. Owners: Anand and Philipp ([DEVELOPMENT.md](DEVELOPMENT.md)).
Rubric item: *Simulator / navigation integration* (10%). It also carries the evidence for [Plan 2](PLAN_2_VERIFICATION.md) (15%).
The integration code and both guidance laws are installed. Start with [HANDOFF.md](HANDOFF.md) for current commands and [DEVELOPMENT.md](DEVELOPMENT.md) for resolved decisions. The measurements and task cards below retain their original commit context; the starter directory is historical scaffolding.

## 0. How to use this document

| You are | Read |
|---|---|
| New to the task | §1 Goal, §2 What exists, §3 Measured status |
| About to implement | §4 Decisions, §5 Rules, then one work package in §7 |
| Running the finished system | §9 Usage |
| Writing the report | §10 Report evidence |

Agent instruction: work from [starter/README.md](starter/README.md), which gives the order, the rules and when to stop. This plan is the background. If it contradicts the starter code or the repository, the code wins: record the difference and tell a human.

## 1. Goal and requirements

Both guidance laws run on the same simulator, navigation, attitude control and allocation, receive only navigation estimates, and can be perturbed and logged from one interface.

| ID | Requirement | Source | Today |
|---|---|---|---|
| INT-1 | Select the guidance law by one argument; everything else identical | DEVELOPMENT.md | Done: `project3.native --method` |
| INT-2 | Guidance uses the Project 2 estimate, never hidden truth | Course brief | Position/velocity done; mass is ideal truth |
| INT-3 | Perturb the plant without the onboard software learning the perturbation | Needed for honest model mismatch | **Missing** |
| INT-4 | Perturb sensors, with or without the filter knowing | Course: navigation error | **Missing** (only via Hydra edits, filter always knows) |
| INT-5 | Offset the initial truth state only | Course: initial-condition dispersion | **Missing** in Project 3 |
| INT-6 | Navigation configuration and accuracy checks | DEVELOPMENT.md | Error statistics only; no consistency check in the loop |
| INT-7 | Complete, self-describing logs per run, including failed runs | Course: plots and metrics | Partial; an exception loses the run |
| INT-8 | Reproducible: same spec and seed give the same result | DEVELOPMENT.md | Seeds work; no manifest, timing not controlled |
| INT-9 | Contract identical for ZEM/ZEV once implemented | INT-1 | `zem_zev.py` raises `NotImplementedError` |

Out of scope: changing either guidance algorithm, the plant physics, or the common benchmark values.

## 2. What exists

### 2.1 Data flow

```text
C++ plant (1 ms) ──truth──► sensor model + ESKF (10 ms) ──Measurement──► Team4GuidanceAdapter (0.1 s)
     ▲                                     │                                   │ Estimate (ENU)
     │                                     │                                   ▼
     │                                     │                             Guidance.update()
     │                                     ▼                                   │ GuidanceCommand (ENU, N)
     └── allocation ◄── PD attitude control (20 ms) ◄── Command (NED force, q_ref, w_ref)
```

| Piece | File | Note |
|---|---|---|
| Method selection, output files | [native.py](../../project3/native.py) | `compose_native_config`, `run_native` |
| Shared parameter mapping | [team4_config.py](../../project3/team4_config.py) | Applies the matched baseline; forces dispersion off |
| Clocking, frames, pointing | [team4_adapter.py](../../project3/team4_adapter.py) | Records one row per 0.1 s solve |
| Native run | [run.py](../../src/sim/run.py), [loop.py](../../src/sim/loop.py) | `run_simulation(bundle, state0, gnc, nav, ...)` |
| GNC assembly | [build.py](../../src/gnc/build.py) | `build_gnc(cfg, params)`, `build_nav(cfg, state, nav_dt)` |
| Sensors and filter | [synthetic_eskf.py](../../src/gnc/navigation/synthetic_eskf.py) | One object both generates sensor data and filters it |
| Sensor settings | [synthetic_eskf.yaml](../../configs/gnc/navigation/synthetic_eskf.yaml) | Assumed values, not flight specifications |
| Scoring | [evaluation.py](../../project3/evaluation.py) | Fixed-epoch pass/fail |

### 2.2 Navigation facts that affect the design

- 100 Hz IMU, 10 Hz GNSS (2.5 m, 0.15 m/s per axis, 3% dropout), 20 Hz radar altimeter (0.5 m) below 1500 m. On the nominal trajectory radar starts at t ≈ 14 s.
- The filter starts from **one GNSS fix**, so the first estimate is metres off. If GNSS is out at t = 0 it starts from the configured nominal state with 25 m / 2 m/s sigma.
- IMU biases in the YAML are **fixed numbers**. Changing the seed changes noise, dropouts and alignment error, but never the biases.
- Mass is copied from truth ("ideal auxiliary channel"). It is not estimated.
- `run.py` gives the filter its reference frame (gravity, Earth model) and initial prior from the **same config as the plant**.
- `build_gnc` sizes allocation and control from the **plant's** parameters (`thrust_vac`, nozzle area, inertia, CG). Overriding `thrust_vac` in a single config is therefore compensated by the allocator and tests nothing.

The last two points are why INT-3 needs separate truth and nominal configurations.

### 2.3 Setup and commands that work today

`project3` is not an installed package. Run everything from the repository root.

```console
python3 -m venv .venv && . .venv/bin/activate
python -m pip install -e ".[dev,optimization]"
python -m project3 audit && python -m project3 verify
python -m project3.native --method optimization --navigation synthetic_eskf --output results/p3_opt
python -m unittest discover -s project3/tests -v
python -m pytest tests/project3 tests/sim/test_multirate.py tests/gnc/test_allocation.py tests/test_synthetic_eskf.py -q
```

Checked on 2026-11-29 (Ubuntu, g++ 15.2, Python 3.14.4; CI uses 3.12): 30 unittest and 49 pytest tests pass. `native` exits with code 1 whenever the score fails; that is not a crash.

## 3. Measured status (read before writing any code)

§3.1 below was reproduced with the campaign runner (`project3.campaign --name baseline_s20`, `project3.analysis`, and `project3.nav_check --seeds 20`) on base commit `4136ef2` (`main`). Machine: i7-7500U, 2 physical cores (4 logical CPUs), `--workers 2`. Seeds 0–19, paired. (§3.2 branch comparisons remain from the earlier probe on `d8a238a` and `c42631f`.)

### 3.1 Nominal

| Method | Navigation | Official pass (L1) | Terminal ok (L2) | Notes |
|---|---|---|---|---|
| reference | identity (`A_identity`, seed 0) | 1/1 | 1/1 | 0.54 m, 0.02 m/s |
| optimization | identity (`A_identity`, seed 0) | 1/1 | 1/1 | 0.38 m, 0.07 m/s |
| reference | synthetic_eskf (`A_eskf`, seeds 0–19) | 5/20 | 20/20 | 13 runs touch ground before 32.99 s (min 32.772 s, 0.228 s early); worst 1.44 m, 1.91 m/s |
| optimization | synthetic_eskf (`A_eskf`, seeds 0–19) | **0/20** | 15/20 | 17 early contacts, 19 with fallback ticks, **5 diverge** (up to 150.02 m, 265.19 m/s) |

Navigation over the 20 seeds (`project3.nav_check --seeds 20 --output results/nav_check`): position RMSE median 0.541 m, velocity RMSE median 0.076 m/s, end-of-run error median 0.234 m / 0.037 m/s (max 0.555 m / 0.114 m/s); 6-state mean NEES 92.2% inside 95% χ²(120)/20 bounds `[4.58, 7.61]`, overall mean 6.05.

### 3.2 Blocker A: pointing mismatch causes divergence

`_pointing_command` limits `q_ref` to 2 deg/s but passes the **unlimited** force direction to the allocator, which then uses the gimbal to point the thrust and torques the vehicle. Runs then show a tilt violation followed by a high-speed impact. Single-seed perturbations as small as 0.25° TVC bias, 5 m/s wind toward east or −1% Isp produced misses of 100 m or more in optimization runs.

The unmerged branch `origin/fix/contact-aware-landing` (commit `c42631f`, 2026-11-28) aligns the force with `q_ref`. Comparison over the same 20 seeds:

| Code | Method | Within 2 m and 2 m/s at end | Official pass | Largest miss |
|---|---|---|---|---|
| `d8a238a` | reference | 20/20 | 5/20 | 1.4 m, 1.9 m/s |
| `d8a238a` | optimization | 15/20 | 0/20 | 150 m, 265 m/s |
| `d8a238a` + **only** the adapter change from `c42631f` | reference | 20/20 | 1/20 | 1.1 m, 1.9 m/s |
| `d8a238a` + only the adapter change | optimization | 20/20 | 0/20 | 2.0 m, 1.9 m/s |
| full `c42631f` | reference | 20/20 | 0/20 | 1.1 m, 1.9 m/s |
| full `c42631f` | optimization | 16/20 | 0/20 | 3.4 m, 1.9 m/s; 43 deadline misses with 4 parallel processes |

Side effects to know:
- With only the adapter change, actual thrust tilt overshoots the 30° cone by 0.07–1.6° in many runs, and nominal identity optimization changes from pass to fail (`thrust_tilt`, `guidance_status`). Guidance tuning has to follow the fix.
- Full `c42631f` also changes scoring: it requires real ground contact, so even identity runs of both methods fail.
- `c42631f` is **not repeatable** (identity, optimization, same seed): trajectories differed by up to 1.97 m along the path in one series of four `run_native` calls and by 0.02 m in another of six. Its planner decides whether to iterate again from the elapsed time (`realtime.py`).

### 3.3 Blocker B: the official pass criterion is knife-edge

The target is ground level with zero velocity at exactly 33 s, the episode ends at first ground contact, and the epoch tolerance is 0.01 s. Close to the target the vertical speed is small, so centimetres of navigation height error move contact time by tenths of a second. In the table above, all 40 runs with only the adapter change meet 2 m / 2 m/s, yet 1 passes: 27 touch ground early, and others fail on tilt overshoot or fallback status.

This plan does **not** change the scoring. Plan 2 reports the official result and separately labelled diagnostics. Any change to the criterion is a team decision.

## 4. Decisions needed from the team

The team questions are written, and answers are recorded, in [DEVELOPMENT.md](DEVELOPMENT.md#open-questions-please-answer-soon) (D1–D4, plus D5 for the diagnostic names). Cards T0–T7 do not depend on D1–D4; the final campaign (T8) does.

| # | Question | Recommendation |
|---|---|---|
| D1 | Which base fixes the pointing mismatch: merge `c42631f`, or apply only its adapter change and retune? | Fix it in `main` before any final run. Prefer merging after agreeing D2, because the branch bundles fix, retuning and scoring |
| D2 | Official success: fixed epoch ±0.01 s, contact required, or a wider epoch window? | Keep the official rule until changed in writing; always report the components separately |
| D3 | Is the mass channel allowed to stay ideal? | Yes for the baseline; add a declared mass-estimate error case |
| D4 | Who owns the 30° tilt overshoot? | Guidance owners (planning/tracking margin), not integration |

## 5. Rules for implementers

1. Frames: guidance and logs are **ENU** (East, North, Up); plant and navigation are **NED**. Convert only with [frames.py](../../project3/frames.py).
2. Never pass `PlantState` or any truth value to guidance, control or the filter.
3. Do not edit `benchmark.json`, `optimization.json`, `contracts.py`, `zem_zev.py`, `optimization.py`, `realtime.py` or files in `artifacts/project3/` without the owner's agreement. `data_digest` of the config is checked against saved artifacts.
4. `project3/tests/` must run with the standard library only (CI job 1). Tests that need numpy or the C++ extension go in `tests/project3/`.
5. Ruff, line length 100: `python -m ruff check project3 tests/project3`.
6. Keep failed runs. Never retry a run until it passes, never drop a seed.
7. Code, comments and documents in English. Every new numeric range is labelled `sourced: <ID>` or `designed`.

## 6. Target design

### 6.1 Separate configurations per episode

| Config | Built from | Used by |
|---|---|---|
| `nominal` | `compose_native_config(...)` | Guidance, control, allocation, schedule |
| `filter` | `nominal` + filter overrides (empty by default) | Estimator tuning and reference frame |
| `truth` | `nominal` + truth overrides + initial offsets | `build_plant`, `initial_state` |
| `sensor` | `nominal` + sensor overrides | Sensor generation only |

A prototype of the nominal/truth/sensor split reproduced `run_native` bit for bit (reference and optimization, ESKF, seed 3), and showed that a truth-side `thrust_vac` change then really changes the trajectory. No file under `src/` needs to change.

### 6.2 Files

| File | State | Content |
|---|---|---|
| `project3/episode.py` | written, in [starter/](starter/README.md) | `EpisodeSpec`, `run_episode`, navigation wrapper, `write_episode` |
| `project3/cases.py`, `config/scenarios.json` | written | Cases and sampling |
| `project3/metrics.py` | written, partial | Result row per episode |
| `tests/project3/test_episode.py` | written | 18 checks |
| `project3/campaign.py`, `analysis.py`, `nav_check.py`, `plots.py` | to write | Task cards T2–T5 |

`native.py`, `team4_adapter.py` and everything under `src/` stay unchanged.

### 6.3 Behaviour of the runner

The code is the specification: [episode.py](starter/episode.py). In short:

- Truth overrides may only start with `fault.`, `plant.aero.`, `plant.actuator.`, `plant.vehicle.` or `environment.`. Sensor and filter overrides must start with `gnc.navigation.`. Keys must already exist.
- Some navigation keys are read by one side only (for example gates by the filter, dropout by the sensor). Setting one on the wrong side is refused. To model a change the filter knows about, set it in both.
- Scenario timing, target, guidance, control and allocation settings cannot be changed.
- Simulation failures are returned as an `outcome`; invalid specs raise.
- `mass_estimate_scale` changes the one onboard mass value, which allocation also uses for the CG. State this in the report.
- ZEM/ZEV histories for comparison plots are computed afterwards from the logged estimate for both laws (Plan 2 §5).
- Output files and array names: [data contract](starter/README.md#4-data-contract).

### 6.4 Diagnostic names to agree (D5)

| Law | Keys (`float` or `str` only) |
|---|---|
| ZEM/ZEV (Jaehyun) | `tgo_s`, `zem_e_m`, `zem_n_m`, `zem_u_m`, `zev_e_mps`, `zev_n_mps`, `zev_u_mps`, `raw_force_norm_n`, `saturated_min`, `saturated_max`, `saturated_tilt` (0/1) |
| Optimization (Kwanwoo) | Existing set, plus `raw_force_norm_n` and the three saturation flags |

### 6.5 Integration hardening (adapted 2026-11-30)

Critical review of the initial Plan 1 design identified five high-value gaps that are addressed directly in the integration layer without changing any restricted file:

1. **Direct no-truth-leakage proof (INT-2):** Add an explicit closed-loop test asserting that at every guidance epoch `g_est_r == nav_est_r` and `g_est_v == nav_est_v` (within floating-point tolerance) while `g_est_r != nav_truth_r`, proving guidance never sees hidden truth position/velocity.
2. **Attitude estimation error logging (INT-6, INT-7):** Because the ESKF attitude estimate drives the 20 ms PD attitude controller, record `nav_att_err_deg` (body-attitude rotation error between `estimate.q_bn` and `truth.q_bn`) in `series.npz`, expose `nav_attitude_rmse_deg` and `nav_attitude_end_deg` in `metrics.py`, and report/plot it in `nav_check.py`.
3. **Configurable navigation check + INS-only vs. ESKF comparison (INT-6):** Allow `project3.nav_check --case <ID>` (default `A_eskf`, e.g., `C_bias_random` to verify consistency when IMU biases vary across seeds rather than sharing the fixed YAML bias) and `--ins-comparison` to generate the offline INS-only vs. ESKF comparison via `validation.navigation.write_navigation_comparison`.
4. **Built-in serial repeatability audit (INT-8):** Add `python -m project3.campaign --verify-serial N --name NAME` to deterministically sample `N` completed episodes from an existing campaign, rerun them serially (`workers=1`), and report exact trajectory agreement plus any L1/L2/L4 flips — guarding against wall-clock non-determinism (such as `c42631f`).
5. **Self-activating ZEM/ZEV contract test (INT-9):** Add a contract test that verifies `not_implemented` handling today and automatically runs full INT-1/INT-2/INT-8 parity checks as soon as `project3/zem_zev.py` is implemented.

## 7. Work order

The detailed cards are in [starter/README.md §5](starter/README.md#5-task-cards).

| Step | Card | Done when |
|---|---|---|
| Send the open questions, set up, install the starter | T0 | All tests pass on the agreed base |
| Reproduce the reference numbers | T1 | They match |
| Campaign runner | T2 | Smoke campaign completes |
| Analysis | T3 | Tables regenerate identically |
| Navigation accuracy and consistency | T4 | Report and figure for 20 seeds |
| Repeat §3.1 (seeds 0–19) with the campaign runner and replace the indicative numbers | after T3 | §3 comes from committed code |

Navigation notes for T4: 6-state consistency comes from the covariance captured in the loop. An INS-only versus ESKF figure is available through `validation.navigation.write_navigation_comparison`; it replays sensors offline, so its noise differs from the closed loop. In one such replay the vertical-velocity 3σ coverage was only 0.89: report it, do not tune it away silently.

## 8. Acceptance checklist

- [x] One argument switches the guidance law; the specs of a pair differ only in `method`.
- [x] No truth value reaches guidance, control or the filter except the declared ideal mass.
- [x] Truth, sensor and initial perturbations each have a test showing they act, and that the onboard side does not know.
- [x] Failed, crashed and unimplemented runs are recorded.
- [x] Same spec and seed give an identical trajectory, checked by a serial rerun.
- [x] ZEM/ZEV runs through the same path with no integration change (currently recorded as `not_implemented` until `zem_zev.py` is implemented).
- [x] [CODE.md](CODE.md) lists the new files and commands.

## 9. Usage

Works after installing the starter (T0):

```python
from project3.episode import EpisodeSpec, run_episode, write_episode

out = run_episode(EpisodeSpec("optimization", seed=7, initial_position_offset_enu_m=(10, 0, 0)))
write_episode(out, "results/one", full_logs=True)

# 2% less thrust and flow, onboard software unaware (nominal value 912522.97 N)
run_episode(EpisodeSpec("optimization", truth_overrides={"plant.vehicle.engines.thrust_vac": 894272.5}))

# noisier GNSS that the filter does not know about
run_episode(EpisodeSpec("optimization", sensor_overrides={"gnc.navigation.gnss_pos_sigma": 5.0}))
```

Campaigns and analysis commands are listed in [Plan 2 §9](PLAN_2_VERIFICATION.md) and work after cards T2–T5.

| Symptom | Likely cause |
|---|---|
| `No module named project3` | Not run from the repository root |
| Exit code 1 with a complete `summary.json` | The score failed; read `checks` |
| `ValueError: initial mass exceeds configured wet capacity` | Mass offset outside the plant's tanks |
| `has no effect on the sensor side` / `filter side` | Override set on the wrong side |
| Results differ between parallel and serial runs | Online QP has a wall-clock limit (35 ms); compare serially |
| Tilt violation followed by a huge miss | Blocker A (§3.2) |

To add a guidance method: implement `initialize(problem)` and `update(estimate)`, register it in `team4_adapter.build`, `compose_native_config` and `episode.METHODS`, add `configs/gnc/guidance/project3_<name>.yaml`.

## 10. Report evidence

| Report section | Evidence |
|---|---|
| Architecture | Diagram in §2.1; rates; frames; truth/estimate boundary (§6.1) |
| Navigation | Sensor table (§2.2), T4 figures and table, stated assumptions: ideal mass, assumed sensor values, flat fixed Earth, one-fix initialisation |
| Integration | Interface contract, identical-pipeline statement backed by manifests |
| Limitations | Ideal actuators in the baseline, no computation delay in the plant, point-mass aerodynamics, findings of §3.2 and §3.3 and how they were resolved |
