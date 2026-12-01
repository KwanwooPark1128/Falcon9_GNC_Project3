# Plan 2: Verification and robustness analysis

Historical diagnosis: references below to the former ±0.01 s rule describe earlier experiments. The current common window is defined in [CONTACT_TIMING.md](CONTACT_TIMING.md).

Matchplan for Team B, Project 3. Owners: Anand and Philipp ([DEVELOPMENT.md](DEVELOPMENT.md)).
Rubric item: *Verification & robustness analysis* (15%); it also feeds *Technical reasoning* (10%) and the report.
The integration and analysis framework is installed. Start with [HANDOFF.md](HANDOFF.md), the current [scenarios.json](../../project3/config/scenarios.json), and the live campaign log in [PROGRESS.md](PROGRESS.md). Older measurements below retain their stated commit context; the starter directory is historical scaffolding.
Depends on [Plan 1](PLAN_1_INTEGRATION.md): `EpisodeSpec`, `run_episode`, logging, and decisions D1–D5.

## 0. How to use this document

| You are | Read |
|---|---|
| New to the task | §1 Questions, §2 What we already know |
| Checking current results | [PROGRESS.md](PROGRESS.md) |
| Implementing | §3 Cases, §4 Metrics, §6 Software, then work packages in §8 |
| Running a campaign | §9 Usage |
| Writing the report | §5 Figures, §7 Statistics, §10 Report |

Agent instruction: work from the task cards in [starter/README.md](starter/README.md). Never change a case range, seed list or metric after seeing results without recording the change and rerunning **both** methods.

## 1. Questions the analysis must answer

| ID | Question | Course requirement |
|---|---|---|
| VER-1 | Does each law converge to the target in the nominal case? | Nominal case |
| VER-2 | How large a position/velocity error at ignition can each law absorb? | Initial-condition dispersion |
| VER-3 | What does estimation error cost, and which sensor failure matters most? | Navigation error |
| VER-4 | Which model errors (mass, thrust, drag, gravity, actuator, wind) break each law first? | Model mismatch |
| VER-5 | How do the laws behave when errors act together? | Combined stress, Monte Carlo (stretch goal) |
| VER-6 | Which law is better, by how much, and how sure are we? | Comparison of approaches |
| VER-7 | Are constraints respected and is the computation fast enough? | Constraint histories, computation time |
| VER-8 | What would most likely cause mission failure on a real vehicle, and how to redesign? | Course "final question" |

## 2. What we already know

Indicative measurements on commit `d8a238a` with temporary scripts (not in the repository), i7-7500U. Plan 1 §3 has the ESKF results over 20 seeds. Single runs with **identity** navigation, seed 0 (reference follower and optimization; ZEM/ZEV not available):

| Perturbation | Observation on `d8a238a` |
|---|---|
| Nominal | Both pass |
| Thrust only ×0.98 (`fault.thrust_scale`) | Early contact at about 2.4 m/s; actual force below the envelope by about 10 kN |
| Thrust only ×1.02 | Reference passes; optimization fails on tilt |
| Cd 0.60 (+20%) | Both diverge (≥ 48 m, ≥ 226 m/s) |
| Air density ×1.10 | Reference diverges; optimization meets position/velocity |
| Isp −1% | Reference passes; optimization diverges |
| 5 m/s wind toward east / toward north | East: optimization diverges. North: within tolerance |
| Realistic actuators | Optimization diverges; reference violates force bounds by 63 N |
| TVC bias 0.25° | Optimization diverges |
| Initial +20 m East or Up, −2 m/s vertical | At least one method diverges |

Most divergences come from Plan 1 **Blocker A** (pointing mismatch). With only that adapter change, most large misses disappear but tilt-overshoot failures appear, and Cd +20% and realistic actuators still fail badly.

Consequences:
1. **No final campaign before decision D1.** Otherwise it measures an integration defect, not the guidance laws. Running a "before" campaign once is useful as report evidence.
2. A single pass/fail number would hide everything, because of the 0.01 s epoch rule (Plan 1 §3.3). Use the metric levels in §4.
3. The breaking points may be close to nominal. Sweeps must start with **small** magnitudes.

## 3. Test cases

The exact values are in [scenarios.json](starter/scenarios.json), which is authoritative. The tables below explain it.

### 3.1 Principles
- Every range is `designed` (a chosen stress level) unless a source ID is given. None of these are Falcon 9 specifications.
- Both methods run every case with the same seeds. Identity-navigation cases have no random input, so one run per point.
- Perturb one thing at a time first (attribution), then combine.
- Perturbations act on truth or sensors only; the onboard software keeps nominal knowledge (Plan 1 §6.1).
- Terminal epoch, target, limits and gains never change between cases or methods.

### 3.2 Group A: nominal

| Case | Navigation | Seeds |
|---|---|---|
| `A_identity` | identity | 1 |
| `A_eskf` | synthetic_eskf | 0–99 |

### 3.3 Group B: initial-condition dispersion (identity, then confirm with ESKF)

| Sweep | Values (± around nominal) |
|---|---|
| `B_pos_E`, `B_pos_N`, `B_pos_U` | 2, 5, 10, 20, 50 m |
| `B_vel_E`, `B_vel_N`, `B_vel_U` | 0.5, 1, 2, 5 m/s |
| `B_mc` (ESKF, 100 seeds) | Gaussian, 1σ = 10 m and 1 m/s per axis, truncated at 3σ |

Initial attitude stays nominal. An upward offset puts the start above the 4739 m corridor used inside the optimization planner, which can make its replanning infeasible at once; report this as a property of that design, do not hide it by moving the corridor.

### 3.4 Group C: navigation uncertainty (synthetic_eskf, 30 seeds each)

"Sensor" = filter unaware. "Both" = filter tuned to match (same keys set as sensor and filter overrides). Innovation gates exist only in the filter.

| Case | Change | Side |
|---|---|---|
| `C_bias_random` | IMU biases drawn per seed: zero mean, 1σ = magnitude of each configured component | sensor |
| `C_gnss_x2`, `C_gnss_x4` | `gnss_pos_sigma`, `gnss_vel_sigma` ×2, ×4 | sensor, and once both |
| `C_drop_30` | `gnss_dropout = 0.30` | sensor |
| `C_out_early` | GNSS outage 10–20 s | sensor |
| `C_out_late` | GNSS outage 20–33 s | sensor |
| `C_out_terminal` | GNSS outage 28–33 s | sensor |
| `C_outlier` | Position/velocity outlier at 30.0 s, without gate, and with `gnss_gate_threshold = 16.812` | outlier: sensor; gate: filter |
| `C_radar_x4` | `radar_sigma = 2.0` | sensor |
| `C_align_2deg` | `alignment_sigma_deg = 2.0` | both |
| `C_mass_est` | Guidance believes mass ×0.99 and ×1.01 | wrapper |

`C_bias_random` changed the navigation error of the one checked seed by only a few millimetres and about 1 cm/s, because the filter estimates the biases.

Single-seed prototype: outage 20–33 s left a 4.1 m horizontal navigation error at the end, already above the 2 m target; outages 10–20 s and 28–33 s ended near 0.15 m.

`C_bias_random` should be part of every Monte Carlo case, because the fixed YAML biases otherwise make all seeds share the same bias. Keep `A_eskf` with the configured fixed biases as the baseline and say which is which.

### 3.5 Group D: model mismatch (truth side; identity sweep, then 30 ESKF seeds at the marked level)

| Sweep | Truth override | Values | ESKF level |
|---|---|---|---|
| `D_thrust` (thrust and flow) | `plant.vehicle.engines.thrust_vac` × k | 0.97, 0.98, 0.99, 0.995, 1.005, 1.01, 1.02, 1.03 | 0.99, 1.01 |
| `D_eff` (thrust only, flow unchanged) | `fault.thrust_scale` | 0.98, 0.99, 1.01 | 0.99 |
| `D_isp` | `plant.vehicle.engines.isp` × k | 0.98, 0.99, 1.01 | 0.99 |
| `D_mass` (known to guidance) | initial mass offset | ±180, ±360, ±720 kg | ±360 |
| `D_cd` | `plant.aero.linear.cda` (nominal 0.5) | 0.40, 0.45, 0.475, 0.525, 0.55, 0.60 | 0.45, 0.55 |
| `D_rho` | `environment.atmosphere.density_scale` | 0.9, 0.95, 1.05, 1.1 | 1.05 |
| `D_gravity` | `environment.gravity.mu` × k | 0.999, 1.001 | none |
| `D_wind` | `environment.wind.model="steady"`, `mean0` = velocity of the air, NED | 2, 5, 10 m/s **toward** N, E, S, W | 5 m/s toward E |
| `D_turb` | Dryden: copy all leaves of [dryden.yaml](../../configs/environment/wind/dryden.yaml) | as configured | 30 seeds |
| `D_tvc` | `fault.tvc_bias` [pitch, yaw] rad | ±0.0017, ±0.0044 | 0.0017 |
| `D_actuator` | `plant.actuator.model="realistic"` | on | on |

Notes:
- `fault.thrust_scale` does not change mass flow ([plant.cpp](../../src/native/plant.cpp), `engines()`), so it is a different fault from a `thrust_vac` change. Keep them separate.
- `D_mass`: the estimate follows truth. For a mass the guidance does **not** know, use `C_mass_est`.
- Gravity mismatch is expected to be negligible; include it because the course lists it, and say it is negligible only if the data shows it.
- Mass offsets must stay within the plant's tank capacity and above 25 800 kg.

### 3.6 Group E: combined

`E_mc` (300 seeds, each sampled independently; uniform unless stated): initial position/velocity as `B_mc`; thrust ±1%; Isp ±1%; Cd ±10%; density ±5%; steady wind 0–5 m/s, random azimuth; random IMU bias; GNSS dropout 0–10%; mass estimate ±0.5%; realistic actuators.

`E_worst` (30 seeds): after Groups B–D, combine the three most damaging single factors at their marked levels. Record the choice and why.

If nearly every `E_mc` run fails, add `E_mc_half` with all ranges halved, and keep both.

### 3.7 Seeds
- Evaluation seeds: 0–299. Tuning and debugging: 1000 and up. Guidance owners must not tune on evaluation seeds.
- Sensor noise: the episode `seed`. The same seed gives the same noise sequence for both methods.
- Sampled parameters: `numpy.random.default_rng(int.from_bytes(sha256(f"p3:{seed}:{name}".encode()).digest()[:8], "big"))`. Adding a variable then does not change the others, and different cases share draws.

## 4. Metrics

All errors use **truth**, at the last sample (33 s, or first ground contact if earlier).

### 4.1 Outcome levels (report all, always label them)

| Level | Definition | Status |
|---|---|---|
| L1 `official_pass` | `evaluate_episode(...)["passed"]`, unchanged | **The common score** |
| L2 `terminal_ok` | ‖r‖ ≤ 2 m and ‖v‖ ≤ 2 m/s at the last sample, epoch ignored | Diagnostic |
| L3 `soft_contact` | Native class `soft` | Diagnostic |
| L4 `diverged` | ‖r‖ > 20 m or ‖v‖ > 10 m/s, or `outcome != completed` | Designed failure flag |

`preflight_failed` and `runtime_error` count as failures at every level. `not_implemented` is excluded and listed. If D2 changes the official rule, L1 changes with it and old runs are re-scored from logs.

### 4.2 Per-episode table (`episodes.csv`, one row per run)

| Group | Columns |
|---|---|
| Identity | `case_id, group, method, navigation, seed, outcome`, sampled parameter values, config and settings hash, git commit |
| Levels | L1–L4, every check in `score["checks"]` |
| Terminal | position and velocity error norm and signed E, N, U components; end time; time error; touchdown sink, horizontal speed, tilt, angular rate |
| Effort | fuel used (kg); Δv = ∫‖F_actual‖/m dt (m/s) |
| Constraints | min/max actual force; max tilt; bound violation (N) and seconds violated; tilt excess (deg) and seconds; minimum altitude; maximum vertical velocity; dry-mass margin |
| Commands | fraction of ticks saturated at min, max, tilt; RMS of requested − limited force; maximum commanded direction rate |
| Solver | fallback ticks; first failure time and message; solve count; preparation time |
| Timing | compute time mean, p95, max; deadline misses |
| Navigation | position and velocity RMSE and end error; NEES coverage |

Rules:
- Report **commanded** and **actual** constraint violations separately. Under a thrust mismatch the actual force leaves the nominal envelope even when the command is legal.
- Compare fuel only between paired runs where both reach t ≥ 32.9 s and neither has L4 set; an early impact saves fuel for the wrong reason.
- Signed errors are kept; never clamp a ground miss.

## 5. Figures and the required course plots

All figures are made from stored logs, without rerunning simulations.

| ID | Content | Course item |
|---|---|---|
| F1 | Nominal histories: trajectory (E–U), position, velocity, truth and estimate, both laws | Trajectory / position / velocity histories |
| F2 | Thrust magnitude with limits; tilt with 30° line; azimuth; acceleration F/m; requested vs actual | Guidance acceleration and thrust magnitude / direction |
| F3 | ZEM and ZEV per axis and norm versus time | ZEM and ZEV histories |
| F4 | Terminal scatter: E–N position and velocity errors with 2 m and 2 m/s circles | Terminal errors |
| F5 | Fuel, Δv, constraint margins (histories and distributions) | Propellant / constraint histories |
| F6 | Compute time per tick and distribution, 100 ms line | Computation time |
| F7 | Pass rate per case and level, with 95% intervals | Robustness |
| F8 | Sweep curves: terminal error versus perturbation size, breaking point marked | Sensitivity |
| F9 | Tornado chart: change in median terminal error per factor | Sensitivity |
| F10 | Dispersion bands (median, 5–95%) of altitude, speed, thrust for `A_eskf`, `E_mc` | Monte Carlo |
| F11 | Failure breakdown by first failed check / solver message | Failure records |

ZEM and ZEV for **both** laws are computed in post-processing from each logged estimate with the same gravity-only formula, so the curves are comparable:

```text
tgo = 33 − t
ZEM = r_T − (r̂ + v̂·tgo + ½·g·tgo²)
ZEV = v_T − (v̂ + g·tgo)          g = problem.gravity_enu_mps2; drag is not included
```

State in the caption that these are diagnostics and may differ from the ZEM/ZEV law's internal values. Use one fixed colour per method in all figures.

## 6. Software

Implemented in `project3/`: `cases.py`, `config/scenarios.json`, `episode.py`, `metrics.py`, `campaign.py`, `analysis.py`, `plots.py`, `nav_check.py`, and `contact_timing.py`.
- `project3.analysis` writes `episodes.csv`, `summary_by_case.json`, `comparison.md`, `breaking_points.json` (L2 and L1 breaking values + tested grids), `sensitivity.json` (Spearman rank correlations and tercile failure rates for MC cases), `failure_breakdown.json` (first failed check, all failed checks, solver messages), and `report_table.md` (Plan 2 §10 summary comparison table).
- `project3.plots` writes `F01`–`F11` plus `figures_manifest.json` strictly from stored logs (`results/campaigns/NAME/figures/`), using fixed method colors and graceful skipping when a subset campaign omits specific groups.
- `project3.contact_timing --campaign results/campaigns/NAME` validates the ±0.25 s correlated sensor-state budget assumptions (actual ESKF covariance, ≥15 s radar aiding, ≤0.3 s terminal GNSS gap, ≤5° final-second thrust tilt) on campaigns run with `--full-logs`.
- Automated T6 ("Verify the verification") checks live in `tests/project3/test_verify_verification.py`.
- Separate optimized-time policy experiments (`--time-policy optimized` for `optimization`) are kept strictly separate from fixed-epoch campaigns per D2 and `HANDOFF.md`.

Original task cards and data contract remain archived in [starter/README.md](starter/README.md).

### 6.1 Case format

Each entry of `scenarios.json` has `id`, `group`, `navigation`, `seeds` (half-open range) and `basis`, plus optionally `sweep`, `value`, `note`, `truth`, `sensor`, `filter`, `initial`, `mass_estimate_scale` and `sample`. A sample target is either a field name or `truth:<key>` / `sensor:<key>`. `reference` may be run as a pipeline control; it is never presented as a submitted law.

### 6.3 Timing and reproducibility
The online QP has a wall-clock limit, so CPU load can change outcomes, not only timing (`c42631f` showed 43 deadline misses with 4 parallel processes).
1. Accuracy campaigns may run in parallel, with workers ≤ physical cores.
2. Timing claims come only from a separate **serial** run: `A_identity` and `A_eskf` seeds 0–9 on an otherwise idle, named machine.
3. After each campaign, rerun 5% of episodes serially and report how many changed L1, L2 or L4. If any did, rerun the affected case serially.
4. `guidance_deadline` from a parallel run is reported but not used to rank the laws.

## 7. Statistics

- Pass rates: k/N with **Wilson 95% interval**. With 0 failures in N runs, state only "failure rate below about 3/N at 95% confidence". N = 100 gives about ±10% at worst; N = 30 about ±18%, so 30-seed cases are screening, not proof.
- Continuous metrics: median, 5th and 95th percentile, worst. Avoid means where diverged runs exist; give diverged count separately.
- Comparing the laws on the same seeds: pass/fail with the exact McNemar test (`scipy.stats.binomtest` on the discordant pairs); errors and fuel with the median paired difference and a bootstrap 95% interval (10 000 resamples, fixed seed).
- Breaking point of a sweep: smallest tested magnitude where L2 fails, per direction. Report the tested grid next to it; do not interpolate beyond it.
- `E_mc` sensitivity: Spearman correlation between each sampled parameter and terminal error, plus failure rate by parameter tercile. Correlation is not attribution; confirm the top factors with the one-factor sweeps.

## 8. Work order

| Step | Card in [starter/README.md](starter/README.md#5-task-cards) | Notes |
|---|---|---|
| Cases | written | Check `--list` totals in T2 |
| Runner | T2 | |
| Metrics and aggregation | T3 | `metrics.py` still lacks some §4.2 columns |
| Figures | T5 | |
| Verify the verification | T6 | Checklist below |
| Screening, then final campaign | T7, T8 | Stages below |
| Failure analysis | after each campaign | Below |

### Verify the verification
- [ ] `A_identity` matches `python -m project3.native` for the same method.
- [ ] Each perturbation changes the trajectory (a case with zero effect is a bug until explained).
- [ ] Zero-size perturbations equal nominal exactly.
- [ ] Final state of 3 runs re-derived from `navigation.npz` or `series.npz` independently of `metrics.py`.
- [ ] Optimization rerun of 5 seeds is identical.
- [ ] A second person reproduces one case from its manifest.

### Campaign stages
| Stage | Content | When |
|---|---|---|
| S0 smoke | `--smoke` | after T2 |
| S1 screening | Identity sweeps B and D | before and after the D1 fix |
| S2 development | ESKF cases, tuning seeds 1000+; report defects to guidance owners | while laws are still changing |
| S3 final | `--all --final`, evaluation seeds, both laws frozen | after Kwanwoo's review |

Size for two methods: 2896 episodes without `E_mc_half` (per method: A 101, B 154, C 450, D 443, E 300), about 2.4 GB of `series.npz`. The probe ran about 4 s per episode with 4 workers on 4 logical CPUs (2 cores); with fewer workers expect it to be slower. Plan 3–6 hours and measure in S0. Keep full logs only for runs you analyse: most runs currently fail, so "full logs for every failure" would save almost everything.

Commit a small summary (tables, hashes, key figures) of S3 under `artifacts/project3/verification/`.

### Failure analysis
For every case with diverged runs or a pass rate below the nominal one:
1. Classify the first symptom: navigation error, saturation, solver infeasible, attitude/tracking, epoch timing.
2. Rerun one representative seed with full logs.
3. Isolate by switching one thing: identity vs ESKF, ideal vs realistic actuator.
4. Record: symptom, cause, evidence, owner, fix or accepted limitation.

Integration defects are ours; algorithm defects go to Jaehyun or Kwanwoo with the manifest that reproduces them. A person confirms each cause.

## 9. Usage once implemented (planned commands)

```console
python -m project3.campaign --list
python -m project3.campaign --name smoke --smoke
python -m project3.campaign --name screen --groups B D --methods optimization zem_zev --workers 2
python -m project3.campaign --name final --all --final --workers 2
python -m project3.campaign --name timing --cases A_identity A_eskf --seeds 0 10 --workers 1
python -m project3.analysis results/campaigns/final
python -m project3.plots   results/campaigns/final
python -m project3.campaign --name debug --cases D_cd_p0_55 --methods optimization --full-logs
```

Use at most as many workers as physical cores. `--seeds` cannot be combined with `--final`, so run the timing campaign without it.

Add a case: append it to `scenarios.json` with a `basis`, run `--list`, run it for both methods. Add a metric: add a column in `metrics.py` with a test; old campaigns can be re-analysed without rerunning.

Reading results:

| Pattern | Interpretation |
|---|---|
| L2 high, L1 low | Accurate but contact before or after the 33 s epoch |
| Fails with ESKF, passes with identity | Navigation sensitivity |
| Fails in both | Guidance or tracking sensitivity |
| Large actual violation, no commanded violation | Plant mismatch, not a guidance constraint error |
| `guidance_status` only | A replan failed but the held plan still reached the target |
| Results change between reruns | Wall-clock effect; see §6.3 |

## 10. Report and presentation

Suggested structure for the verification chapter: method (cases, seeds, metrics, statistics) → nominal (F1–F3) → initial dispersion (F4, F8) → navigation (F4, F7) → model mismatch (F8, F9) → combined (F10, F11) → comparison table → limitations → final question.

Comparison table, one row per metric: nominal terminal error, fuel, Δv, max tilt, L1 and L2 rates in `A_eskf` and `E_mc`, breaking points, compute time p95/max, solver failures. Add implementation effort and failure behaviour in words.

Final question (VER-8): rank candidate causes **by campaign evidence**, each with a redesign. Starting hypotheses to confirm or reject:

| Hypothesis | Possible redesign |
|---|---|
| Attitude slew limit and force direction are not modelled together | Include attitude dynamics or rate limits in guidance; allocate only achievable directions |
| Fixed final time with zero-velocity ground target | Free final time; terminal descent segment with a sink-rate target |
| Engine cannot throttle below the floor and cannot hover | Ignition-time margin; thrust reserve planned for the end |
| Drag, density and wind not estimated | Online disturbance estimation; replan with corrected model |
| Late GNSS loss | Relative terminal sensor; horizontal aiding near the pad |
| Replanning becomes infeasible and holds a stale plan | Soft terminal constraints, guaranteed fallback law |

Always state: assumed sensor values, designed (not sourced) dispersion ranges, ideal mass channel, point-mass aerodynamics, flat non-rotating Earth, no computation delay, no landing-gear contact model. These results do not certify a real Falcon 9.
