# Project 3 Integration & Verification Progress

Base commit: `4136ef2` (`main`).

## T0: Environment setup and starter installation

- **Commands run:**
  - `python3 -m venv .venv`
  - `.venv/bin/python -m pip install -e ".[dev,optimization]"`
  - `cp docs/project3/starter/{episode.py,cases.py,metrics.py} project3/`
  - `cp docs/project3/starter/scenarios.json project3/config/`
  - `cp docs/project3/starter/test_episode.py tests/project3/`
  - `.venv/bin/python -m unittest discover -s project3/tests`
  - `.venv/bin/python -m ruff check project3 tests/project3`
  - `.venv/bin/python -m pytest tests/project3 tests/sim/test_multirate.py tests/gnc/test_allocation.py tests/test_synthetic_eskf.py -q -rs`
- **Result:**
  - 30 unittest tests passed.
  - `ruff check` passed with 0 issues.
  - 67 pytest tests passed (49 existing + 18 new, 0 skipped) in 122.80 s.
- **Open problems:** None.

## T1: Reproduce reference numbers

- **Commands run:**
  - Ran `run_episode(expand(load_cases()[cid], "reference", 0))` for all 7 rows of `starter/README.md §3` on commit `4136ef2`, saving outputs to `results/check/<cid>` (`full_logs=True` for `D_cd_p0_55`).
- **Result (all 7 match reference numbers):**
  - `A_identity`: pos=0.542 m, vel=0.017 m/s, t=33.000 s, pass=True
  - `A_eskf`: pos=0.774 m, vel=1.034 m/s, t=32.878 s, pass=False
  - `D_thrust_p0_98`: pos=0.195 m, vel=2.747 m/s, t=32.682 s, pass=False
  - `D_cd_p0_55`: pos=80.438 m, vel=247.316 m/s, t=19.963 s, pass=False
  - `D_wind_toward_east_5`: pos=0.659 m, vel=0.238 m/s, t=32.971 s, pass=False
  - `C_outlier_gated`: pos=0.740 m, vel=1.055 m/s, t=32.876 s, pass=False
  - `C_outlier_ungated`: pos=1.926 m, vel=1.744 m/s, t=33.000 s, pass=False
- **Open problems:** None.

## T2: Campaign runner (`project3/campaign.py`)

- **Commands run:**
  - `.venv/bin/python -m project3.campaign --list`
  - `.venv/bin/python -m ruff check project3 tests/project3`
  - `.venv/bin/python -m pytest tests/project3/test_campaign.py -v`
  - `.venv/bin/python -m project3.campaign --name smoke --smoke --methods reference optimization --workers 2`
- **Result:**
  - `--list` reports 140 cases and 1448 episodes per method for `--all` (excluding `E_mc_half`).
  - All 9 tests in `tests/project3/test_campaign.py` passed (list counts, smoke selection, `--final` guards, resume skip/rerun, forced crash/exception recording, serial-equals-two-workers).
  - Smoke campaign completed on commit `4136ef2` with 14/14 episodes completed in 78.9 s (`results/campaigns/smoke/`).
- **Open problems:** None.

## T3: Extended metrics (`project3/metrics.py`) and analysis (`project3/analysis.py`)

- **Commands run:**
  - `.venv/bin/python -m ruff check project3 tests/project3`
  - `.venv/bin/python -m pytest tests/project3/test_analysis.py -v`
  - `.venv/bin/python -m project3.analysis results/campaigns/smoke` (run twice, compared SHA-256 of all outputs)
- **Result:**
  - Extended `episode_row` in `project3/metrics.py` with all remaining Plan 2 §4.2 columns (group, hashes, sampled parameters, individual `check_*` booleans, time error, touchdown contact metrics, force/tilt/vertical-speed/dry-mass constraints, command tilt/rate/RMS, solver timing/failures, NEES coverage).
  - Implemented `project3/analysis.py` producing `episodes.csv`, `summary_by_case.json`, and `comparison.md` (with `not_implemented` exclusion, mixed-commit guard, exact McNemar p-values, and seeded 10,000-resample bootstrap 95% CIs; fuel filtered to paired runs with `end_time_s >= 32.9` and not diverged).
  - All 5 tests in `tests/project3/test_analysis.py` passed; `ruff check` passed.
  - Running `project3.analysis` twice on `results/campaigns/smoke` produced byte-identical `episodes.csv`, `summary_by_case.json`, and `comparison.md`.
- **Open problems:** None.

## T4: Navigation accuracy and consistency check (`project3/nav_check.py`)

- **Commands run:**
  - `.venv/bin/python -m ruff check project3 tests/project3`
  - `.venv/bin/python -m pytest tests/project3/test_nav_check.py -v`
  - `.venv/bin/python -m project3.nav_check --seeds 20 --output results/nav_check`
- **Result (`A_eskf`, `reference`, seeds 0–19, commit `4136ef2`):**
  - Position norm RMSE median: 0.541 m; end error median: 0.234 m (max 0.555 m).
  - Velocity norm RMSE median: 0.076 m/s; end error median: 0.037 m/s (max 0.114 m/s).
  - Seeds 0–4 end errors: 0.145–0.288 m (< 1.0 m) and 0.024–0.056 m/s (< 0.2 m/s).
  - Per-axis 3σ coverage median = 1.000 across all 6 ENU axes (min across seeds: 0.960 pos U, 0.939 vel U).
  - 6-state mean NEES across 20 seeds: 92.2% of common epochs inside 95% χ²(120)/20 bounds `[4.58, 7.61]`, overall mean 6.05 (brief transient excursion near t ≈ 20 s peaking around 10.8).
  - Outputs: `results/nav_check/nav_report.json`, `results/nav_check/nav_errors.png`, `results/nav_check/nav_nees.png` (both figures inspected).
- **Open problems:** None.

## Post-T4: Reproduce Plan 1 §3.1 (seeds 0–19) and update documentation

- **Commands run:**
  - `.venv/bin/python -m project3.campaign --name baseline_s20 --cases A_identity --methods reference optimization --workers 2`
  - `.venv/bin/python -m project3.campaign --name baseline_s20 --cases A_eskf --seeds 0 20 --methods reference optimization --workers 2`
  - `.venv/bin/python -m project3.analysis results/campaigns/baseline_s20`
- **Result (`baseline_s20`, base commit `4136ef2`):**
  - `A_identity` (seed 0): `reference` 1/1 pass (0.54 m, 0.02 m/s); `optimization` 1/1 pass (0.38 m, 0.07 m/s).
  - `A_eskf` (seeds 0–19): `reference` 5/20 L1 pass, 20/20 L2 terminal_ok, 0 diverged, 13 early contacts (min 32.772 s); `optimization` 0/20 L1 pass, 15/20 L2 terminal_ok, 5 diverged (up to 150.02 m, 265.19 m/s), 17 early contacts, 19 runs with fallback ticks.
  - Updated `docs/project3/PLAN_1_INTEGRATION.md` (§3.1 and §8) and `docs/project3/CODE.md`.
- **Open problems:** Team decisions D1–D5 in `docs/project3/DEVELOPMENT.md` remain open; Plan 2 tasks T5–T8 (figures, verification checklist, screening, final campaign) are next once ready.

## Plan 1 Hardening (adapted 2026-11-30)

- **Changes implemented (uncommitted on `integration_philipp`):**
  1. Direct no-truth-leakage proof (`test_guidance_receives_navigation_estimate_never_truth` in `tests/project3/test_episode.py`).
  2. Attitude estimation error logged in `series.npz` (`nav_att_err_deg`), `metrics.py` (`nav_attitude_rmse_deg`, `nav_attitude_end_deg`), and `nav_check.py` (`nav_attitude.png`).
  3. `nav_check.py` extended with `--case <ID>` (e.g. `C_bias_random`) and `--ins-comparison` (offline INS-only vs. ESKF via `validation.navigation.write_navigation_comparison`).
  4. `campaign.py` extended with `--verify-serial N` repeatability audit (`repeatability_check.json`, distinguishing `guidance_deadline`-only flips from physics/level flips).
  5. Self-activating ZEM/ZEV contract test (`test_zem_zev_contract_self_activating`).
- **Results (`nav_check --seeds 20 --ins-comparison --output results/nav_check`, commit `9a0bfe6`):**
  - Closed-loop 20-seed attitude error: median RMSE 0.622 deg, end median 0.287 deg (max 0.797 deg).
  - Offline INS-only vs. ESKF (seed 0): INS-only pos RMSE 101.49 m / vel RMSE 7.97 m/s / att RMSE 1.43 deg vs. ESKF pos RMSE 0.64 m / vel RMSE 0.070 m/s / att RMSE 0.58 deg; vertical-velocity 3σ coverage = 0.887 (reported as-is).

## T5 & T6 + Plan 2 Analysis Enhancements (2026-12-01, base commit `3fdc3fd`)

- **Changes implemented:**
  1. Extended `project3/analysis.py` with Plan 2 §7 & §10 deliverables: `compute_breaking_points` (`breaking_points.json`), `compute_mc_sensitivity` (Spearman rank correlations + tercile failure rates in `sensitivity.json`), `compute_failure_breakdown` (`failure_breakdown.json`), and `build_report_table` (`report_table.md`). Added unit tests in `tests/project3/test_analysis.py`.
  2. Implemented `project3/plots.py` (T5) generating `F01`–`F11` and `figures_manifest.json` strictly from stored campaign logs, with fixed Okabe-Ito method colors, units, commit/N footers, symlog tornado scaling when outliers exceed 20 m, and distinct failure-mode palette. Added unit tests in `tests/project3/test_plots.py`.
  3. Implemented automated T6 ("Verify the verification") test suite in `tests/project3/test_verify_verification.py`: `A_identity` parity against `project3.native` for both `zem_zev` and `optimization` (D1 tolerances), zero-perturbation identity, non-zero perturbation trajectory sensitivity, and independent re-derivation of final state, fuel, and Δv from `series.npz`.
  4. Updated `docs/project3/PLAN_2_VERIFICATION.md` §6 to reflect resolved D1–D5, `contact_timing.py`, separate optimized-time track, and implemented verification software.
- **Commands run & results:**
  - `.venv/bin/python -m pytest tests/project3/test_analysis.py tests/project3/test_plots.py tests/project3/test_verify_verification.py -q`: all tests passed (6 + 2 + 4 = 12 passed).
  - `.venv/bin/python -m project3.analysis results/campaigns/latex_matched`: wrote `episodes.csv`, `summary_by_case.json`, `comparison.md`, `breaking_points.json`, `sensitivity.json`, `failure_breakdown.json`, `report_table.md`.
  - `.venv/bin/python -m project3.plots results/campaigns/latex_matched`: generated all 11 figures (`F01`–`F11`, 0 skipped); every figure opened and visually verified.
- **Open items for final campaign (T8):**
  - Full `--all --final` campaign (2,896 episodes across Groups A–E, ~3–6 h on 2 physical cores) and serial timing run (`--cases A_identity A_eskf --seeds 0 10 --workers 1`) require a clean git commit and human go-ahead; `contact_timing --campaign` requires a `--full-logs` `A_eskf` run (`navigation.npz`).

## Screening, Timing, Navigation, Contact-Timing & Optimized-Time Campaigns (2026-12-01, commit `a5bd139`, `git_dirty: false`)

- **Serial Timing & Contact-Timing Budget (`results/campaigns/timing_v2`, `--workers 1 --full-logs`, `A_identity` + `A_eskf` seeds `0..10`, 40/40 completed):**
  - `A_eskf` (10 seeds): `zem_zev` 10/10 L1/L2, `optimization` 10/10 L1/L2.
  - Serial compute time (i7-7500U, 100 ms deadline): `zem_zev` p95 = `0.82 ms` (max `0.87 ms`), `optimization` p95 = `1.95 ms` (max `2.33 ms`), `0` deadline misses, `0/20` fallback episodes.
  - Contact-timing budget (`project3.contact_timing --campaign results/campaigns/timing_v2/A_eskf`): **20/20 `assumptions_met: true`** (actual height $\sigma_{\max} \approx 0.064\text{ m} \le 0.0712\text{ m}$, radar span `18.15–18.55 s` $\ge 15\text{ s}$, GNSS gap $\le 0.167\text{ s} \le 0.30\text{ s}$, final-second tilt $\le 2.82^\circ \le 5.0^\circ$).
  - Repeatability (`--verify-serial 4`): **4/4 exact trajectory matches** (`0.0 m`, `0.0 m/s`, `0` level flips).
- **Navigation Check (`results/nav_check_v2` & `results/nav_check_bias_v2`, 20 seeds each):**
  - `A_eskf`: Pos RMSE median `0.541 m` (end `0.233 m`, max `0.555 m`), Vel RMSE `0.075 m/s` (end `0.038 m/s`), Att RMSE `0.589 deg`, Mean NEES in 95% bounds `92.5%` (mean `6.04`).
  - `C_bias_random`: Pos RMSE `0.541 m` (end `0.233 m`), Vel RMSE `0.074 m/s`, Att RMSE `0.590 deg`, Mean NEES in bounds `92.1%` (mean `6.02`).
- **Groups A/B/D Identity Screening (`results/campaigns/screen_bd`, 108 cases × 2 methods = 216/216 completed, `--workers 2`):**
  - `zem_zev`: **96/108 L1**, **107/108 L2** (sole L2 break: `D_tvc_pitch = -0.0044 rad`; 11 L1-only failures on `common_thrust_bounds` under thrust mismatch; 0 solver failures).
  - `optimization`: **53/108 L1**, **98/108 L2** (L2 breaks: `B_pos_E -50 m`, `B_pos_U -50 m`, `B_vel_E -5 m/s`, `D_cd 0.60`, `D_eff 0.98`, `D_thrust 0.98/1.02`, plus `D_actuator` at `4.54 m / 7.76 m/s`; 38 L1-only failures from `guidance_status` / `MaxTime` under 2-worker CPU load).
  - `D_gravity` (±0.1%): both laws pass L1 & L2 cleanly.
- **Group C Navigation Uncertainty & Group E Monte Carlo (`results/campaigns/screen_ce`, 210/210 completed, `--workers 2`):**
  - `A_eskf` (20 seeds): `zem_zev` 20/20 L1 (100%, [84–100%]), `optimization` 18/20 L1 (90%, [70–97%]), both 20/20 L2; median pos error `optimization` `0.535 m` vs `zem_zev` `0.719 m` (paired $\Delta$ `-0.262 m`, 95% CI `[-0.387, -0.009] m`).
  - Most damaging Group C sensor failures (5 seeds each): `C_out_late` (GNSS outage 20–33 s: L1 0/5 `zem_zev`, 1/5 `optimization`), `C_gnss_x4_unaware` (L2 4/5 `zem_zev` vs 1/5 `optimization`), `C_outlier_ungated` (gated restores 5/5 L1/L2 for both!), `C_radar_x4` (L1 2/5 `zem_zev`, 4/5 `optimization`), `C_mass_est_m1`/`p1` (`zem_zev` 5/5 L1, `optimization` 0/5 L1 due to `guidance_status` / mass mismatch).
  - `E_mc` (20 seeds, combined stress with realistic actuators): `zem_zev` **5/20 L1 (25%)**, **17/20 L2 (85%, [64–95%])**, **0/20 diverged**; `optimization` **0/20 L1**, **0/20 L2** (McNemar L2 $p < 0.0001$, 0/17), **2/20 diverged** — directly driven by realistic actuator lag (`D_actuator`) and online QP infeasibility/timeout.
  - Top `E_mc` Spearman position-error drivers (n=20): `optimization` → `param_cda` ($\rho = -0.514, p = 0.020$); `zem_zev` → `param_accel_bias_2` ($\rho = -0.580, p = 0.007$), `param_wind_speed_mps` ($\rho = -0.528, p = 0.017$), `param_initial_velocity_offset_enu_mps_0` ($\rho = -0.526, p = 0.017$).
- **Separate Optimized-Time Track (`results/campaigns/optimized_eval`, `--time-policy optimized`, `A_eskf` seeds `0..5`, `optimization` only):**
  - 4/5 L1 (80%, [38–96%]), 5/5 L2 (100%), median pos `0.769 m`, median speed `0.892 m/s`, `0` deadline misses, `1/5` fallback episode.
