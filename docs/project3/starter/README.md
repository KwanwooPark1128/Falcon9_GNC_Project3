# Agent handoff: integration and verification

Start here if you are implementing [Plan 1](../PLAN_1_INTEGRATION.md) or [Plan 2](../PLAN_2_VERIFICATION.md).
The plans explain *why*. This page says *what to do, in which order, and when to stop*.
Where this page or the files beside it differ from a plan, follow these files.

## 1. Rules

1. Do one task card at a time. A card is finished only when its check command has run and you have read its output.
2. After each card, add to `docs/project3/PROGRESS.md`: card, commands run, result, open problems.
3. Never edit: `project3/config/benchmark.json`, `project3/config/optimization.json`, `contracts.py`, `zem_zev.py`, `optimization.py`, `realtime.py`, `optimal_control.py`, `evaluation.py`, `team4_adapter.py`, anything under `src/` or `artifacts/project3/`.
4. Never make a test or result pass by changing a tolerance, limit, case value, seed list, assertion or check.
5. Never drop, retry or overwrite a failed run to get a better number. Failures are results.
6. Report only numbers produced by commands you ran. Say which commit, seeds and case.
7. Commit only if the human asked for commits. Never push, merge or rebase.

### Stop and ask a human when

- a test in `test_episode.py` fails or is skipped, and you did not change the code it tests;
- a reference number in §3 does not match;
- a task seems to need a file from rule 3;
- a perturbation has no effect, or a result is surprisingly good;
- the next step depends on an open question in [DEVELOPMENT.md](../DEVELOPMENT.md#open-questions-please-answer-soon).

Many failing runs are **expected** today (pointing mismatch, see Plan 1 §3.2). Do not try to fix guidance.

## 2. What is already written

| File here | Copy to | Content |
|---|---|---|
| `episode.py` | `project3/` | `EpisodeSpec`, `run_episode`, navigation wrapper, `write_episode` |
| `cases.py` | `project3/` | Loads cases, samples reproducibly, builds paired specs |
| `metrics.py` | `project3/` | One result row per episode directory, Wilson interval |
| `scenarios.json` | `project3/config/` | All 140 cases with numeric values |
| `test_episode.py` | `tests/project3/` | 18 checks of the above |

Tested on 2026-11-29 on commit `d8a238a` (Ubuntu, Python 3.14.4): 18 pass, the existing tests still pass, ruff is clean, and each of the 140 cases ran once with the `reference` method on its first seed and changed the trajectory against nominal. Not tested: Windows, ZEM/ZEV (not implemented), full seed lists, the optimization method across all cases.

This code was written with AI assistance and has not been reviewed by the team. Read it before relying on it.

`native.py` stays unchanged. The equivalence test compares the new runner against it, so do not make `run_native` call `run_episode`.

## 3. Install (card T0)

From the repository root:

```console
python3 -m venv .venv && . .venv/bin/activate
python -m pip install -e ".[dev,optimization]"
cp docs/project3/starter/{episode.py,cases.py,metrics.py} project3/
cp docs/project3/starter/scenarios.json project3/config/
cp docs/project3/starter/test_episode.py tests/project3/
python -m pytest tests/project3 tests/sim/test_multirate.py tests/gnc/test_allocation.py tests/test_synthetic_eskf.py -q -rs
python -m unittest discover -s project3/tests
python -m ruff check project3 tests/project3
```

Expected: 67 pytest tests pass (49 existing, 18 new; a few minutes), 30 unittest tests pass, ruff reports nothing.

On Windows, copy the files by hand and activate with `.venv\Scripts\activate`.

Reference numbers, `reference` method, seed 0 (agreement to about 0.01 is enough across machines):

| Run | Position error | Speed error | End time | Official pass |
|---|---|---|---|---|
| identity, nominal | 0.542 m | 0.017 m/s | 33.000 s | yes |
| `A_eskf` | 0.774 m | 1.034 m/s | 32.878 s | no |
| `D_thrust_p0_98` | 0.195 m | 2.747 m/s | 32.682 s | no |
| `D_cd_p0_55` | 80.4 m | 247.3 m/s | 19.96 s | no |
| `D_wind_toward_east_5` | 0.659 m | 0.238 m/s | 32.971 s | no |
| `C_outlier_gated` | 0.740 m | 1.055 m/s | 32.876 s | no |
| `C_outlier_ungated` | 1.926 m | 1.744 m/s | 33.000 s | no |

If `origin/fix/contact-aware-landing` has been merged, these numbers no longer apply. That branch is also **not repeatable**: its own `run_native`, same seed, sometimes varies (up to 1.97 m along the path seen once) because the planner's iteration count depends on elapsed time. There the optimization equivalence test may pass, skip or fail. Stop and ask.

## 4. Data contract

`write_episode(output, directory)` produces the following. Later cards read **only** these files.

| File | When | Content |
|---|---|---|
| `manifest.json` | always | `spec`, `outcome`, `git_commit`, `git_dirty` (tracked files only), config hashes, machine, `workers`, time |
| `summary.json` | always | `outcome`, `error`, `score` (`null` unless completed) |
| `series.npz` | completed runs | Below; about 0.8 MB |
| `resolved_config_*.yaml`, `navigation.npz`, `actuators.npz`, `guidance.json`, ... | `full_logs=True` | About 2.9 MB in total |

`outcome` is `completed`, `preflight_failed`, `not_implemented` or `runtime_error`.

All vectors are ENU and SI. `N` ≈ 3300 rows at 10 ms, `M` ≈ `N` navigation samples, `K` ≈ 330 guidance solves.

| Key | Shape | Meaning |
|---|---|---|
| `t`, `r`, `v`, `mass` | N, N×3, N×3, N | Truth; the last row is 33 s or first ground contact |
| `force` | N×3 | Actual plant force, N |
| `q_bn` | N×4 | Native body-to-NED quaternion (not ENU) |
| `nav_t` | M | Navigation epochs |
| `nav_truth_r`, `nav_truth_v`, `nav_est_r`, `nav_est_v` | M×3 | Truth and estimate at the same epochs |
| `cov_diag`, `nees` | M×6, M | ESKF only: variances (position, velocity) and 6-state NEES |
| `g_t`, `g_est_r`, `g_est_v`, `g_est_mass` | K, K×3, K×3, K | What guidance received |
| `g_requested`, `g_limited` | K×3 | Commanded force; `g_limited` is NaN until the adapter logs it |
| `g_compute_s`, `g_status`, `g_failure` | K | Time, status string, failure text |

## 5. Task cards

Order matters. Names and options below are the interface; keep them.

### T1: Reproduce the reference numbers
Run the seven rows of §3 with `run_episode` and `expand`. Example:

```python
from project3.cases import expand, load_cases
from project3.episode import run_episode, write_episode

out = run_episode(expand(load_cases()["D_cd_p0_55"], "reference", 0))
write_episode(out, "results/check/D_cd_p0_55", full_logs=True)
print(out.outcome, out.score["terminal_position_error_m"], out.score["passed"])
```

Done when: all rows match and are noted in `PROGRESS.md`.

### T2: Campaign runner, `project3/campaign.py`
```console
python -m project3.campaign --list
python -m project3.campaign --name NAME [--cases ID ...] [--groups A B ...] [--smoke] [--all]
        [--methods M ...] [--seeds FIRST END] [--workers N] [--final] [--full-logs]
```
- Output: `results/campaigns/NAME/<case_id>/<method>/seed_<n>/` plus `results/campaigns/NAME/campaign.json`.
- Start one child process per episode, so the parent can record a hard crash (works on Python 3.10); set `OMP_NUM_THREADS=1` and `OPENBLAS_NUM_THREADS=1` before numpy is imported.
- Default methods come from `scenarios.json`. Default `--workers 1`; never more than the physical cores.
- `--all` excludes `E_mc_half`. `--smoke`: seeds 0–1 of `A_eskf`, and seed 0 of `A_identity`, `B_pos_E_p2`, `C_out_late`, `D_cd_p0_55`, `E_mc`.
- `--seeds` overrides the case's range (tuning uses 1000 and up).
- Resume: skip a directory whose `manifest.json` has the same `spec`, `git_commit` and hashes. Compare specs after a JSON round trip, because tuples become lists.
- A worker that crashes must still leave `manifest.json` and `summary.json` with `runtime_error`.
- `--final` refuses seed overrides, modified tracked files and untracked files under `project3/` (the manifest's `git_dirty` does not see untracked files).

Done when: tests show resume, a forced exception and serial-equals-two-workers; `--list` shows 140 cases and 1448 episodes per method for `--all`; the smoke campaign completes with `--methods reference optimization`.

### T3: Analysis, `project3/analysis.py`
`python -m project3.analysis results/campaigns/NAME` writes into `NAME/analysis/`:
- `episodes.csv`: `episode_row` for every directory. Extend it with the remaining columns of Plan 2 §4.2 that are not there yet; add a test for each.
- `summary_by_case.json`: per case and method: runs, counts per outcome, k and Wilson interval for `official_pass`, `terminal_ok`, `soft_contact`, `diverged`; median, p5, p95 and worst of position and speed error.
- `comparison.md`: per case, paired by seed: exact McNemar p-value (`scipy.stats.binomtest(b, b + c, 0.5)`, where b and c count the two kinds of disagreement; report 1.0 if b + c = 0) and median paired difference of errors and fuel with bootstrap 95% interval (10 000 resamples, seed 0).

Exclude `not_implemented` from all rates and list it. Compare fuel only when both runs end at ≥ 32.9 s and neither diverged. Refuse to mix different `git_commit` values unless `--allow-mixed` is given, and then say so in the output.

Done when: tests with hand-made rows pass and running twice gives identical files.

### T4: Navigation check, `project3/nav_check.py`
`python -m project3.nav_check --seeds 20 --output results/nav_check` runs `A_eskf` with `reference`.
Report per ENU axis error, RMSE, max and end value; 3σ coverage from `cov_diag`; NEES from `nees` against χ²(6) 95% bounds `scipy.stats.chi2.ppf([0.025, 0.975], 6)`; across seeds, mean NEES per epoch against `chi2.ppf([0.025, 0.975], 6 * n) / n`, using only epochs every seed reaches.

Done when: `nav_report.json` and the error figure exist, with end position error < 1.0 m and end speed error < 0.2 m/s for seeds 0–4.

### T5: Figures, `project3/plots.py`
`python -m project3.plots results/campaigns/NAME` writes F1–F11 of Plan 2 §5 to `NAME/figures/`, from stored files only. Label axes with units; one fixed colour per method; put case, method, number of runs and commit on each figure.

Done when: all figures exist and you have **opened each one** and checked it against `episodes.csv`.

### T6: Verify the verification
The checklist in [Plan 2 §8](../PLAN_2_VERIFICATION.md#verify-the-verification).

### T7: Screening campaign
Groups B and D, identity cases, both available methods. Summarise which cases fail and the first symptom. This is a "before fix" result; label it so.

### T8: Final campaign (needs a human go-ahead)
Only after D1 and D2 are answered, both laws are frozen and Kwanwoo has reviewed them. Use `--all --final`. Plan about 2900 episodes, 3–6 hours and 2.4 GB. Timing claims come from a separate one-worker run (Plan 2 §6.3).

## 6. Keep these for a human

- Choosing the success criterion and the code base (D1, D2).
- Saying **why** something fails. An agent may collect evidence and propose a cause; a person confirms it with an isolating rerun.
- Ranking the two guidance laws, the answer to the course's final question, and every claim in the report.
- Deciding whether a case range is reasonable. All are chosen stress levels, not Falcon 9 specifications.

## 7. Traps already found

| Trap | Effect |
|---|---|
| `cfg.scenario.ic.r_ned += offset` | Appends three numbers instead of adding |
| Catching `PlanningError` around `build_gnc` | Hydra wraps it; the failure is misclassified |
| Calling `initial_memory` on identity navigation | The method does not exist |
| Setting a filter-only key (gates, priors) as a sensor override | Silently does nothing; `EpisodeSpec` now refuses it |
| Perturbing `thrust_vac` in the shared config | The allocator compensates it |
| `fault.thrust_scale` versus `thrust_vac` | Only the first leaves mass flow unchanged |
| Wind `mean0` | Velocity of the air in NED: `[0, 5, 0]` blows **toward** east |
| Exit code 1 from `project3.native` | Failed score, not a crash |
| Running from outside the repository root | `No module named project3` |
