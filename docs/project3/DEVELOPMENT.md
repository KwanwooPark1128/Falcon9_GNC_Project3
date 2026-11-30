# Workflow and responsibilities

## Open questions: please answer soon

Raised by Philipp (integration and tests) on 2026-11-29. Write your answer and the date under the question.

The numbers below come from temporary scripts on one laptop, run on commit `d8a238a` with `synthetic_eskf` navigation and seeds 0–19. The scripts are not in the repository, so treat the numbers as indicative ([details](PLAN_1_INTEGRATION.md#3-measured-status-read-before-writing-any-code)). ZEM/ZEV is not implemented yet and was not tested.

| ID | For | Question | Holds up |
|---|---|---|---|
| D1 | Kwanwoo | How do we fix the pointing mismatch on `main`? | Final test campaign |
| D2 | Kwanwoo | What counts as a successful landing? | Final test campaign and report |
| D3 | Kwanwoo | May guidance keep receiving the true mass? | Navigation description |
| D4 | Kwanwoo, Jaehyun | Who fixes the 30° tilt overshoot? | Passing results |
| D5 | Jaehyun, Kwanwoo | Do you agree on these logged diagnostic names? | Logging and plots |

### D1: Pointing mismatch (Kwanwoo)

The adapter limits the attitude reference to 2 deg/s but passes the unlimited force direction to the allocator. With `synthetic_eskf`, the optimization law passed 0 of 20 runs and 5 of them diverged (up to 150 m and 265 m/s).

The adapter change in `origin/fix/contact-aware-landing` (`c42631f`), applied on its own, removed the large misses (worst: 2.0 m, 1.9 m/s). It also causes tilt overshoot (D4), and nominal identity-navigation optimization then fails. The full branch also changes the tuning and the scoring; under it neither the reference follower nor optimization passed.

The branch is also not repeatable (identity navigation, optimization, same seed): in one series of four `run_native` calls the trajectories differed by up to 1.97 m at matching times, in another series of six by 0.02 m. Its planner decides whether to iterate again from the elapsed time (`project3/realtime.py`), so reruns and paired comparisons depend on computer load.

**Question:** do we merge the branch, or take only the adapter change and retune? Can the planner use a fixed iteration count?
**Suggestion:** fix this on `main` before any final run. Merging is preferable once D2 is agreed.

**Answer:** open

### D2: Success criterion (Kwanwoo)

The target is ground level with zero velocity at 33 s, the run ends at first contact, and the time tolerance is 0.01 s. With only the adapter change, all 40 runs (two methods, 20 seeds) ended within 2 m and 2 m/s, but 1 passed; 27 touched down early, by up to about 0.23 s.

**Question:** do we keep the fixed time ±0.01 s, also require real contact (as `c42631f` does), or widen the time window?
**Suggestion:** keep the current official rule until we change it here, and report position, speed, timing and contact separately.

**Answer:** open

### D3: Mass estimate (Kwanwoo)

Navigation copies the true mass to guidance and allocation; it is not estimated.

**Question:** is that acceptable for the baseline?
**Suggestion:** yes, stated as an assumption, plus one test case with a wrong mass estimate (±1%).

**Answer:** open

### D4: Tilt overshoot (Kwanwoo, Jaehyun)

With the adapter change, actual thrust tilt exceeds the 30° limit by 0.07–1.6° in many runs, which fails the `thrust_tilt` check.

**Question:** who adds the margin, and does it apply to both laws?
**Suggestion:** each guidance owner handles it in their own planning or tracking limits; integration does not change the limit.

**Answer:** open

### D5: Diagnostic names (Jaehyun, Kwanwoo)

Diagnostics may only be `float` or `str` values. For comparable logs and plots:

- **ZEM/ZEV:** `tgo_s`, `zem_e_m`, `zem_n_m`, `zem_u_m`, `zev_e_mps`, `zev_n_mps`, `zev_u_mps`, `raw_force_norm_n`, `saturated_min`, `saturated_max`, `saturated_tilt` (the last three 0 or 1).
- **Optimization:** the existing keys plus `raw_force_norm_n`, `saturated_min`, `saturated_max`, `saturated_tilt`.

**Question:** can you log these names?

**Answer:** open

## Shared starting point

**Kwanwoo has prepared the initial setup:** sourced problem definition, shared parameters, typed guidance contract, coordinate conversion, Team 4 parameter mapping, a saved independently checked held-force 3-DOF reference, and an actual native reference runner with common logging/scoring.

Start with the [problem](PROBLEM.md), [interface](INTERFACES.md), and saved results in the [code guide](CODE.md). Teammates do not need to repeat the legacy examples before beginning their assigned work.

**Why Team 4:** the plant, sensors/navigation, guidance, and attitude control have clear interfaces. Native C++ dynamics coexist with Python GNC. Keep one simulator/navigation foundation and switch the guidance law for a fair comparison.

## Ownership and deliverables

| Owner | Responsibilities | Deliverables |
|---|---|---|
| **Jaehyun — ZEM/ZEV guidance** | Implement `project3/zem_zev.py`. Calculate ZEM/ZEV from estimated position/velocity, the target, and time to go. Include gravity compensation, the shared force/cone limits, and terminal-time handling. | Working guidance class; derivation and code explanation; ZEM/ZEV histories; requested/applied force logs; nominal-case results. |
| **Kwanwoo — optimization guidance and final review** | Implement `project3/optimization.py`, using the common fixed terminal epoch and constraints. Review Team 4's optimization code as a starting point. Perform the final technical review of both guidance implementations and their integrated comparison. | Optimization formulation and working class; solver status, residuals, and runtime logs; final review of both laws; reviewed comparison results. |
| **Anand and Philipp — navigation, integration, and repeated tests (joint)** | Work together on the navigation part, connect both laws to the same Team 4 plant/sensors/navigation/control, configure multiple scenarios, and run repeated simulations. Extend the supplied logger/evaluator for scenario aggregation and compare both laws with identical conditions and paired seeds. | Navigation configuration and accuracy checks; one runner with guidance-method selection; scenario definitions and repeat-run commands; CSV/JSON logs, failure records, comparison tables, and figures. |

Anand and Philipp share the complete navigation/integration/testing workstream.

## Workflow

| Step | Work | Completion evidence |
|---|---|---|
| **1. Shared setup — supplied** | Use the common initial state, target, 33 s terminal epoch, nonzero thrust floor, and cited assumptions. | Shared configuration and source audit. |
| **2. Interface baseline — supplied** | Use Estimate → GuidanceCommand with ENU, SI units, and one episode clock. | Contract checks, cached multirate adapter, nonlinear candidate validator, independent held-force replay and native reference/sensor integration checks. |
| **3. Parallel implementation** | Jaehyun develops ZEM/ZEV; Kwanwoo develops optimization; Anand and Philipp develop navigation, scenario integration, repeated runs and result aggregation. | Both guidance classes and the common integration/test framework. |
| **4. Nominal integration** | Run each law through the same simulator, navigation, attitude control, and actuators. Change only the guidance method. | Position/velocity, thrust, fuel, constraint, and computation-time comparisons. |
| **5. Scenario and repeated tests** | Anand and Philipp configure the agreed cases and run both laws under matching conditions. Developers resolve issues found in their laws. | Reproducible repeated runs, paired seeds, aggregate metrics, and retained failures. |
| **6. Final review and reporting** | Kwanwoo reviews both implementations and the integrated evidence. Everyone supplies the explanation and figures for their work. | Reviewed code, common comparison tables/plots, assumptions, limitations, report, and presentation. |

The guidance developers do not wait for one another. Anand and Philipp can run the supplied reference follower through identity or synthetic navigation and build repeated-run processing before both implementations arrive.

## Scenario coverage

Anand and Philipp jointly prepare:

- **Nominal:** common initial state and baseline model.
- **Initial-state dispersion:** position and velocity variations.
- **Navigation uncertainty:** measurement noise, estimation errors, and configured outages/dropouts.
- **Model mismatch:** mass, thrust, and drag variations.
- **Combined stress cases:** selected combinations of the above.

Record each range and its source, or label it as a designed stress test. Use the same cases and seeds for both laws, report the number of repetitions, and include failed runs. Do not change the common terminal epoch separately for either law.

## Final review of both guidance implementations

Kwanwoo checks that both laws:

- Use navigation estimates, the shared frame/units, and the same absolute terminal epoch.
- Apply gravity compensation and force limits consistently, exposing requested/applied differences.
- Handle terminal time, saturation, and solver failure explicitly.
- Produce the required logs and are compared under the same scenarios and evaluation rules.

The offline reference demonstrates feasibility of the stated 3-DOF problem; the diagnostic native follower checks the integration pipeline. Neither is the completed online optimization guidance or final two-law comparison.
Changes to the shared configuration require an updated rationale/source and regenerated reference evidence. Keep vehicle constants in the common configuration.
