# Workflow and responsibilities

## Integration decisions

Both guidance implementations and the scenario framework are merged. Start with [HANDOFF.md](HANDOFF.md) for current commands, scoring and responsibilities; detailed integration and verification plans are in [Plan 1](PLAN_1_INTEGRATION.md) and [Plan 2](PLAN_2_VERIFICATION.md), and current campaign/verification results are logged in [PROGRESS.md](PROGRESS.md). Earlier measurements in the plans refer to their stated commits and do not replace current validation.

| ID | Decision |
|---|---|
| D1 | Use the shared pointing adapter: limited force and attitude reference stay aligned. Initial optimization correction runs before flight without a flight-time deadline; online correction retains explicit budgets and fallback status. Audit repeatability rather than assuming bitwise equality. |
| D2 | Preserve the 33 ± 0.25 s ([contact-time budget](CONTACT_TIMING.md)) fixed comparison and require actual soft contact, position/speed/pose/path/mass limits and deadlines. Optimization's event-terminated policy is a separate experiment. |
| D3 | Keep ideal auxiliary mass for the baseline and report that assumption. Existing mass-estimate-scale cases test errors without changing truth. |
| D4 | Guidance owners retain their designed command margins. The common 30° actual-force cone and 5° contact-tilt limit remain unchanged. |
| D5 | Both laws log raw_force_norm_n, saturated_min, saturated_max and saturated_tilt. ZEM/ZEV also logs its vector residuals, raw acceleration and raw force components. Values remain floats or strings. |

Optimization reruns may differ slightly because of numerical solves and explicit wall-clock failures. Standalone/campaign parity uses the existing independent-check tolerances (0.05 m position and 0.02 m/s velocity), and every score check must agree except measured deadline status. Exact trajectory differences remain visible in the repeatability audit.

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

Record each range and its source, or label it as a designed stress test. Use the same cases and seeds for both laws, report the number of repetitions, and include failed runs. Do not change the common terminal epoch separately for either law. See [Plan 1](PLAN_1_INTEGRATION.md), [Plan 2](PLAN_2_VERIFICATION.md), and [PROGRESS.md](PROGRESS.md) for the scenario definitions, verification methodology, and recorded campaign outputs.

## Final review of both guidance implementations

Kwanwoo checks that both laws:

- Use navigation estimates, the shared frame/units, and the same absolute terminal epoch.
- Apply gravity compensation and force limits consistently, exposing requested/applied differences.
- Handle terminal time, saturation, and solver failure explicitly.
- Produce the required logs and are compared under the same scenarios and evaluation rules.

The offline reference demonstrates feasibility of the stated 3-DOF problem; the diagnostic native follower checks the integration pipeline. Neither is the completed online optimization guidance or final two-law comparison.
Changes to the shared configuration require an updated rationale/source and regenerated reference evidence. Keep vehicle constants in the common configuration.
