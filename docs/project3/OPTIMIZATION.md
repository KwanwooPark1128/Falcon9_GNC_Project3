# Optimization guidance

## Run

```console
python -m pip install -e ".[dev,optimization]"
python -m project3.native --method optimization --navigation identity --output results/optimization
python -m project3.benchmark --repeats 3 --output results/realtime_benchmark.json
```

The native factory completes preflight preparation before advancing the simulation clock. Direct callers use initialize(problem), prepare(), then update(estimate). A failed preflight aborts startup.

## Execution flow

| Phase | Code | Work |
|---|---|---|
| Preflight | optimization.py → optimal_control.py | Solve and independently validate the initial nonlinear trajectory; prepare derivative functions and warm up the corrector |
| Every 2 s, with at least 6 s remaining | realtime.py | Use the current estimate to solve one small regularized sequential QP correction, ending at the same absolute 33 s epoch |
| Every 0.1 s | optimization.py | Track the latest accepted trajectory and project the requested force into the common limits |
| Every accepted correction | planning.py | Replay the original nonlinear dynamics in C++ at 0.01 s and check terminal/path constraints |
| Every guidance tick | team4_adapter.py | Convert coordinates, construct continuous pointing, and time the full adapter call |
| After execution | evaluation.py | Require both targeting/path checks and zero guidance deadline misses |

Replanning is disabled below 6 s remaining; the last nominal replan is at t = 26 s. The accepted trajectory continues with 0.1 s feedback. This terminal policy avoids ill-conditioned short-horizon corrections. It does not stop guidance updates or change the 33 s target.

## Online optimization

The initial multiple-shooting NLP has 3,307 variables at the full horizon. The online correction has 36 variables: three force corrections at each of 12 piecewise-linear knots. The resulting forces are still executed with the common 0.1 s zero-order hold.

CasADi propagates the full variable-mass nonlinear dynamics and their derivatives. State sensitivities propagate through those derivatives. Clarabel solves the quadratic subproblem with linearized terminal, force, tilt, slew, altitude, vertical-speed and mass conditions.

The objective uses the final-mass gradient, the existing force-smoothness term and a proximal regularizer. A bounded correction trust region limits linearization error. Linear inequality rows are screened only when their slack exceeds the greatest change possible inside that trust region. Original nonlinear feasibility is checked separately; the method does not claim convergence to a globally optimal solution.

Defaults use a 5% force-span reserve for the preflight plan. Online correction keeps 90% of that reserve, providing limited correction authority while retaining a margin to the physical envelope. The planning cone is 25°, planned slew target 1.8 deg/s, normalized correction trust radius 0.01, and QP regularization 0.05. These are algorithm design settings in optimization.json, not hardware specifications. Common initial conditions, physical limits and terminal epoch are unchanged.

The QP has a 35 ms solver limit; this is only part of the total 100 ms adapter budget. BLAS work inside the corrector and the QP solver use one thread. Thread limits are restored after each correction.

## Validation and failures

A candidate must pass the 0.01 s C++ rollout before it replaces the accepted plan. The validation equations are implemented independently of the CasADi optimization model. Full-history parity tests against the original Python validator run at 0.01 and 0.005 s; both validators preserve ground misses. Actual force norms/cone, ground/corridor, descent, mass and tight terminal residuals are checked. Planned direction slew is also checked nonlinearly against the common rate.

A timeout, infeasible QP or rejected nonlinear rollout preserves the last accepted plan with status fallback. The common evaluator retains that failure even if the final target is reached. Deadline misses also fail the common score. Preparation time is reported separately as guidance_preparation_time_s; compute_time_s includes coordinate conversion, guidance, logging preparation and pointing construction.

See the [repeated native benchmark](../../artifacts/project3/realtime_summary.json) and [representative run](../../artifacts/project3/optimization_summary.json). Results use identity navigation and a stationary environment. Native contact classification is separate from fixed-epoch targeting. Desktop timing measurements are empirical, not a hard real-time scheduling guarantee. The plant still uses the common sampled-command timing; this benchmark does not model variable computation/transport delay.

## Files and sources

- optimization.py: preflight, scheduling, feedback and visible failure status.
- optimal_control.py: full nonlinear preflight planner and accepted-plan representation.
- realtime.py: sensitivities, reduced QP and nonlinear acceptance.
- symbolic_model.py: differentiable RK4 dynamics matching model.py.
- config/optimization.json: algorithm settings.
- src/native/point_mass.cpp: fast RK4 validation kernel, registered through frames.cpp.
- benchmark.py: repeated native timing and targeting evidence.

Physics and boundary sources: [PROBLEM.md](PROBLEM.md), [SOURCES.md](SOURCES.md).
Software APIs: [CasADi](https://web.casadi.org/docs/), [Clarabel Python](https://clarabel.org/stable/python/getting_started_py/), [Clarabel settings](https://clarabel.org/stable/api_settings/).
