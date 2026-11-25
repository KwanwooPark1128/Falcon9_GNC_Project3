# Optimization guidance

## Run

From the repository root:

```console
python -m pip install -e ".[dev,optimization]"
python -m project3.native --method optimization --navigation identity --output results/optimization
```

Use synthetic_eskf navigation for sensor/estimator experiments. Identity navigation is the deterministic integration baseline.

## Code

| File | Responsibility |
|---|---|
| project3/optimization.py | Replan scheduling, tracking correction, explicit failure status |
| project3/optimal_control.py | Nonlinear program, warm start, independent validation, accepted plan |
| project3/symbolic_model.py | Differentiable RK4 dynamics matching project3/model.py |
| project3/config/optimization.json | Algorithm settings and tracking reserves |

At a planning epoch, the current navigation estimate initializes a decreasing horizon ending at the absolute 33 s terminal epoch. CasADi/IPOPT solves a 7-state, 3-force multiple-shooting problem on the common 0.1 s grid.

The objective maximizes final mass with a small squared force-change regularizer. Dynamics include drag, pressure, inverse-square gravity and fuel depletion. Constraints enforce the target position/velocity, altitude corridor, monotonic descent, protected mass reserve, actual force norm, thrust cone and consecutive planned force-direction slew. The positive minimum force norm remains a nonlinear constraint.

Every returned solution is replayed with the independent 0.01 s model and tight candidate tolerances before execution. Saved reference controls are only an initial guess; a reference file is never accepted in place of a new optimization solve. Subsequent solves use the previous accepted plan as their initial guess.

Guidance tracks the accepted plan every 0.1 s using estimated position/velocity and explicit force projection. Replanning occurs every 2 s while at least 4 s remain. The final accepted plan is tracked through the remaining terminal interval. The shared native pointing limiter and attitude controller remain active.

## Settings and failures

Defaults reserve 5% of the common thrust span, use a 25° planning cone and 1.8 deg/s planned direction slew. Position gains are (0.1, 0.1, 1.0) s⁻² and velocity gains are (0.6, 0.6, 4.0) s⁻¹. These are algorithm/controller design settings adopted for initial tracking authority, not new hardware limits. Shared boundary conditions and the 33 s epoch are unchanged.

A failed replan retains the last accepted trajectory with status fallback. If no plan has been accepted, a bounded upward emergency command is returned with status solver_failed. Both statuses fail the common guidance-status check. Solver status, iterations, predicted fuel, residuals, planning time and solve count are logged.

The synchronous NLP solves can exceed the 0.1 s guidance period. The existing evaluator reports deadline misses; this implementation does not establish real-time execution or global fuel optimality.

Formulation/dynamics use the [shared problem and sources](PROBLEM.md). Software API: [CasADi documentation, optimal control and Opti](https://web.casadi.org/docs/). Tracking reserves, replanning policy and regularization are project design choices.

## Deterministic baseline

The [native snapshot](../../artifacts/project3/optimization_summary.json) uses identity navigation and seed 0. All 15 optimization solves were accepted; the 33 s terminal position/speed errors were approximately 0.0965 m / 0.0128 m/s. This is fixed-epoch targeting, with physical contact reported separately.

The run recorded 15 deadline misses against the 0.1 s guidance period. The simulator waits for each synchronous solve, so these results exclude physical motion during computational delay. Delay-aware or asynchronous execution requires further work.
