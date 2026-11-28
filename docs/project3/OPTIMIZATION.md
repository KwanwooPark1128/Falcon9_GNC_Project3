# Optimization guidance

Development status: upright contact is checked, but the strict common landing benchmark is not yet passed. See the reproducible [synthetic-navigation runs](../../artifacts/project3/realtime_summary.json). A native soft-contact label alone is not overall Project 3 success.

## Run

```console
python -m pip install -e ".[dev,optimization]"
python -m project3.native --method optimization --navigation synthetic_eskf --seed 0 --output results/optimization --replay
python -m project3.benchmark --navigation synthetic_eskf --repeats 5 --first-seed 0 --output results/landing_benchmark.json
```

The initial conditions, 33 s target, sourced positive engine minimum, 30° actual-force cone, 2 deg/s pointing-reference limit and sensor parameters are unchanged. The 0.01 s terminal-time tolerance remains mandatory.

## Execution

| Phase | File | Work |
|---|---|---|
| Before the episode clock | optimal_control.py | Solve a variable-mass nonlinear trajectory with hard terminal position/velocity targets |
| Every 2 s, with at least 6 s remaining | realtime.py | Correct the accepted trajectory from the current navigation estimate |
| Every 0.1 s | optimization.py | Track the reference with bounded force and scheduled feedback |
| Guidance/control boundary | team4_adapter.py | Limit pointing rotation, keep the limited force aligned with that reference, and record requested/limited forces separately |
| Each correction | planning.py | Replay the candidate with the independent 0.01 s C++ model |
| After the episode | evaluation.py | Check targeting, actual contact, contact pose/speeds and computation deadlines |

A failed preflight aborts startup. A failed online correction retains the last accepted plan with explicit fallback status; it does not become a successful optimization result.

## Planning and upright approach

The preflight objective maximizes final mass with a small force-change penalty. Position and velocity are hard terminal equalities. The last 4 s of planned horizontal force are zero, so planned lateral braking finishes before final descent. This is an algorithm design setting, not a Falcon 9 flight specification. The 6-DOF native plant still determines the actual attitude and contact event.

The preflight model has seven translational/mass states and three inertial force components. It does not optimize quaternion or angular-rate states. Terminal vertical force is therefore a pointing reference, not proof that the actual body arrives upright.

Horizontal feedback starts with position gains 0.02 s⁻² and velocity gains 0.2 s⁻¹. From 25 to 29 s it ramps to 0.1 s⁻² and 0.6 s⁻¹. Vertical gains remain 1 s⁻² and 4 s⁻¹. These controller choices reduce early steering oscillation while strengthening terminal position correction.

The adapter preserves requested force, pointing-limited force and actual plant force as distinct quantities. Limiting the attitude reference while leaving a conflicting force direction at the allocator would introduce an extra gimbal-pointing torque.

## Online correction

The reduced correction uses 54 variables: three force corrections at 18 piecewise-linear knots. CasADi propagates the nonlinear trajectory and its state sensitivities. Clarabel solves a conic quadratic subproblem with linearized terminal/path conditions and second-order-cone bounds on changes of the linearized force direction. The original nonlinear direction slew is checked again before accepting a candidate.

The planner permits at most three sequential corrections and checks elapsed time before another iteration. Each solver call has a 35 ms limit within the 100 ms guidance period. BLAS and Clarabel use one thread during correction; thread limits are restored afterward. These are measured desktop timings, not a hard real-time scheduling guarantee.

The preflight force envelope reserves 5% of the common force span. Online correction normally retains 90% of that reserve. If that subproblem is infeasible, it may consume the software force reserve while preserving the physical/common force floor and maximum. Both planning cones remain 25°. The normalized correction trust radius is 0.03. All settings are in config/optimization.json.

The latest accepted trajectory continues after the last nominal replan at 26 s. Candidate validation checks the original variable-mass dynamics, force limits, descent, ground/corridor, mass, terminal residuals and nonlinear planned slew. A rejected candidate never replaces the accepted plan.

## Contact scoring

Overall passed requires fixed-time targeting and actual contact. The inherited Team 4 soft-contact limits are sink ≤ 2 m/s, horizontal speed ≤ 1 m/s, tilt ≤ 5° and angular rate ≤ 0.1 rad/s. These unchanged simulator assumptions live in src/sim/contact.py; they are not certified SpaceX limits. Common position and total-speed bounds are also required.

The score retains targeting_passed and contact_quality_passed separately. Neither alone overrides timing, path, solver-status or deadline failures. Missing contact, missing/nonfinite pose data, a tilted arrival or a timeout cannot pass overall scoring.

Contact is the native ground crossing of the model reference point. Landing-leg compression, rebound and post-contact tipping are not simulated. Guidance receives navigation estimates; truth is used only for validation and scoring.

## Sources and code

Physics/boundary provenance: [PROBLEM.md](PROBLEM.md), [SOURCES.md](SOURCES.md).

- optimal_control.py: nonlinear preflight and accepted-plan representation.
- realtime.py: reduced conic corrections and nonlinear acceptance.
- optimization.py: scheduling, tracking and failure status.
- symbolic_model.py / model.py: differentiable and independent translational models.
- src/native/point_mass.cpp: independent C++ validation rollout.
- evaluation.py / src/sim/contact.py: overall success and inherited contact limits.
- benchmark.py: consecutive-seed validation and full-adapter timing.
