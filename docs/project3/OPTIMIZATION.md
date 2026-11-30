# Optimization guidance

The default fixed case preserves the original initial state and 33 s reference. The optional optimized policy selects a powered-phase duration, schedules an irreversible engine cutoff, and ends at actual ground contact. Both use the same C++ plant, attitude controller, allocation, sensors and physical landing limits.

## Run

```console
python -m pip install -e ".[dev,optimization]"
python -m project3.native --method optimization --time-policy optimized --navigation synthetic_eskf --seed 0 --output results/optimized --replay
python -m project3.benchmark --time-policy optimized --navigation synthetic_eskf --repeats 5 --first-seed 0 --output results/optimized_benchmark.json
```

Use `--time-policy fixed` with the original configuration for the 33 ± 0.25 s comparison derived in [CONTACT_TIMING.md](CONTACT_TIMING.md). A successful optimized landing does not imply that the fixed comparison passed. The runner and benchmark return a nonzero exit status when any required check fails.

## Code flow

| Stage | File | Work |
|---|---|---|
| Before the episode | time_selection.py | Optimize duration and independently check neighboring guidance-grid candidates |
| Before the episode | optimal_control.py | Solve the nonlinear powered trajectory from the common initial state |
| Every 2 s, with at least 6 s remaining | realtime.py | Correct the accepted plan from navigation estimates; optionally adjust its absolute endpoint |
| Every 0.1 s | optimization.py | Schedule correction, track the accepted trajectory and select terminal shooting |
| Optimized-time final braking | terminal.py | Shoot thrust magnitude to the powered handoff and schedule a safe coast cutoff |
| Control boundary | team4_adapter.py | Hold guidance force, limit pointing slew and execute the latched cutoff |
| Candidate acceptance | planning.py, native_validation.py | Independently replay nonlinear physics at 0.01 s and check feasibility |
| Actual contact | evaluation.py | Check physical landing, path constraints, status, timing and the separate 33 s reference |

Preflight duration search, initial planning and solver preparation occur before the episode clock and are reported separately. Runtime timing covers each complete guidance-adapter call, including online correction, tracking, terminal shooting and logging.

## Powered trajectory

The seven states are position r, velocity v and mass m. Three effective ENU force components are represented by thrust magnitude and two pointing angles. Quaternion and angular-rate states are not optimized; actual attitude dynamics still run in the native simulator.

The objective minimizes −m(N)/m₀ plus a small penalty on changes of normalized thrust. Initial state, terminal position and terminal velocity are hard equalities. Constraints enforce the original nonlinear drag/pressure/gravity/mass-flow dynamics, positive powered-thrust limits, force cone, pointing slew, altitude corridor, descent and fuel reserve. The initial plan has zero horizontal force during its final 4 s. Both policies bound pointing-angle acceleration to 0.5°/s² and start the pointing reference at rest. These steering settings are controller design choices, not measured Falcon 9 limits.

Saved reference controls only initialize the nonlinear solver. A newly solved, independently checked trajectory is required before flight.

## Time selection

The free-duration nonlinear solve uses a normalized time grid. Necessary search bounds follow from decreasing downward speed, positive minimum vertical deceleration and available fuel. If h is starting height and s is starting downward speed, the lower duration bound is h/s. The upper bound is the smaller of √(2h/aₘᵢₙ) and available fuel divided by minimum mass flow. These bounds apply to this monotonic, positive-deceleration case.

The continuous result seeds fixed-duration solves on neighboring 0.1 s grid points. The lowest-fuel independently feasible candidate is selected. This is local numerical optimization, not a global-optimality certificate or a published Falcon 9 burn duration.

The powered handoff targets zero velocity at H = ¼vₗᵢₘ²/(2g), approximately 0.050915 m for the unchanged 2 m/s contact-speed limit. The factor ¼ is a declared design reserve. Actual contact is still evaluated at ground height zero. Online correction can move the absolute powered endpoint by 0.2 s when necessary; time to go is recomputed after accepting that change.

## Online correction and tracking

CasADi propagates the trajectory and sensitivities. Clarabel solves a reduced conic SQP with 12 force-correction knots, or 36 force variables. Optimized mode adds six penalized terminal residual variables to keep intermediate linearized steps feasible. Acceptance still checks the original nonlinear terminal residuals, path/engine/mass limits and pointing slew. A failed trial never replaces the accepted plan.

Up to three SQP iterations share a 75 ms planning budget. Individual QP limits are 40 ms for fixed time and 15 ms for optimized time, capped again by the remaining total budget. Thread limits are restored after correction. These budgets and measured desktop execution are not a hard real-time scheduling guarantee.

Both policies penalize rapid changes in pointing rate during correction. Fixed-time corrections reserve the final 2 s for vertical force; optimized-time corrections reserve 4 s. The shorter fixed-time hold leaves lateral correction authority before the immutable endpoint. The initial fixed-time trajectory still reserves 4 s, and terminal equalities and nonlinear acceptance remain unchanged.

Trajectory tracking adds bounded position/velocity feedback. Vertical feedback is attenuated using the ESKF posterior uncertainty, without changing sensor noise or filter state estimates. The shared limiter meets the thrust floor by adding vertical authority before maximum-magnitude limiting; it avoids scaling small lateral errors into large tilt commands. All gains, reserves and algorithm settings are in config/optimization.json.

## Terminal braking and cutoff

In optimized-time mode, during the last 6 s, scalar thrust shooting predicts the height at which vertical speed reaches zero. It searches only within the unchanged positive engine envelope. Lateral feedback uses the positive planned vertical-force scale, separately from the braking magnitude. A negative vertical tracking request therefore cannot amplify a small lateral correction into a cone-limit tilt.

Fixed-time mode retains trajectory tracking and the 33 s endpoint. In the final second, the shared guard predicts vertical speed through the next hold using the nonlinear model. It first reduces throttle if a positive powered force can avoid ascent. Only unavoidable ascent at minimum thrust can trigger an upright, low-rate safe coast. Its coast-energy check uses two posterior standard deviations. Cutoff is latched; shutdown at 33 s remains mandatory if no earlier cutoff occurs. Settings are controller assumptions, not hardware specifications.

The fixed-time simulator observes actual contact for up to 1 s after 33 s. This observation does not retime the optimization or widen the budgeted ±0.25 s window: contacts outside it still fail. Zero thrust is allowed only after recorded shutdown, and actual engine-off behavior is checked.

Candidate cutoffs lie on the 0.02 s control grid. A conservative coast-energy estimate includes vertical and horizontal speed, height and two posterior standard deviations. Cutoff is allowed when the predicted squared contact speed is at most the unchanged contact limit squared. Near-zero speed does not require a confidently negative vertical velocity. The estimate is a controller heuristic, not a statistical safety certificate.

Once scheduled, cutoff cannot be postponed or restarted. If ascent starts without a safe cutoff window, thrust is stopped and failure remains explicit. An infeasible stopping rollout also produces visible failure and shutdown. Neither path is relabeled as successful guidance.

## Scoring and checks

Success requires actual ground contact, position error ≤ 2 m, total speed ≤ 2 m/s, sink ≤ 2 m/s, horizontal speed ≤ 1 m/s, tilt ≤ 5°, angular rate ≤ 0.1 rad/s, path/engine/mass constraints, successful guidance status and every full guidance call within 0.1 s. Limits and sensor settings are unchanged. Powered minimum thrust is enforced before the authorized cutoff; engine-off coast is permitted only afterward. Scoring requires evidence that thrust actually ended before contact, followed by contact within the 1 s observation interval.

The initial planned endpoint, latest planned endpoint, commanded cutoff and actual contact time are separate outputs. fixed_epoch_comparison always uses the original 33 s reference. terminal_time_error_s is contact time minus that reference; coast_duration_s is contact time minus cutoff.

```console
python -m pytest project3/tests tests/project3 tests/test_synthetic_eskf.py tests/sim/test_multirate.py tests/gnc/test_allocation.py -q
python -m project3 audit
python -m project3 verify
```

Regressions cover near-rest shutdown, cutoff latching, vertical/lateral decoupling, unsafe ascent, retimed phase transitions, early engine shutdown and separate reference-time scoring. The fixed native test checks contact and strict epoch scoring without converting an early landing into a 33 s pass. Five-seed performance is checked by the benchmark command above, including every physical constraint and full-call deadline.

Boundary and physics provenance: [PROBLEM.md](PROBLEM.md), [SOURCES.md](SOURCES.md). Cutoff reserves, numerical tolerances and control settings are explicit project choices. Contact is the native ground crossing of the model reference point; landing-leg compression, rebound and post-contact tipping are outside this simulator.
