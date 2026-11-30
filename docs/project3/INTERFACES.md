# Guidance interface

Both developers implement [Guidance](../../project3/contracts.py):

```python
guidance.initialize(problem)
command = guidance.update(estimate)
```

| Quantity | Convention |
|---|---|
| Estimate | Navigation epoch, ENU position/velocity, an ideal auxiliary mass channel and optional posterior position/velocity standard deviations |
| LandingProblem | Nominal initial state, target, absolute terminal epoch, common engine/model constraints and shared pointing/control parameters |
| Command | Effective engine force in ENU, N; status, scalar/string diagnostics and optional absolute cutoff_time_s |
| Reference axes | Right-handed ENU; target origin; Up positive. Ground track is mapped to model East, not a measured heading. |
| Episode clock | t = 0 maps to source annotation T+429 s; fixed-mode terminal epoch is t = 33 s |
| Time to go | τ = tₑ − t using the accepted absolute endpoint tₑ; fixed mode uses tₑ = 33 s |
| Guidance / control / navigation / plant | 0.1 / 0.02 / 0.01 / 0.001 s |
| Force hold | Zero-order hold between guidance ticks |
| Terminal handling | Fixed: disable engines at 33 s. Optimized: latch the scheduled cutoff on a control tick and coast to actual contact |

Force excludes gravity and drag. Convert a thrust acceleration command using F = m̂aₜ. Do not compensate for gravity twice. [engine.py](../../project3/engine.py) converts net/vacuum force and prepares legacy LCvx arguments without a second pressure debit.

The physical comparison envelope is 511.903–845.162 kN. Use `problem.command_thrust_min_n` for the slightly higher requested-force floor: it reserves one control interval of hydrostatic pressure growth during matched monotonic descent. The margin is derived from sea-level density, g₀, initial descent speed, control period and nozzle area, rounded upward to whole N. It is about 47 N, not a new engine specification.

[team4_adapter.py](../../project3/team4_adapter.py) maps NED ↔ ENU as (N,E,D) ↔ (E,N,−D), caches duplicate/fast calls, and solves only on the 0.1 s guidance clock. Pass navigation output, never PlantState.

Both native methods use continuous minimum-rotation attitude references and the same configured 2 deg/s reference slew limit. This is a controller design setting; it is distinct from the 30° thrust cone and native TVC hardware deflection/rate limits. Native quaternions remain scalar-first body-to-NED.

## Optional optimized-time mode

Optimization can select a powered-phase duration before flight and adjust its absolute epoch during online correction. It never restarts a new 33 s horizon. The original ground target and 33 s reference remain unchanged. The planner uses a small positive-height handoff to an engine-off coast; the terminal shooting controller schedules cutoff from the navigation estimate and its uncertainty. A scheduled cutoff is irreversible, including fast control ticks between guidance updates. The current ZEM/ZEV entry point does not implement this policy.

## Logging and evaluation

Each real guidance update records t, r̂, v̂, m̂, requested force, status, diagnostics and elapsed computation time. Native output separately records actual force and trajectory, navigation/sensors, resolved configuration and seed. Duplicate/fast control calls do not create fictitious solves.

Return a visible non-ok status when optimization fails and a declared fallback is used. The common evaluator retains failure status even if fallback happens to reach the target. A full adapter call exceeding the 0.1 s guidance period also fails the common score. Optimization preflight preparation occurs before the episode clock starts and is reported separately.

Common scores use truth at actual contact, 2 m position norm and 2 m/s speed error, path/engine/mass constraints and the inherited soft-contact pose/component-speed limits. Fixed mode additionally applies the designed 0.25 s contact-time tolerance ([budget](CONTACT_TIMING.md)). In optimized mode, fixed_epoch_comparison still compares against 33 s, while overall success requires an executed cutoff and physical contact within the observation interval. terminal_time_error_s always measures contact time minus the fixed reference; coast_duration_s measures contact time minus commanded cutoff. Native contact class and legacy success remain separate outputs.

The mass floor is structural dry mass plus protected RCS gas: 25,600 + 200 = 25,800 kg in the matched baseline. RCS allocation is disabled there. A future RCS-consuming experiment must model the remaining gas explicitly.
