# Guidance interface

Both developers implement [Guidance](../../project3/contracts.py):

```python
guidance.initialize(problem)
command = guidance.update(estimate)
```

| Quantity | Convention |
|---|---|
| Estimate | Navigation epoch, ENU position/velocity and an explicitly ideal auxiliary mass channel |
| LandingProblem | Nominal initial state, target, absolute terminal epoch, common engine/model constraints and shared pointing/control parameters |
| Command | Effective engine force in ENU, N; status and scalar/string diagnostics |
| Reference axes | Right-handed ENU; target origin; Up positive. Ground track is mapped to model East, not a measured heading. |
| Episode clock | t = 0 maps to source annotation T+429 s; terminal epoch is always t = 33 s |
| Time to go | τ = 33 − t, never reset by replanning |
| Guidance / control / navigation / plant | 0.1 / 0.02 / 0.01 / 0.001 s |
| Force hold | Zero-order hold between guidance ticks |
| Terminal handling | No solve at or after t = 33; terminal command explicitly disables native engines |

Force excludes gravity and drag. Convert a thrust acceleration command using F = m̂aₜ. Do not compensate for gravity twice. [engine.py](../../project3/engine.py) converts net/vacuum force and prepares legacy LCvx arguments without a second pressure debit.

The physical comparison envelope is 511.903–845.162 kN. Use `problem.command_thrust_min_n` for the slightly higher requested-force floor: it reserves one control interval of hydrostatic pressure growth during matched monotonic descent. The margin is derived from sea-level density, g₀, initial descent speed, control period and nozzle area, rounded upward to whole N. It is about 47 N, not a new engine specification.

[team4_adapter.py](../../project3/team4_adapter.py) maps NED ↔ ENU as (N,E,D) ↔ (E,N,−D), caches duplicate/fast calls, and solves only on the 0.1 s guidance clock. Pass navigation output, never PlantState.

Both native methods use continuous minimum-rotation attitude references and the same configured 2 deg/s reference slew limit. This is a controller design setting; it is distinct from the 30° thrust cone and native TVC hardware deflection/rate limits. Native quaternions remain scalar-first body-to-NED.

## Logging and evaluation

Each real guidance update records t, r̂, v̂, m̂, requested force, status, diagnostics and elapsed computation time. Native output separately records actual force and trajectory, navigation/sensors, resolved configuration and seed. Duplicate/fast control calls do not create fictitious solves.

Return a visible non-ok status when optimization fails and a declared fallback is used. The common evaluator retains failure status even if fallback happens to reach the target. A full adapter call exceeding the 0.1 s guidance period also fails the common score. Optimization preflight preparation occurs before the episode clock starts and is reported separately.

Common scores use truth at the fixed terminal epoch, 2 m position norm and 2 m/s speed error, path/engine/mass constraints, and a designed 0.01 s epoch tolerance. Early contact does not pass just because the native landing class is soft. Native contact class and legacy success remain separate outputs.

The mass floor is structural dry mass plus protected RCS gas: 25,600 + 200 = 25,800 kg in the matched baseline. RCS allocation is disabled there. A future RCS-consuming experiment must model the remaining gas explicitly.
