# Guidance interface / 유도 입력·출력

Both developers implement the same methods in [contracts.py](../../project3/contracts.py):

```python
guidance.initialize(problem)       # once per episode
command = guidance.update(estimate)
```

| Object / 항목 | Meaning / 의미 |
|---|---|
| Estimate | time_s, position_enu_m, velocity_enu_mps, mass_kg; navigation output plus declared auxiliary mass estimate |
| LandingProblem | Initial nominal state, target state, absolute terminal epoch, force limits, model parameters, tilt constraint and source IDs |
| GuidanceCommand | thrust_enu_n in N; status and diagnostics |
| Time | Episode start t = 0 corresponds to source annotation 429 s; terminal epoch t = 33 s |
| Time to go | τ = 33 − t; signed, never reset at each update |
| Coordinates | Right-handed ENU; pad at origin; Up positive; ground track embedded along model East |
| Units | m, s, kg, N, m/s, m/s²; angles in rad unless field name explicitly says deg |
| Hold | Guidance update each 0.1 s; online actuator command held until the next update |
| Mass | Synthetic ESKF uses an ideal auxiliary mass channel; mass is not an ESKF state |

F is engine force, excluding gravity and drag. If a law calculates thrust acceleration aₜ, output F = m̂aₜ.
If it calculates total desired motion acceleration, subtract model gravity/drag as appropriate before converting to force.
중력 보상을 두 번 넣지 않습니다.

[team4_adapter.py](../../project3/team4_adapter.py) converts Team 4 navigation NED to ENU and returns force in NED:
(N,E,D) → (E,N,−D). Swapping the horizontal axes preserves handedness.
The native attitude convention remains scalar-first body-to-NED quaternion; vector conversion is not quaternion conversion.

Pass `x_hat` from navigation, never the plant truth record. Navigation and simulator timestamps must agree.
At τ ≤ 0, stop and report terminal status; do not extend the fixed epoch or divide by zero.
Both laws use 511.903–845.162 kN and the 30° thrust cone; log requested and applied commands separately when limits act.

## Required log / 공통 기록

At every update: t, r̂, v̂, m̂, τ, requested/applied force, constraint/saturation status and computation time.
Also log ZEM/ZEV for the analytical law and solver status/residuals for optimization.
Truth position/velocity/mass belong to a separate evaluator channel.

Save configuration hash, method version, source IDs, seed and failure status. The offline reference uses **linear force interpolation** for its numerical feasibility proof; that does not silently change the online zero-order hold.
