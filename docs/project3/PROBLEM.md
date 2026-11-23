# Common landing problem

**A flight-informed comparison of terminal landing guidance using public CRS-11 data and Falcon 9 specifications.**

Both laws use the same initial state, target, powered interval and constraints. After integration they receive the same Team 4 navigation estimates; simulator truth is reserved for evaluation.

## Boundary conditions

| Quantity | Common value | Origin |
|---|---|---|
| Landing site | Stationary flat ground; target origin | Project simplification |
| Position r₀ = (E,N,U) | (1163, 0, 4739) m | Calculated from provider-processed CRS-11 channels [1] |
| Velocity v₀ | (−137.078, 0, −288.846) m/s | Provider-reconstructed components [1] |
| Target r(33), v(33) | (0,0,0) m; (0,0,0) m/s | Project target, not a measured final sample |
| Fixed duration | 33 s | 462 − 429 s from [1] annotations; fixing the interval is our choice |
| Initial mass m₀ | 36,079 kg | Research parameter [3], adopted here; not measured CRS-11 mass |
| Dry-mass bound | 25,600 kg | Research model [4], adopted here |
| Initial attitude, native integration | roll 0°, pitch ≈64.612°, yaw 90°; body rates (0,0,0) rad/s | Project design: nose against v₀; not measured flight attitude |

E is the chosen horizontal ground-track axis, not a recovered geographic heading. Zero cross-track and the flat-ground height datum are modelling choices.

### How 33 s and r₀, v₀ are obtained

[1] `events.json`: landing_start = 429 s, landing_end = 462 s.
`analysed.json` at 429 s: altitude = 4.739 km, horizontal velocity = −137.078 m/s, vertical velocity = −288.846 m/s, downrange = −5.371 km.
Downrange at 462 s = −6.534 km, so E₀ = [−5.371 − (−6.534)] × 1000 = 1163 m.

The nearest raw webcast-derived sample is 428.995 s, 4.7 km and 319.722 m/s. The vector inputs above are processed/reconstructed data. The annotated end still has −6.053 m/s reconstructed vertical velocity. **Neither annotation supplies exact ignition/contact telemetry. No published fuel-optimal time is claimed.**

The extraction is reproducible with [source_case.py](../../project3/source_case.py). Source files and their hashes are pinned in [benchmark.json](../../project3/config/benchmark.json).
[KARI's Falcon 9 flight analysis](SOURCES.md#references) reports landing ignition over approximately 1.5–5 km and 200–350 m/s; this case lies in that reported range.

## Vehicle and constraints

| Quantity | Value | Origin |
|---|---|---|
| Engines during interval | One; powered throughout 0 ≤ t < 33 s | Comparison assumption; no preterminal engine-off extension |
| Sea-level effective thrust | 481.742–845.162 kN | SpaceX 2025 M1D 108,300–190,000 lbf [2] |
| Common conservative force envelope | 511.903–845.162 kN | Calculated intersection of physical bounds over 0–4739 m |
| Vacuum specific impulse | 311 s | Engine Isp from [4]; vacuum interpretation is our modelling convention |
| Reference / nozzle exit areas | 10.52 / 0.6648 m² | Adopted research values [3] |
| Drag coefficient | 0.5 | Adopted constant-Cᴅ approximation [5] |
| Maximum thrust tilt from Up | 30° | Project force cone inspired by 60° minimum pitch [5]; not a gimbal limit |
| Altitude / vertical velocity | 0 ≤ U ≤ 4739 m; vᵤ ≤ 0 | Comparison corridor / project constraint |
| Wind / cross-track | Zero nominally | Project assumption; introduce declared mismatch later |
| Position / speed scoring | ‖r(33)‖ ≤ 2 m; ‖v(33)‖ ≤ 2 m/s | Research thresholds [4]; norm convention is ours |
| Guidance / control / navigation ticks | 0.1 / 0.02 / 0.01 s | Project integration settings |
| Reference integration step | 0.01 s; checked again at 0.005 s | Numerical verification settings |

The vehicle is an explicitly assembled research model. Current public engine capability is not evidence of the historical CRS-11 throttle envelope; adopted masses and aerodynamic parameters are not recovered flight telemetry.

## Dynamics and force convention

The offline check uses position, velocity and changing mass in 3-DOF:

- ṙ = v
- v̇ = F/m + D/m + g
- D = −½ρCᴅS‖v‖v
- ṁ = −(‖F‖ + pAₑ)/(Iₛₚ,ᵥₐ꜀g₀)

F is the effective engine thrust at ambient pressure; D is drag, p is pressure, Aₑ is nozzle exit area, ρ is density, and g points down. Atmosphere uses the US Standard Atmosphere 1976 troposphere [6]; gravity varies with height. These equations describe the powered interval only.

Pressure correction uses Fₘᵢₙ(h) = Fₘᵢₙ,SL + [p₀ − p(h)]Aₑ, with the same correction for the upper bound. The approximately 482 kN sea-level minimum is therefore not applied unchanged at altitude. Both laws use the conservative common envelope of 511.903–845.162 kN. Ambient pressure enters the mass-flow conversion once.

## Saved feasibility evidence

A fixed-time Hermite–Simpson/SLSQP solve provides an offline force history. Independent RK4 replay at 0.01 s and 0.005 s checks that history against dynamics and path/terminal limits. A polynomial is only a solver seed; it neither chooses 33 s nor supplies the accepted trajectory.

Reference acceptance settings are position 0.05 m, speed 0.02 m/s, force 1 N and ground residual 0.01 m. These are numerical tolerances, separate from the 2 m / 2 m/s performance scoring. Signed raw residuals remain in the saved output; altitude is never clamped to hide a miss.

See the [figure](../../artifacts/project3/reference_check.png), [summary](../../artifacts/project3/reference_summary.json) and [force history](../../artifacts/project3/reference_controls.json). This verifies feasibility in the stated point-mass model, not global optimality, exact flight reconstruction or completed native GNC performance.
