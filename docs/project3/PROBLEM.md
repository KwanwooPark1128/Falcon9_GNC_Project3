# Common landing problem

**A flight-informed comparison of terminal landing guidance using public CRS-11 data and Falcon 9 specifications.**

The fixed comparison uses one initial state, target, 33 s powered interval, physical model and control/navigation pipeline. Simulator truth is used for scoring. The guidance input is the navigation estimate, with an explicitly ideal auxiliary mass estimate. Optimization also provides a separate event-terminated time-optimization policy, defined below.

## Boundary conditions

| Quantity | Common value | Origin |
|---|---|---|
| Landing site | Stationary flat ground; target origin | Project simplification |
| Position r₀ = (E,N,U) | (1163, 0, 4739) m | Calculated from provider-processed CRS-11 channels [1] |
| Velocity v₀ | (−137.078, 0, −288.846) m/s | Provider-reconstructed components [1] |
| Target r(33), v(33) | (0,0,0) m; (0,0,0) m/s | Project target, not a measured final sample |
| Fixed duration | 33 s | 462 − 429 s from [1] annotations; fixing the interval is our choice |
| Initial total mass | 36,079 kg | Research parameter [3], adopted here |
| Structural dry mass | 25,600 kg | Research model [4], adopted here |
| Protected RCS reserve / minimum total mass | 200 / 25,800 kg | Team 4 reserve retained; RCS allocation disabled in this baseline |
| Native initial attitude | roll 0°, pitch 64.61232969616037°, yaw 90° | Project design: nose against v₀ |
| Initial body rates | (0,0,0) rad/s | Project design |

E is the chosen horizontal ground-track axis, not a recovered geographic heading. Zero cross-track, flat-ground datum, masses and attitude are modelling choices rather than measured CRS-11 inputs.

### Reproducing the start and 33 s interval

[1] events.json gives landing_start = 429 s and landing_end = 462 s.
At 429 s, analysed.json gives altitude 4.739 km, horizontal velocity −137.078 m/s, vertical velocity −288.846 m/s and downrange −5.371 km.
Downrange at 462 s is −6.534 km; therefore E₀ = [−5.371 − (−6.534)] × 1000 = 1163 m.

The nearest raw webcast-derived sample is 428.995 s, 4.7 km and 319.722 m/s. The vector components above are processed/reconstructed channels. The annotated end still has −6.053 m/s reconstructed vertical velocity. The annotations do not supply exact ignition/contact telemetry or a published fuel-optimal time.

[source_case.py](../../project3/source_case.py) reproduces the extraction. The pinned source commit, data files and hashes are in [benchmark.json](../../project3/config/benchmark.json).
[7] reports landing ignition at approximately 1.5–5 km and 200–350 m/s across missions; this is a plausibility check only.

## Vehicle, constraints and clocks

| Quantity | Common value | Origin |
|---|---|---|
| Engines | One continuous burn followed by latched terminal cutoff | Shared terminal guard; planned target remains 33 s |
| Sea-level effective thrust | 481.742–845.162 kN | SpaceX 2025 M1D 108,300–190,000 lbf [2] |
| Conservative effective-force envelope | 511.903–845.162 kN | Intersection of physical bounds over 0–4739 m |
| Requested-force floor | Physical envelope floor + 47 N | Derived control-hold pressure margin; see below |
| Vacuum Iₛₚ | 311 s | Engine Iₛₚ from [4]; vacuum interpretation is a project convention |
| Reference / nozzle exit area | 10.52 / 0.6648 m² | Adopted research values [3] |
| Cᴅ | 0.5 | Adopted constant-drag approximation [5] |
| Maximum actual thrust tilt from Up | 30° | Project adaptation of [5]; distinct from TVC deflection |
| Altitude / vertical speed | 0 ≤ U ≤ 4739 m; vᵤ ≤ 0 | Comparison corridor and monotonic descent |
| Wind | Zero nominally | Project assumption |
| Guidance / control / navigation / plant steps | 0.1 / 0.02 / 0.01 / 0.001 s | Project integration settings |
| Force command | Zero-order hold between guidance ticks | Project integration setting |
| Native pointing-reference slew | 2 deg/s, continuous minimum rotations | Common controller design; not a Falcon 9 specification |
| Position / speed score at actual contact t꜀ | ‖r(t꜀)‖ ≤ 2 m; ‖v(t꜀)‖ ≤ 2 m/s | Thresholds from [4]; norm/contact convention is ours |
| Contact epoch tolerance around 33 s | ±0.25 s | Derived project correlated sensor-state budget; [derivation and sources](CONTACT_TIMING.md) |

The model combines current public engine capability with adopted research parameters and reconstructed flight geometry. These sources do not establish the historical CRS-11 engine envelope or reproduce a single published vehicle model.

## Shared physics and force convention

The planning/check model uses variable-mass 3-DOF dynamics:

- ṙ = v
- v̇ = (F + D)/m + g
- D = −½ρCᴅS‖v‖v
- ṁ = −(‖F‖ + pAₑ)/(Iₛₚ,ᵥₐ꜀g₀) during powered flight
- g = (0,0,−μ/(R + U)²)

F is effective engine force at ambient pressure. It excludes gravity and drag. Pressure p and density ρ use the US Standard Atmosphere 1976 [6]. Gravity uses μ = 3.986004418 × 10¹⁴ m³/s² [8] and the Team 4 spherical radius R = 6,371,000 m. Standard g₀ = 9.80665 m/s² is used for Iₛₚ conversion, not as the variable gravitational acceleration.

Physical lower and upper thrust limits increase with altitude:
Fₘᵢₙ(h) = Fₘᵢₙ,SL + [p₀ − p(h)]Aₑ, and similarly for Fₘₐₓ.
The common constant envelope is their conservative intersection over the declared corridor. Pressure enters the vacuum-force/mass-flow conversion once.

Allocation holds throttle for 0.02 s. Ambient pressure rises during descent, slightly reducing net thrust before the next control update. The requested-force floor includes
ΔF = ceil(ρ₀g₀|vᵤ,₀|Δt꜀Aₑ) = 47 N.
This bound assumes the matched, monotonic descent remains no faster than the initial descent. The baseline force cone, positive minimum force and decreasing mass produce positive vertical deceleration; mismatch/dispersion cases must recheck this bound and actual force logs. This margin is a control design calculation, not a change to the sourced engine minimum.

The native baseline selects the same point-mass drag and gravity. It retains Team 4 attitude dynamics, mass properties, PD attitude control and allocation. Lift, aerodynamic moments, fins, wind, slosh and RCS allocation are disabled in this matched baseline; actuators are ideal. Detailed aero/actuator experiments must be declared as model-mismatch cases.

## Feasibility fixture and scoring

The saved reference is a numerical integration fixture. A continuous collocation solution seeds a multiple-shooting refinement using the actual 0.1 s held commands. Independent RK4 replay at 0.01 and 0.005 s checks the final force history. A polynomial seed neither selects 33 s nor supplies the accepted trajectory.

The fixture reserves 5% of the common force span and uses a 25° planning cone, leaving tracking authority for the native reference follower. Its tracking gains/reserves are declared in configuration. Neither submitted guidance law inherits these fixture-only restrictions. This trajectory is not claimed globally fuel optimal.

Offline/candidate numerical acceptance uses 0.05 m position, 0.02 m/s speed, 1 N force and 0.01 m ground tolerances. A 0.02 m/s numerical allowance is used for monotonic descent. Native performance scoring uses the separate 2 m / 2 m/s thresholds and fixed-epoch test. Signed residuals are retained; ground misses are not clamped.

Overall success in the fixed comparison requires actual safe contact within 33 ± 0.25 s. The optimizer's planned target remains exactly 33 s; reaching a target tolerance above ground does not prove physical touchdown. Contact outside the common window fails. The inherited Team 4 contact thresholds (sink ≤ 2 m/s, horizontal speed ≤ 1 m/s, tilt ≤ 5°, angular rate ≤ 0.1 rad/s) are unchanged project assumptions in src/sim/contact.py, not certified Falcon 9 limits.

## Optional optimized-time policy

The initial state, ground target, sensors, positive powered-thrust floor, physical envelope and contact limits above are unchanged. Only the powered-phase duration and its termination policy differ. The original benchmark.json and its 33 s interval remain the default comparison case.

Before flight, the optimizer searches duration along with the nonlinear powered trajectory, then independently validates neighboring 0.1 s grid durations. The selected duration is a locally computed result for this model, not a published Falcon 9 burn time or a global-optimality certificate. Source annotations still define the separate 33 s reference.

The powered-phase target is zero velocity at height H = ¼vₗᵢₘ²/(2g) ≈ 0.050915 m, using the inherited vₗᵢₘ = 2 m/s contact limit and shared surface gravity. The factor ¼ is an explicit controller design reserve. It does not change the ground-contact target. Terminal shooting adjusts braking and checks a conservative coast-energy estimate using navigation uncertainty before scheduling cutoff. After cutoff, F = 0 and main-engine mass flow is zero; the positive thrust floor applies whenever the engine is on.

Optimized-mode success requires actual soft contact, the same position/speed/pose/path/mass limits, an executed cutoff and each full guidance call within 0.1 s. Contact is observed for at most 1 s after cutoff; this is a simulation observation choice. The fixed 33 ± 0.25 s comparison is retained as a separate result and cannot be satisfied by substituting the cutoff time. See [OPTIMIZATION.md](OPTIMIZATION.md) for the algorithm and commands.

See [offline evidence](../../artifacts/project3/reference_summary.json), [native fixture snapshot](../../artifacts/project3/native_reference_summary.json), [interface](INTERFACES.md) and [sources](SOURCES.md).
