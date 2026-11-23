# CRS-11 observations and comparison policy

This document describes the **legacy Team 4 flight comparison**, not the Project 3 shared 33 s guidance problem. See the [Project 3 definition](../project3/PROBLEM.md) for the latter.

The five `flight_reconstructed_*` cases independently initialize states and fit a limited set of inputs to CRS-11 observations. The `project2_*` physics experiments are separate and disable flight comparison by default.

## Data and sources

The [pinned Telemetry-Data version](https://github.com/shahar603/Telemetry-Data/tree/b245d3b81aa36b7941ec10f3f4b508999d106a6d/SpaceX%20CRS-11/JSON) is preserved locally with its [manifest](../../data/reference/crs11/manifest.json) and [license](../../data/reference/crs11/LICENSE).

| File | Content and use |
|---|---|
| stage1_raw.json | Webcast-derived time [s], altitude [km], and total speed [m/s]; 13,489 samples over T+0–464.630 s. Used for direct observation comparison. |
| analysed.json | 465 derived samples at 1 s spacing. Velocity components, acceleration, and flight-path angle are not independent measurements or state truth. |
| events.json | Events annotated to integer seconds. Used for phase selection; matching a prescribed event time is not independent validation. |
| stages.json | Start of each stage's displayed data, not necessarily physical stage-separation time. |

These are extracted broadcast numbers, not raw onboard sensor logs or a design nominal trajectory. Attitude, angular rate, measured horizontal position, mass, control commands, and exact contact state are unavailable. Disturbance, sensor, and broadcast effects cannot be separated. See [data provenance](crs11_data_provenance.md).

## Phase and time conventions

The [comparison policy](../../configs/analysis/public_flight_comparison.yaml) uses the following windows. The first four are half-open [start, end); landing includes the final sample. Shared-boundary samples belong to the later phase.

| Phase | T+ window [s] | Raw samples | Available altitude / speed duration after initialization exclusions [s] |
|---|---|---:|---:|
| Ascent | 0–145 | 4,248 | 135.635 / 143.643 |
| Entry burn | 372–384 | 318 | 5.939 / 5.939 |
| Aerodynamic descent | 384–429 | 1,327 | 38.939 / 38.939 |
| Terminal powered descent | 429–452.485 | 683 | 17.418 / 17.418 |
| Landing | 452.485–464.630 | 354 | 4.672 / 12.112 |

Errors use only the overlap with available simulation output. Observation preparation records availability and exclusion counts before scoring.

The legacy landing boundary is the first post-ignition sample with 0 < displayed altitude ≤ 300 m: T+452.485 s, 300 m, and 76.111 m/s. The preceding sample displays 400 m. This is a display-transition analysis boundary, not a precise 300 m crossing. T+464.630 s is the final dataset timestamp, not confirmed contact time.

Annotated events are throttle reduction 50–74 s, MECO 145 s, boostback 161–211 s, apogee 248 s, entry burn 372–384 s, and landing burn 429–462 s. Integer rounding of ±0.5 s is not a bound on total timing error. T+462 s is not treated as exact contact. Boostback/coast are outside these five comparison windows.

## Comparison contract

| Item | Rule |
|---|---|
| Units and time | Convert altitude from km to m; speed is already m/s. Simulation time equals reference time minus the phase start epoch. |
| Altitude and speed | Compare model radial height and the magnitude of Earth-relative velocity. The source height datum and speed frame are unverified assumptions. |
| Interpolation | Preserve observation times/values; interpolate simulation to those times. Do not extrapolate. |
| Errors | Use trapezoidal time weighting between consecutive eligible source rows for bias, RMSE, and maximum difference. Record coverage and exclusion reasons. |
| Initialization versus scoring | Exclude initialization samples from error scoring. A fit to observations used for input estimation is not independent predictive validation. |
| Offsets | Do not fit time/height offsets to minimize error or invent speed-frame/display-delay corrections. |

These rules apply to `policy: crs11_observations_v1`. Older comparison paths retain their older rules; do not mix the statistics. Status `comparison_only` means statistics were computed, not that flight accuracy passed.

### Missing and displayed values

- Exclude zero displayed height from altitude scoring, differentiation, and the displayed observation path. Evaluate speed separately; zero speed is not proof of contact. At T+457.223 s, height displays zero while speed is 32.5 m/s.
- Preserve source rows and repeated display values without smoothing or arbitrary outlier removal. Reject invalid array shapes, nonfinite values, nonincreasing time, and negative speed/height during preparation.
- Break a connection across observation/simulation gaps greater than **1.1 s** or nonconsecutive source rows. The maximum raw gap is 1.302 s over T+70.870–72.172 s.
- With no eligible duration, record `insufficient_coverage` or `not_comparable` and null metrics. Isolated samples have no time weight; incomparable data must not appear as zero error.

The approximately 0.033 s extraction spacing is not a sensor measurement period. The low-altitude 100 m display increment is not a sensor error bound or probability distribution. In analysed.json, vertical speed exceeds total speed at 52 timestamps and final downrange is −6.534 km. Its angle and q channels mean flight-path angle and dynamic pressure, not body pitch, quaternion, or measured position.

## Initialization and exclusions

Initial height/speed use a sample or linear interpolation between adjacent samples. Ascent assumes a stationary, upright vehicle on the pad. Entry burn, aerodynamic descent, and terminal powered descent estimate vertical velocity with a time-weighted quadratic fit to the preceding **4 s** of height. Horizontal speed is √(total speed² − vertical velocity²), directed along synthetic North. The thrust axis initially points against velocity.

The 2/4/6 s estimates are also recorded diagnostically. Reject vertical speed exceeding total speed; do not silently substitute another window. The 2 s entry estimate, 1,272.664 m/s, exceeds total speed 1,260.277 m/s and was rejected. Landing's 2/4/6 s derivative estimates are 2.612/58.076/65.946 m/s, motivating a separate landing initialization.

For the final legacy landing segment, assume a constant descent-speed/total-speed ratio f over the preceding 6 s. Fit h(t) = 300 + f × ∫[t, 452.485] speed dt within a designed 100 m height discrepancy. The feasible ratio interval is 0.999733514–1; its midpoint gives horizontal/descent speeds 1.242425/76.100859 m/s. The 100 m discrepancy is an engineering tolerance, not a measurement-error bound.

The assumed target is ground distance horizontal speed × initial height / descent speed = 4.897809 m ahead. Place the target at the origin and initial North at −4.897809 m, radial height 300 m. Initial landing attitude is upright; roll and angular rate are zero for all phases. These are assumptions, not recovered geographic position, heading, attitude, or pad location.

Exclude the union of every inspected initialization window and boundary-interpolation sample from each phase's scoring:

| Initialized phase | Inclusive exclusion window, T+ [s] |
|---|---|
| Ascent | 0–0 |
| Entry burn | 366–372.004 |
| Aerodynamic descent | 378–384.016 |
| Terminal powered descent | 423–429.028 |
| Landing | 446.485–452.485 |

Legacy input search uses common eligible observations after these exclusions. The score equally weights squared altitude RMSE/100 m and speed RMSE/10 m/s; the scales are not measurement standard deviations. Only selected variables in [flight_reconstruction.yaml](../../configs/analysis/flight_reconstruction.yaml) were searched. Evaluation limits were 80 for ascent and 60 for recovery, without verified convergence. Direction, command shape/timing, and fin control were fixed; no globally minimum-error trajectory is claimed. The search did not cover every preliminary candidate; aerodynamic-descent fin deflection stays zero.

## Configuration and tools

`flight_reconstructed_*` inherits preliminary `flight_comparison_*` configurations. Recovery cases pass final mass/RCS gas forward, but initialize position, velocity, and attitude independently.

| Script | Purpose |
|---|---|
| check_flight_reference.py | Source integrity, structure, and derived-channel quality checks |
| prepare_flight_observations.py | Unit conversion, windows, exclusions, and observation-quality reports |
| prepare_flight_scenarios.py | Check preliminary configurations and initialization usage; --write-configs regenerates them |
| reconstruct_flight.py | Search declared input ranges and generate final configurations |
| verify_flight_reconstruction.py | Independent integration and step-size checks of final runs |
| check_flight_sensitivity.py | Sensitivity of the frozen final settings |
| compare_public_flight.py / plot_final_flight_comparison.py | Aggregate verification/comparison evidence and plot selected final runs |

Implementations are in [scripts](../../scripts) and [validation](../../src/validation). Use a fresh output directory rather than overwriting historical runs.

```bash
.venv/bin/python scripts/check_flight_reference.py
.venv/bin/python scripts/prepare_flight_observations.py
.venv/bin/python scripts/prepare_flight_scenarios.py
```

Generated evidence lives under `results/verification/public_flight_comparison/`, including observation preparation, initialization, and reconstruction summaries. The ignored results directory must be regenerated or transferred separately.
