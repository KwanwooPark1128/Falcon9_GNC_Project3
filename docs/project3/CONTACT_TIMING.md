# Fixed terminal time and contact-time error

The comparison retains a **33.0 s planning target** and accepts actual contact within **±0.25 s**. This is a project criterion derived below, not a numerical requirement quoted from a Falcon 9 paper. Initial conditions, sensor noise and all other physical landing limits are unchanged.

## Why 33 s

The pinned CRS-11 event annotations give 429 s and 462 s, a 33 s interval. These are webcast-derived annotations, not exact engine or contact telemetry. The common nonlinear problem independently verifies feasibility at 33 s. A 32.9 s case is also feasible, but changing the planning epoch is not compensation for navigation or shutdown errors. No claim is made that 33 s is globally fuel optimal.

The planning target and actual first-contact event are separate quantities. The fixed-time safety guard first checks whether reducing thrust can avoid ascent. It caps thrust when feasible and schedules irreversible shutdown only if even minimum powered thrust cannot retain descent and the coast is safe. This prevents a correct final braking command from being replaced unnecessarily by early engine shutdown.

## Literature

| Source | Used here |
|---|---|
| [Blackmore (2017)](https://www.nationalacademies.org/read/23659/chapter/10), “Small Margin for Error”, pp.35–36 | Sensitivity of the simultaneous zero-height/zero-velocity target; precise vertical state knowledge |
| [Anzalone et al. (2019), NASA, AAS 19-091](https://ntrs.nasa.gov/citations/20190002112), pp.2–4, 10–11 | Separate descent phases, navigation errors and engine shutdown timing; no lunar vehicle values are transferred |
| [Zaragoza Prous et al. (2025)](https://doi.org/10.3390/aerospace12020111), §4.2.1 | The retained 2 m / 2 m/s research thresholds; the existing project contact limits remain unchanged |
| [NIST, uncertainty propagation](https://www.nist.gov/pml/nist-technical-note-1297/nist-tn-1297-appendix-law-propagation-uncertainty) and [coverage factors](https://physics.nist.gov/cuu/Uncertainty/coverage.html) | Covariance, correlated errors and expanded uncertainty; k = 3 is a declared project reserve |

None supplies a ±0.25 s Falcon 9 tolerance. A local three-sigma budget is not a mission-success probability certificate.

## Why centimetres become tenths of a second

Near the zero-speed target, nominal height is approximately h(T − τ) = ½aτ². Therefore a height displacement ε produces a time displacement approximately √(2|ε|/a). For example, ε = 0.06 m and a = 8 m/s² give 0.122 s. Dividing height error by terminal velocity is unsuitable because the target velocity is zero.

A change in T shifts this braking trajectory; it does not remove the uncertain height displacement. The sensor-driven time spread must be assessed separately from a deterministic early cutoff.

## Reproducible uncertainty calculation

[contact_timing.py](../../project3/contact_timing.py) uses only the common model, the deterministic nominal reference and the unchanged [sensor settings](../../configs/gnc/navigation/synthetic_eskf.yaml). Monte Carlo contact times do not enter the calculation.

The vertical state is height, Up velocity and accelerometer bias. Covariance starts with the existing GNSS and bias priors and propagates on the 0.01 s navigation grid. Unlike the former radar-only calculation, it includes GNSS position/velocity updates and their height/velocity correlation. GNSS is deliberately thinned to one observation every 0.3 s; radar aiding is conservatively delayed until 18 s, leaving 15 s before the target. The nominal reference must already be within the radar range then.

During the final second, this calculation gives maximum standard deviations of approximately 0.07122 m in height and 0.02098 m/s in vertical velocity. Let P denote its correlated 2×2 height/velocity covariance. A timing displacement τ has projected height uncertainty:

σₑ(τ)² = Pₕₕ − 2τPₕᵥ + τ²Pᵥᵥ.

The common force floor, minimum fuel-flow bound and the guard's 32 s earliest cutoff give a final-second mass bound of 30317.6675 kg. With a terminal force-tilt envelope of 5°, the powered vertical deceleration lower bound is 7.00014 m/s². The tilt envelope is an analysis assumption checked on every validation run, not a new relaxed landing limit.

The existing 0.01 m numerical ground tolerance is reserved for nominal model/tracking height error. The local time allowance solves:

½aₘᵢₙτ² = 0.01 m + 3 max √(Pₕₕ − 2τPₕᵥ + τ²Pᵥᵥ).

The maximum is over the covariance envelope in the final second. The solution is **0.246438 s**. Add the existing **0.001 s native contact-event resolution**, giving **0.247438 s**. Round upward to the 0.05 s radar sampling period: **0.25 s**.

The 0.1 s guidance hold and the control/navigation clocks already run inside the calibrated plant/controller simulation. They are not additional independent delays to sum again. Their effects are checked with perfect-navigation diagnostics and the unchanged command-hold model.

## Applicability and verification

The nominal diagnostics must remain within the 0.01 m equivalent terminal-height reserve. Actual full-ESKF covariance and projected errors are checked against the calculation, together with at least 15 s of radar aiding, the 0.3 s terminal GNSS-gap envelope and at most 5° actual thrust tilt in the final second. This reduced model is a conditional engineering budget, not a rigorous bound for arbitrary winds, sensor outages or model mismatches. Those cases retain the same window and are reported separately.

All runs still require actual soft contact, the original position/speed/pose/path/engine/mass limits and every full guidance call within 0.1 s. The 34 s observation horizon does not enlarge the accepted contact interval of **32.75–33.25 s**.

```console
python -m project3.contact_timing
python -m project3.campaign --name fixed_contact_window --cases A_eskf --methods zem_zev optimization --seeds 0 5 --workers 1 --full-logs
python -m project3.analysis results/campaigns/fixed_contact_window
python -m project3.contact_timing --campaign results/campaigns/fixed_contact_window
```

Use one worker with OPENBLAS_NUM_THREADS, OMP_NUM_THREADS and MKL_NUM_THREADS set to 1 before Python. This controls numerical-library threading, not the 0.1 s pass threshold. A separate prospective seed range tests the chosen window without changing it afterward.
