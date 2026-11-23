# Physics-based input and parameter fitting to CRS-11 observations

This document describes a **legacy Team 4 calibration campaign**, separate from the [Project 3 common guidance case](../project3/PROBLEM.md). Numerical results below are historical records, not checks rerun for the documentation translation.

The `flight_calibrated_*` scenarios fit inputs and uncertain parameters to public height/speed observations. Landing uses **closed-loop LCvx guidance and PD control**; the first four phases use fitted input schedules. Every candidate is integrated from its initial state using native 6-DOF equations and actuator dynamics. Observations never overwrite propagated states, and no artificial error-correction force is added.

Existing project2 physics experiments, flight_reconstructed comparisons, and the LCvx soft-landing baseline remain separate. Default scenarios and shared physical models are not replaced.

## Why the earlier trajectories diverged

1. Ascent had only three throttle values and one 10–12 s gimbal command. Thrust magnitude/direction differences accumulate into speed and position errors.
2. Recovery used constant throttle, neutral fins, and passive attitude motion. Vertical speed came from short differentiation of a height display quantized in 100 m steps; aerodynamic coefficients were assumed. Matching total speed does not determine velocity direction, lift, or drag.
3. Approximately 6 s used to initialize the next phase were excluded from scoring and the earlier input fit. In powered descent, inputs after 18 s therefore did not affect that score, leaving late inputs weakly constrained.
4. LCvx targeted a designed ground point without an observation-history objective and could choose an earlier touchdown.

## Fitting formulation

Engineering search ranges, normalization scales, and regularization are in [flight_calibration.yaml](../../configs/analysis/flight_calibration.yaml). These are not measurement uncertainties or confidence intervals.

| Fit | Variables | Held fixed |
|---|---|---|
| Ascent | Six throttle and six small gimbal commands | Initial state/mass, vehicle, engine, atmosphere, Earth model |
| Joint three-phase recovery | Three entry throttle values; three initial flight-path angles; two initial attitude offsets; four common aerodynamic multipliers; four powered-descent throttle values and ignition delay; entry initial mass | Observed initial height/total speed, heading, engine hardware and actuator bounds |
| Landing | LCvx terminal epoch, thrust-rate limit, and tracking gains, retaining the earlier fitted initial height | LCvx/PD loop, realistic actuators, preceding final mass/throttle state |

Base drag, transonic rise, high-Mach rise, and normal force have separate multipliers; cd_alpha shares the base-drag multiplier. Each multiplier is shared across all four recovery segments. Splitting them allows different low/high-speed corrections without assigning different atmosphere or engine models to each phase. Fins remain neutral; wind/slosh remain disabled.

Bounded least squares minimizes time-weighted height/speed residuals and weak regularization, using scales 100 m and 10 m/s and equal phase/channel weighting. Candidate counts include numerical-Jacobian evaluations; evaluation-limit and convergence terminations are recorded separately. A preliminary search candidate seeds the fit. Neither global optimality nor unique real inputs are claimed.

Input fitting uses every quality-eligible observation after each phase starts, including observations used to initialize the following phase. Before/after scoring retains the original initialization/quality exclusions. This is a descriptive fit to reused observations, not an independent validation split.

Eligible samples and weights are frozen before search. Reject candidates that end before covering them rather than rewarding a short low-error overlap. Fuel depletion, nonfinite propagation, aerodynamic-table violations, and insufficient duration also reject candidates.

## LCvx/PD closed-loop landing

`flight_calibrated_landing` inherits the LCvx/PD structure of flight_reconstructed_landing, selects realistic actuators, and removes the fitted throttle timetable.

- LCvx plans from current initial position/velocity/mass to the ground target.
- Every 20 ms, the tracker corrects thrust using current estimated position/velocity.
- PD uses attitude/angular rate to request torque, realized through TVC.
- Navigation remains IdentityNav; this does not validate sensor-based navigation.

The designed LCvx terminal epoch is **12.145 s** after this legacy segment starts, based on the public speed record's end. It is not a verified contact time. Drag-corrected SOCP retains that epoch. Setting convex_replan=false fixes the plan once while tracking feedback/PD continue. Other cases retain the default free-time search when convex_touchdown_time_s is null.

A **30 kN/s** planned thrust-magnitude rate cap discourages abrupt changes and premature braking. It is more conservative than the hardware bound. Planning Cᴅ is **2.0**; vertical position/velocity gains are **6 s⁻² / 4 s⁻¹**. Horizontal gains and the PD structure are retained.

Terminal position is the ground target, horizontal velocity is zero, and downward terminal speed is hard-bounded to **0–0.5 m/s**. There is no terminal slack or early-cutoff correction. Propagation continues to actual ground contact with existing soft-landing scoring and unchanged force, lag, slew, and rigid-body equations.

Initial height remains the earlier fitted **348.764 m**, obtained under an assumed 100 m display discrepancy around 300 m. This does not identify actual sensor error. Initial total speed retains the observation; descent and attitude are assumed vertical. Final mass/center-engine throttle from calibrated powered descent initialize landing. The assumed initial ground projection is the target because actual pad position is unavailable.

## Historical results and verification

RMSE values use the earlier scoring policy and common comparison duration:

| Phase | Height RMSE, earlier → calibrated [m] | Speed RMSE, earlier → calibrated [m/s] |
|---|---:|---:|
| Ascent | 51.28 → 32.79 | 28.61 → 2.23 |
| Entry burn | 136.65 → 93.92 | 25.96 → 6.53 |
| Aerodynamic descent | 599.30 → 139.17 | 66.37 → 13.51 |
| Terminal powered descent | 273.75 → 46.77 | 32.88 → 14.49 |
| Closed-loop landing | 72.71 → 28.10 | 10.94 → 0.97 |

Landing speed RMSE is **0.97 m/s** over the common 6.040 s and **1.11 m/s** over all 12.112 s of eligible speed observations. Recorded contact occurs at **12.230 s**, with speed **0.483 m/s**, assumed-target error **0.0138 m**, and **8.076 t** main propellant remaining, satisfying the legacy soft-landing criteria.

Ascent stopped at 80 candidate evaluations; no optimal convergence is claimed. Joint recovery stopped on ftol. Initial recovery mass reached its **44.000 t** upper bound; transonic multiplier **0.500**, some throttles **0.400**, and ignition delay **5.900 s** also reached search bounds. Solver termination does not establish model/range adequacy.

Fitted multipliers were base **1.84976**, transonic **0.50000**, high-Mach **0.92398**, and normal **1.99891**; they are not measured coefficients. Aerodynamic descent ended near **4,468 m / 274.6 m/s**, still differing from the next segment's observation-based **4,700 m / 319.7 m/s** initial condition. Better independently initialized RMSE does not reconstruct a continuous flight.

The campaign checked state/actuator limits and mass bookkeeping for five phases. The first four used independent integration and 1 / 0.5 / 0.25 ms step checks. Landing used contact performance and closed-loop 2 / 1 / 0.5 ms comparisons, not prescribed-input replay as a substitute for feedback verification. Initial pitch ±1° also landed softly. Feedback regression checks changed estimated velocity/rate with the same plan/epoch and verified changed throttle/gimbal commands. The historical campaign recorded **470 pytest tests and Ruff passing**.

Generated evidence paths, excluded from Git:

- Earlier open-loop archive: `results/verification/flight_calibration_final_20261110/`.
- Closed-loop results: `results/verification/flight_calibration_closed_loop_final_20261110/`.
- General-run verification: `results/verification/flight_calibration_closed_loop_20261110_verified/`, including landing plan-tracking plots and verification.json.

All five phases independently initialize position, velocity, and attitude. Recovery passes computed final mass/RCS gas forward; powered descent also passes final throttle into landing. Height/total speed alone cannot uniquely identify mass, aerodynamics, inputs, attitude, or the actual 3D path.

## Reproduction

Fitted YAML configurations are committed, so ordinary runs do not require rerunning the fit.

```bash
.venv/bin/python scripts/run_single.py \
  scenario=flight_calibrated_ascent \
  hydra.run.dir=results/calibrated/ascent
.venv/bin/python scripts/view_replay.py results/calibrated/ascent --system

.venv/bin/python scripts/run_single.py \
  scenario=flight_calibrated_landing \
  hydra.run.dir=results/calibrated/landing
.venv/bin/python scripts/view_replay.py results/calibrated/landing --system
```

Other phase names are flight_calibrated_entry_burn, flight_calibrated_aero_descent, and flight_calibrated_powered_descent.

To rerun input identification and closed-loop landing into fresh output directories:

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/calibrate_flight.py \
  --output results/verification/flight_calibration_repeat --write-configs
OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/verify_flight_calibration.py \
  --output results/verification/flight_calibration_verified_repeat
```

To reuse earlier first-four-phase searches while recalculating landing, select a new output directory and pass `--reuse-input-searches results/verification/flight_calibration_final_20261110`. To reuse a completed matching search, use --resume with the same output path and evaluation budget; configuration, bounds, physical checks, and recomputed residuals are checked before reuse.

Search outputs include objectives, parameters, termination/rejection reasons, and comparison figures. Verification produces resolved_config.yaml, physics.npz, actuators.npz, flight_comparison.json, replay.json, and verification.json. These checks assess consistency of the declared model/implementation, not the accuracy of real Falcon 9 parameters.
