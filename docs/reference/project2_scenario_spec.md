# Five representative Project 2 scenarios

This is the **legacy Team 4 specification recorded on 3 November 2026**, not the [Project 3 common landing problem](../project3/PROBLEM.md).

The five independently initialized phases are ascent, entry burn, aerodynamic descent, terminal powered descent, and landing. All use spherical rotating Earth. The first four verify physical/numerical implementation under prescribed inputs; landing uses closed-loop LCvx/PD to contact. A continuous flight or a reduced CRS-11 RMSE is not the completion criterion. Sensor/navigation integration is a separate extension required for complete Project 2 work.

## 1. Scenarios

Times are local to each phase. NED velocity is positive downward in its third component. Values below are rounded for explanation; YAML preserves execution precision.

| Phase / configuration | Initial height [m] | Initial NED velocity [m/s] | Total mass [kg] | Input and termination |
|---|---:|---|---:|---|
| [Ascent](../../configs/scenario/project2_ascent.yaml) | 0 | (0,0,0) | 545,200 | Nine-engine prescribed input; cutoff command at 145 s; end at 150 s |
| [Entry burn](../../configs/scenario/project2_entry_burn.yaml) | 47,500 | (406.9,0,1192.8) | 40,000 | Engines [0,1,5], each at throttle 0.50; cutoff at 12 s; end at 14 s |
| [Aerodynamic descent](../../configs/scenario/project2_aero_descent.yaml) | 35,000 | (480.6,0,824.0) | 34,000 | Main engines off, exposed neutral fins; end at 45 s |
| [Terminal powered descent](../../configs/scenario/project2_powered_descent.yaml) | 4,700 | (142.7,0,286.1) | 32,000 | Center engine throttle 0.55; cutoff at 20 s; end at 22 s |
| [Landing](../../configs/scenario/project2_landing.yaml) | 300 | (0,0,25) | 29,500 | One engine; rotating-Earth LCvx/PD closed loop; stop at contact or 40 s |

Earlier ground contact triggers the normal termination predicate. Terminal powered descent demonstrates deceleration, fuel use, and shutdown response; it is not a soft-landing guidance design. Landing reuses the pdg baseline with rotating Earth. It does not continue the preceding descent's final state.

Ascent assumes completed ignition and uses throttle 1 except 0.8 during 50–74 s, a 0.002 rad pitch-gimbal command during 10–12 s, and shutdown at 145 s. Pad release follows the reaction/acceleration condition. The three prescribed recovery cases start at throttle zero and command zero gimbal, fin deflection, and RCS. Fin exposure is zero in ascent and one in recovery, with the existing instantaneous-exposure approximation. Attitude propagates through 6-DOF dynamics. The first four cases do not use navigation/GNC to track a trajectory; landing uses the existing closed loop with truth pass-through navigation.

## 2. Initial conditions and assumptions

Height/velocity in the first four cases were adopted from an earlier CRS-11 observation analysis as nominal examples. Attitude, mass, and input are assumptions. Values are frozen in YAML, so baseline execution does not need to read webcast data.

| Item | Convention or assumption for prescribed-input cases |
|---|---|
| Coordinates | Earth-fixed Cartesian axes aligned with NED at the origin. Earth-center position Rᶠ = r + (0,0,−R); height h = ‖Rᶠ‖ − R. |
| Earth | Spherical central gravity plus rotation; reference latitude 28.6° is an engineering assumption, not geographic flight reconstruction. |
| Ascent horizontal origin | Launch point on the sphere, (0,0) m; no legacy flat-model landing-pad offset. |
| Recovery horizontal origin/heading | Initial ground projection is (0,0); horizontal velocity points along synthetic North, not a measured heading or distance to the pad. |
| Ascent attitude | Roll/pitch/yaw = (0,90,45)°; zero angular rate. |
| Recovery attitude | Body +x initially opposes velocity; roll 0°, yaw 180°, pitch approximately 71.163 / 59.749 / 63.490°; zero angular rate. |
| Actuators | Initial TVC/fin angles and rates zero; recovery starts at throttle zero. |
| Environment | Central gravity, Coriolis/full centrifugal acceleration, layered ussa_poly atmosphere; no wind, faults, or slosh. |
| Navigation | Not constructed for the prescribed cases; logged states are simulation truth. |

The horizontal origin is not assumed to be the real pad, so origin-relative landing error is not a flight-validation metric. Retrograde attitude and zero angular rate are not measured. Height/speed datums and real-vehicle parameter fidelity remain uncertain, separately from implementation verification.

The native `q_bn` quaternion defines the body-to-reference rotation C, where reference axes are origin-aligned and Earth-fixed. The `w_body` field is the body rate ω relative to those axes. Inertial body rate is ωᵢ = ω + CᵀΩ, where Ω is reference-frame Earth rotation; it enters Euler dynamics, inertia-rate terms, and expelled angular momentum. Quaternion/aerodynamic rotational propagation uses Earth-relative rate. The omega_inertial_body channel supplies truth for the later gyro model. Away from the origin, the fixed D axis differs from local radial down; height, flight-path angle, and vertical contact speed use the radial direction.

## 3. Mass and vehicle model

| Phase | Structure [kg] | Attached upper stack [kg] | RCS [kg] | Main propellant [kg] |
|---|---:|---:|---:|---:|
| Ascent | 25,000 | 120,000 | 200 | 400,000 |
| Entry burn | 25,000 | 0 | 200 | 14,800 |
| Aerodynamic descent | 25,000 | 0 | 200 | 8,800 |
| Terminal powered descent | 25,000 | 0 | 200 | 6,800 |
| Landing | 25,600 | 0 | 200 | 3,700 |

These are independent budgets, not masses connected by adjacent phases' fuel consumption. Structural mass excludes both propellant systems. Check total mass, positive propellant, tank capacity, and burn budgets. CG/inertia follow the existing dual-tank geometry and mass integration.

The [common recovery configuration](../../configs/scenario/_project2_recovery.yaml) uses per-engine vacuum thrust 914 kN, Iₛₚ 311 s, back-pressure area 0.68 m²; nose-relative tank bottoms (−26,−40) m, lengths (25,14) m, radii (1.8,1.8) m, densities (1230,810) kg/m³, and O/F = 2.56. Vehicle length is 42 m, structural CG −30 m, and structural inertia (43000,3700000,3700000) kg·m². These are declared model assumptions, not certified CRS-11 measurements.

Nominal constant-input flow and shutdown margin are checked before execution, but do not replace integrated actuator flow or prove enough return reserve. Actual consumption/final force are checked in the run. RCS is inactive; this campaign does not validate RCS attitude maneuvers.

### Landing configuration

[project2_landing](../../configs/scenario/project2_landing.yaml) reuses the initial state, single-engine vehicle, and LCvx/PD loop of the [baseline](../../configs/baseline/pdg.yaml), adding rotating Earth and tracking gains.

Initial NED position is (0,0,−300) m, velocity (0,0,25) m/s, roll/pitch/yaw (0,90,0)°, angular rate zero, throttle zero; the target is rest at the origin. Structure/tanks/engine parameters differ from the prescribed recovery cases. This is not a recovered real-flight landing state.

Environment: spherical rotating Earth, assumed 28.6° latitude, central gravity, Coriolis/full centrifugal acceleration, ussa_poly; no wind/slosh/faults. Actuators are ideal, navigation passes through truth, guidance is LCvx, control is PD, and RCS allocation is disabled. Plant/navigation/control/guidance/log periods are 1/10/20/1000/100 ms.

Nominal planning gravity includes surface centrifugal acceleration. N/E/D position gains are (0.1,0.1,1) s⁻² and velocity gains (0.6,0.6,4) s⁻¹, retaining vertical gains while reducing lateral oscillation. Planning is a local constant-gravity 3-DOF approximation; the plant propagates curvature/rotation in 6-DOF. The historical soft landing does not establish realistic-actuator or sensor-navigation performance. The +baseline=pdg case remains a separate fixed-Earth regression. Contact terminates the run and triggers scoring; landing-leg impact/structural dynamics are absent.

## 4. Verification criteria

The following apply to the first four prescribed-input cases:

- Initial state, input schedule, and periods match configuration; timestamps increase. Events lie on the plant grid. Separate commanded cutoff time from final simulation time to inspect actual shutdown response.
- Mass bookkeeping error ≤0.001 kg; quaternion norm error ≤10⁻¹². Check nonnegative propellant, no mass increase, zero inactive-engine force, zero RCS consumption, and zero final actual thrust.
- Compare against separate DOP853 propagation of the declared Newton–Euler/mass/rotation/realistic-actuator/neutral-fin equations. Bounds: position 0.01 m, speed 0.001 m/s, attitude/rate 10⁻⁶ rad / rad/s, mass 0.001 kg. Tightening reference tolerances must change results by less than one tenth of these bounds.
- Compare shared samples at 2/1/0.5 ms: position 0.1 m, speed 0.01 m/s, attitude 10⁻⁴ rad, mass 0.01 kg, dynamic pressure 10 Pa, termination time 0.005 s.
- Reject aerodynamic angle-of-attack/Mach table-domain violations. Numerical consistency does not validate real-vehicle coefficients.
- Check replay attitude, CG, engine count/positions, actual thrust direction, fin exposure, and reverse seeking.

Landing is a separate closed-loop soft-contact regression: actual contact before the time limit, landing_class=soft, success=true, and finite states, valid quaternion/propellant/mass bookkeeping/table domain. Thrust need not be zero at contact. Do not present prescribed-input DOP853 checks as closed-loop landing verification.

Earlier 35 s / 33 s prescribed burns stopped descent, reversed into ascent, and left the aerodynamic domain. The current experiment uses **20 s burn + 2 s shutdown observation** to study deceleration/shutdown while descending. This legacy choice is separate from Project 3's 33 s guidance interval.

High-altitude ascent extends the layered atmosphere; empirical atmospheric/aerodynamic fidelity remains a limitation. Earth omits ellipsoidal/J2, gravity-gradient torque, and tides. Circular/elliptic orbit and torque-free rotation checks are implemented in [check_rotating_earth.py](../../scripts/check_rotating_earth.py).

## 5. Running and outputs

Choose one scenario above and use the common replay viewer:

```bash
.venv/bin/python scripts/run_single.py scenario=project2_landing
.venv/bin/python scripts/view_replay.py --system
```

For fixed output paths and the full five-phase checks:

```bash
.venv/bin/python scripts/run_single.py scenario=project2_ascent hydra.run.dir=results/project2_physics/ascent
.venv/bin/python scripts/run_single.py scenario=project2_entry_burn hydra.run.dir=results/project2_physics/entry_burn
.venv/bin/python scripts/run_single.py scenario=project2_aero_descent hydra.run.dir=results/project2_physics/aero_descent
.venv/bin/python scripts/run_single.py scenario=project2_powered_descent hydra.run.dir=results/project2_physics/powered_descent
.venv/bin/python scripts/run_single.py scenario=project2_landing hydra.run.dir=results/project2_physics/landing
.venv/bin/python scripts/check_project2_segments.py
.venv/bin/python scripts/check_rotating_earth.py
.venv/bin/python scripts/view_replay.py results/project2_physics/powered_descent
```

Outputs include trajectory, force/torque, propellant, attitude/rate, inputs/events, and replay. The checker stores verdicts/physics figures under results/verification/project2_segments/physics/. Generated figures/JSON/NPZ/resolved configurations are ignored by Git and require regeneration. Status validation.json=not_requested means a separate standardized analytical-reference check was not selected; inspect the checker's verification.json instead. Use --scenario landing to check only landing.

## 6. Optional CRS-11 comparison

Webcast observations provide height/speed/time scale context. They do not separate sensor/navigation/broadcast delays or supply full measured 6-DOF truth. Initial conditions, mass, inputs, attitude, and environment differ from the simulations, so RMSE is not directly simulator or navigation error. Flight RMSE is not a required pass criterion.

The first four cases default to scenario.reference.enabled=false. Explicit comparison:

```bash
.venv/bin/python scripts/run_single.py scenario=project2_entry_burn scenario.reference.enabled=true hydra.run.dir=results/project2_optional/entry_burn
.venv/bin/python scripts/check_project2_segments.py --compare-flight --output results/project2_optional/checks
```

There is no corresponding public-flight comparison assigned to the landing regression. Input provenance is recorded in [project2_segments.yaml](../../configs/analysis/project2_segments.yaml) and generated reference_analysis.json. Experiment duration and optional reference window remain separate: 22 s powered descent does not cover the entire observed flight to contact.

Retain the [observation policy](crs11_flight_reference.md), 2/4/6 s derivative sensitivity, rejection of inconsistent components, gaps, and displayed-zero limitations. Earlier comparisons including the 35 s burn are historical and not current pass/fail criteria. Separate flight_reconstructed cases use limited input search; they do not establish fin-controlled aerodynamic tracking or continuous flight reconstruction. Navigation errors are evaluated against separate simulation truth and synthetic measurements.
