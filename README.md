# Team B · Project 3

Develop **ZEM/ZEV and optimization-based terminal landing guidance** using one sourced problem and the same Team 4 simulator/navigation pipeline.

| Read first | Purpose |
|---|---|
| [Problem](docs/project3/PROBLEM.md) | Fixed initial state, 33 s terminal epoch, physics and constraints |
| [Sources](docs/project3/SOURCES.md) | Public evidence, calculated values, and declared modelling choices |
| [Development and roles](docs/project3/DEVELOPMENT.md) | Owners, workflow and deliverables |
| [Integration handoff](docs/project3/HANDOFF.md) | Commands and comparison rules for Anand and Philipp |
| [Guidance interface](docs/project3/INTERFACES.md) | ENU net force, timing, logging and terminal handling |
| [Code and development commands](docs/project3/CODE.md) | Native runner, solver conversion and candidate validation |

- **Jaehyun:** ZEM/ZEV implementation.
- **Kwanwoo:** shared setup, optimization implementation, and final review of both guidance laws.
- **Anand and Philipp:** navigation, integration, scenario design and repeated tests, jointly.

## Start development

Python 3.10+ and a C++20 compiler are required for the native pipeline.

```console
python -m pip install -e ".[dev,optimization]"
python -m project3 audit
python -m project3 verify
python -m project3.native --method reference --navigation identity --output results/project3_reference
python -m project3.native --method optimization --check-config
```

The reference command runs the **actual C++ plant, common attitude control and allocation** with a diagnostic reference follower. Identity navigation is an explicit deterministic integration check. Select `--navigation synthetic_eskf` for Team 4's IMU/GNSS/radar and ESKF pipeline.

The [optimization guidance](docs/project3/OPTIMIZATION.md) uses a nonlinear preflight plan, fast sequential QP corrections and trajectory tracking. [ZEM/ZEV guidance](docs/project3/ZEM_ZEV.md) uses fixed-epoch ZEM/ZEV feedback with drag feedforward and explicit saturation. Change only `--method` to select a law.

To optimize the powered-phase duration and terminate on actual contact:

```console
python -m project3.native --method optimization --time-policy optimized --navigation synthetic_eskf --seed 0 --output results/optimized --replay
python -m project3.benchmark --time-policy optimized --navigation synthetic_eskf --repeats 5 --first-seed 0 --output results/optimized_benchmark.json
```

The default `--time-policy fixed` preserves the 33 s comparison. Optimized mode retains the same initial state, sensors, physical constraints and touchdown limits; the 33 s comparison is reported separately. Time selection and initial planning run before the episode clock.

## Shared baseline

Initial ENU position is (1163, 0, 4739) m, velocity (−137.078, 0, −288.846) m/s, mass 36,079 kg, and terminal epoch **33 s**. The interval comes from CRS-11 event annotations; it is a project-fixed comparison time, **not a published fuel-optimal time**. Reconstructed geometry and adopted vehicle parameters do not constitute exact flight telemetry.

Guidance runs every 0.1 s with zero-order-held force. Control runs every 0.02 s, navigation every 0.01 s and native integration every 0.001 s. The matched baseline uses constant-Cᴅ drag, common inverse-square gravity, pressure-corrected thrust, a 200 kg protected RCS reserve and ideal actuators. Native attitude dynamics remain active.

![Offline held-force feasibility check](artifacts/project3/reference_check.png)

The [offline summary](artifacts/project3/reference_summary.json) verifies the held-force problem. The [native reference snapshot](artifacts/project3/native_reference_summary.json) records the original fixed-time fixture. Current scoring requires actual soft contact, position/speed/pose/path limits and the full guidance deadline. Fixed mode additionally requires contact at 33 ± 0.25 s; the [contact-time budget](docs/project3/CONTACT_TIMING.md) derives this project criterion from correlated sensor uncertainty, terminal deceleration and contact-event resolution. Optimized mode requires an executed engine cutoff followed by contact. Historical fixed-time artifacts retain their original criteria.

The reference follower and its interior test trajectory are integration fixtures, not either submitted guidance law. No completed optimization/ZEM-ZEV comparison is claimed.

Team 4 foundation: [tiel2/RLV-Sim-2026](https://github.com/tiel2/RLV-Sim-2026), commit `30fa6c4696d9e8093e4029ada0976e01e1ce546e`.
