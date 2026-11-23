# Code guide / 코드 설명

## File map / 파일 구성

| Path | Purpose |
|---|---|
| project3/config/benchmark.json | Single source of common parameters and source metadata / 공통 설정 |
| project3/source_case.py | Recompute start geometry and event interval from pinned CRS-11 files |
| project3/contracts.py | Immutable Estimate, LandingProblem, GuidanceCommand and Guidance protocol |
| project3/problem.py | Load configuration and construct the common conservative force envelope |
| project3/model.py | Standalone 3-DOF ENU dynamics, atmosphere, engine pressure and mass flow |
| project3/zem_zev.py | Kwanwoo's unimplemented guidance entry point |
| project3/optimization.py | Anand's unimplemented guidance entry point |
| project3/frames.py, team4_adapter.py | ENU/NED boundary and Team 4 guidance factory |
| project3/team4_config.py | Shared JSON → Team 4 parameter mapping |
| project3/generate_reference.py | Optional offline collocation solver; separate from online guidance |
| project3/verification.py | Independent RK4 replay and explicit constraint/terminal checks |
| project3/plot_reference.py | Rebuild the saved check figure |
| project3/tests/ | Contract, physics-limit and saved-reference tests |
| src/native/plant.cpp | Original Team 4 C++ dynamics |
| src/gnc/navigation/synthetic_eskf.py | Original sensor models and aided ESKF |
| src/gnc/guidance/convex/ | Existing optimization code to inspect before implementing the new law |
| src/gnc/control/, src/gnc/allocation/ | Shared attitude control and engine/actuator allocation |
| src/sim/loop.py | Existing multirate closed-loop simulation loop |

## Read saved outputs / 실행 없이 확인

- [Figure](../../artifacts/project3/reference_check.png): trajectory, speed, thrust, mass and tilt.
- [Summary](../../artifacts/project3/reference_summary.json): solver status; independent full/half-step checks and raw residuals.
- [Rollout CSV](../../artifacts/project3/reference_rollout.csv): t, ENU position/velocity, mass, net ENU force.
- [Controls](../../artifacts/project3/reference_controls.json): first-order-hold force nodes, collocation states and configuration hash.
- [Audit](../../artifacts/project3/audit.json): source hashes, geometry consistency and implementation scope.

위 결과는 팀원 모두의 출발점입니다. 팀원이 자기 변경을 검증할 때만 아래 명령을 실행하면 됩니다.

## Commands / 명령

From the repository root, Python 3.10+:

```console
python -m project3.source_case
python -m project3 audit
python -m project3 verify
python -m unittest discover -s project3/tests -v
```

Those commands use only the standard library. To regenerate the optional offline witness/figure:

```console
python -m pip install -r requirements-project3-reference.txt
python -m project3.generate_reference --cold-start
python -m project3.plot_reference
```

Without --cold-start, the generator uses the matching saved solution as a solver seed.
It refuses to replace outputs if either independent replay fails.

## Team 4 integration seam / 통합 지점

Install the native Team 4 package with a C++ compiler using `python -m pip install -e ".[dev]"`.
Integration owner applies the common mapping **before** building the plant or GNC:

```python
from omegaconf import OmegaConf
from project3.problem import load_config
from project3.team4_config import common_overrides

for path, value in common_overrides(load_config()).items():
    OmegaConf.update(cfg, path, value, merge=False)
```

Select `gnc/guidance=project3_zem_zev` or `project3_optimization`, and `gnc/navigation=synthetic_eskf`.
Both factories initialize the identical LandingProblem.
Keep the repository root on the Python import path when Hydra changes the working directory.
The two laws intentionally raise NotImplementedError until their owners implement them.

Engine calibration uses vacuum_max = sea_level_max + p₀Aₑ and throttle_min = (sea_level_min + p₀Aₑ) / vacuum_max.
These are **derived mapping values**, not an official vacuum-engine rating.
Initial throttle is set to that minimum as a declared integration assumption.

The native plant retains attitude-dependent aerodynamic tables, rotational inertia, RCS and actuator dynamics.
The offline check uses constant-Cᴅ point-mass dynamics. The mapping does **not** make them identical:
Jaehyun must document this model mismatch, check initial attitude/rates and actuator tracking, and save the resolved native configuration.
Use one unchanged native setup for both laws; score Project 3 terminal metrics separately from legacy contact classification.

For detailed original native interfaces, see [architecture](../1_architecture.md) and [adding a module](../2_adding_a_module.md).
