# ZEM/ZEV guidance

Owner: Jaehyun. This file is the single entry point for reviewing, running and testing the ZEM/ZEV law. Figures and per-seed tables: [ZEM_ZEV_results](../../ZEM_ZEV_results/README.md).

## Current integration

The law is merged with the shared pointing adapter, strict contact/pose scorer and campaign runner. See [HANDOFF.md](HANDOFF.md) for paired runs. The table below is historical evidence from the older scorer; it must not be interpreted as current physical-landing success. Its identity run ended 0.00749 m above ground with no contact.

## Original targeting-only results

Implemented and checked on top of `main` at `4136ef2` (Windows 11, Python 3.14, MSVC 14.43), 2026-11-30.

| Run | Legacy targeting pass | Notes |
|---|---|---|
| Offline 3-DOF, `project3/tests/test_zem_zev.py` | 7/7 tests | Nominal residual below 0.05 m / 0.05 m/s |
| Native, identity navigation | Pass | 0.05 m, 0.47 m/s, maximum actual tilt 29.38°, fuel 6,677 kg, mean compute 0.19 ms |
| Native, synthetic_eskf, seeds 0–19 | 10/20 | All 20 within 2 m; 19 within 2 m/s; no tilt violation |

ESKF failures: 8 early contacts (0.01–0.14 s before 33 s), 1 `monotonic_descent`, 1 terminal speed of 2.30 m/s (seed 19). Results are deterministic: the same seed reproduces the same pass count.

## Run

```console
python -m pip install -e ".[dev,optimization]"
python -m unittest discover -s project3/tests -v
python -m project3.native --method zem_zev --navigation identity --output results/zem_zev
python -m project3.native --method zem_zev --navigation synthetic_eskf --seed 0 --output results/zem_zev_eskf
```

On Windows the native build needs the MSVC environment: run the install from a shell where `vcvars64.bat` has been called, with `DISTUTILS_USE_SDK=1`.

## Law

Every 0.1 s guidance tick, from the navigation estimate (r̂, v̂, m̂) only:

τ = max(33 − t, 0.1 s), using the absolute epoch.

g(U) = (0, 0, −μ/(R + U)²).

ZEM = rₜ − (r̂ + v̂τ + ½gτ²), and ZEV = vₜ − (v̂ + gτ).

aₜ = 6 ZEM/τ² − 2 ZEV/τ.

aᴅ = −½ρ(U)CᴅS‖v̂‖v̂/m̂, and F = m̂(aₜ − aᴅ).

rₜ and vₜ are the shared target position and velocity. The drag model uses the shared atmosphere and reference area.

Gravity enters once, through the zero-effort prediction. Drag feedforward is required: without it the nominal 3-DOF case misses by 22.7 m and 31.4 m/s because the law does not know about the roughly 200 kN of initial drag.

Saturation order: (1) project into the command cone 30° − `tilt_margin_deg`, keeping the vertical component; (2) clip the magnitude to [`command_thrust_min_n`, `thrust_max_n`]. Saturation is normal operation, so status stays `ok`. At tgo ≤ 0 the law returns `terminal` with zero force; the adapter already stops calling guidance at 33 s.

## Settings

[config/zem_zev.json](../../project3/config/zem_zev.json); all values are `designed`.

| Key | Value | Reason |
|---|---|---|
| `tilt_margin_deg` | 1.5 | Nominal first command is 29.8°; actual tilt overshoots the command by about 0.9° through attitude tracking (DEVELOPMENT.md D4) |
| `minimum_time_to_go_s` | 0.1 | One guidance period; a 0.5 s floor left 0.08 m / 0.10 m/s offline and violated monotonic descent |
| `drag_compensation` | true | See Law |

## Diagnostics

Per guidance record, `float` or `str` only (DEVELOPMENT.md D5): `tgo_s`, `zem_e_m`, `zem_n_m`, `zem_u_m`, `zev_e_mps`, `zev_n_mps`, `zev_u_mps`, `raw_force_norm_n`, `saturated_min`, `saturated_max`, `saturated_tilt` (0 or 1), and `settings_sha256`.

## Review checklist

| DEVELOPMENT.md item | Where |
|---|---|
| Navigation estimates only, shared frame and units | `update()` reads only `Estimate`; no plant access |
| Same absolute terminal epoch | `problem.time_to_go_s(estimate)` |
| Gravity once, force limits, requested vs applied | ZEM/ZEV prediction; `_saturate()`; `raw_force_norm_n` and flags |
| Terminal, saturation and failure handling | `terminal` status at tgo ≤ 0; saturation flags; the law has no solver to fail |
| Required logs | Diagnostics above; ZEM/ZEV histories come directly from the log |

## Robustness

Offline 3-DOF (unknown to the law): Cd 0.6, Isp −1%, start +20 m E / −20 m U, start −2 m/s E / +2 m/s U all land within 0.5 m / 0.5 m/s with no constraint violation. Cd 0.4 drives the command onto the thrust floor (flag visible) and still ends within 2 m / 2 m/s, but with upward speed near the end.

Native ESKF diagnosis: navigation is accurate near the end (about 0.1 m, 0.01 m/s). The remaining terminal speed is lateral and comes from tracking: in the last 3 s the law asks for up to −240 kN east while the vehicle delivers +55 kN, because thrust pointing follows at 2 deg/s.

Tried and rejected on seeds 0–19 (official passes): horizontal-only tgo floor 1 s 9/20, 2 s 4/20, 3 s 2/20; finishing the horizontal channel 3–6 s early 0/20 (divergence); limiting the commanded direction to 1.8 deg/s inside the law 0/20 (tilt violations). The simple law above (10/20) is kept.

## Known limits

- Thrust-floor margin: the nominal law asks for 545–566 kN against a 512 kN floor. True drag lower than modelled, or thrust higher, saturates the floor and can produce upward speed (`monotonic_descent`).
- Early contact: the official rule needs contact no earlier than 33 − 0.01 s; height errors of a few cm move contact by 0.1 s (PLAN_1 §3.3, D2). Guidance cannot remove this.
- Late lateral corrections are limited by the 2 deg/s pointing reference (D1). Results before the D1 fix measure that integration behaviour as well as the law.
- The auxiliary mass estimate is ideal (D3).
