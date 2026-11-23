# Common landing problem / 공통 착륙 문제

**공개 CRS-11 비행자료와 Falcon 9 사양을 이용한 최종 착륙 유도 비교.**
**A flight-informed comparison of terminal landing guidance using public CRS-11 data and Falcon 9 specifications.**

두 유도는 같은 초기 상태·목표·연소 구간·기체 제약을 사용합니다. 완성 후에는 동일한 Team 4 가상 센서와 항법 추정값으로 명령을 계산합니다. 시뮬레이터의 실제 상태는 평가기에만 제공합니다.

Both laws use the same initial state, target, powered interval and constraints. After integration they receive the same Team 4 navigation estimates; simulator truth is reserved for evaluation.

## Boundary conditions / 시작·종말 조건

| Quantity / 항목 | Common value / 공통값 | Origin / 값의 성격 |
|---|---|---|
| Landing site / 착륙장 | Stationary flat ground; target origin / 정지한 평지 | Project simplification / 설계 가정 |
| Position r₀ = (E,N,U) | (1163, 0, 4739) m | Calculated from provider-processed CRS-11 channels / [1] 계산값 |
| Velocity v₀ | (−137.078, 0, −288.846) m/s | Provider-reconstructed components / [1] 재구성값 |
| Target r(33), v(33) | (0,0,0) m; (0,0,0) m/s | Project target, not a measured final sample / 설계 목표 |
| Fixed duration | 33 s | 462 − 429 s from [1] annotations; fixing the interval is our choice |
| Initial mass m₀ | 36,079 kg | Research parameter [3], adopted here; not measured CRS-11 mass |
| Dry-mass bound | 25,600 kg | Research model [4], adopted here |
| Initial attitude, native integration | roll 0°, pitch ≈64.612°, yaw 90°; body rates (0,0,0) rad/s | Project design: nose against v₀; not measured flight attitude |

E는 비행 경로의 수평축을 모델의 동쪽으로 둔 것입니다. 실제 지리적 동쪽이나 GPS 위치를 알아냈다는 뜻이 아닙니다. N = 0도 설계 가정입니다. 고도는 평면 착륙장을 기준으로 모델에 사용합니다.

E is the chosen horizontal ground-track axis, not a recovered geographic heading. Zero cross-track and the flat-ground height datum are modelling choices.

### How 33 s and r₀, v₀ are obtained / 계산 근거

[1] `events.json`: landing_start = 429 s, landing_end = 462 s.
`analysed.json` at 429 s: altitude = 4.739 km, horizontal velocity = −137.078 m/s, vertical velocity = −288.846 m/s, downrange = −5.371 km.
Downrange at 462 s = −6.534 km, so E₀ = [−5.371 − (−6.534)] × 1000 = 1163 m.

가장 가까운 원시 영상 추출 표본은 428.995 s의 고도 4.7 km·속력 319.722 m/s입니다. 위 벡터와 고도 4739 m는 제공자가 처리한 채널입니다. **정확한 점화 순간의 기내 계측값이 아닙니다.** 462 s의 처리된 수직 속도도 −6.053 m/s로 남아 있어, 이를 정밀 접지 상태라고 취급하지 않습니다.

The nearest raw webcast-derived sample is 428.995 s, 4.7 km and 319.722 m/s. The vector inputs above are processed/reconstructed data. The annotated end still has −6.053 m/s reconstructed vertical velocity. **Neither annotation supplies exact ignition/contact telemetry. No published fuel-optimal time is claimed.**

The extraction is reproducible with [source_case.py](../../project3/source_case.py). Source files and their hashes are pinned in [benchmark.json](../../project3/config/benchmark.json).
[KARI's Falcon 9 flight analysis](SOURCES.md#references) reports landing ignition over approximately 1.5–5 km and 200–350 m/s; this case lies in that reported range.

## Vehicle and constraints / 기체와 제약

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

현재 공식 엔진 범위를 2017년 CRS-11에 적용하는 것도 모델 선택입니다. 당시 엔진의 실제 비행 추력 범위가 확인됐다고 주장하지 않습니다. 질량·비추력·공력·노즐 면적도 서로 다른 공개 연구에서 채택한 값이므로 **하나의 논문 사례를 그대로 재현한 벤치마크가 아닙니다.**

The vehicle is an explicitly assembled research model. Current public engine capability is not evidence of the historical CRS-11 throttle envelope; adopted masses and aerodynamic parameters are not recovered flight telemetry.

## Dynamics and force convention / 운동 모델과 추력

The offline check uses position, velocity and changing mass in 3-DOF:

- ṙ = v
- v̇ = F/m + D/m + g
- D = −½ρCᴅS‖v‖v
- ṁ = −(‖F‖ + pAₑ)/(Iₛₚ,ᵥₐ꜀g₀)

F is the effective engine thrust at ambient pressure; D is drag, p is pressure, Aₑ is nozzle exit area, ρ is density, and g points down. Atmosphere uses the US Standard Atmosphere 1976 troposphere [6]; gravity varies with height. These equations describe the powered interval only.

압력 보정은 Fₘᵢₙ(h) = Fₘᵢₙ,SL + [p₀ − p(h)]Aₑ이며 상한에도 같습니다. 따라서 해수면 최소 약 482 kN을 높은 고도에서도 그대로 쓰지 않습니다. 두 유도는 보수적으로 공통 범위 511.903–845.162 kN을 사용합니다. 질량 유량에서 압력을 중복 보정하지 않습니다.

## Saved feasibility evidence / 저장된 실현 가능성 확인

A fixed-time Hermite–Simpson/SLSQP solve provides an offline force history. Independent RK4 replay at 0.01 s and 0.005 s checks that history against dynamics and path/terminal limits. A polynomial is only a solver seed; it neither chooses 33 s nor supplies the accepted trajectory.

Reference acceptance settings are position 0.05 m, speed 0.02 m/s, force 1 N and ground residual 0.01 m. These are numerical tolerances, separate from the 2 m / 2 m/s performance scoring. Signed raw residuals remain in the saved output; altitude is never clamped to hide a miss.

See the [figure](../../artifacts/project3/reference_check.png), [summary](../../artifacts/project3/reference_summary.json) and [force history](../../artifacts/project3/reference_controls.json). This verifies feasibility in the stated point-mass model, not global optimality, exact flight reconstruction or completed native GNC performance.
