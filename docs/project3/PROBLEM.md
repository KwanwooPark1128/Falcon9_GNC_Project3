> **WITHDRAWN / 아래 수치 기준 철회.** 56 km / 83.0886 s 및 최소 추력 0 N은 공통 기준에서 제외했습니다. 아래는 변경 이력입니다. [현재 문헌 검토](LITERATURE_REVIEW.md).

# Common landing problem / 공통 착륙 문제

**공개 문헌의 Falcon 9 기반 회수 모델에서 도출한 고정 동력하강 시간을 이용한 두 유도 방식 비교.**

**Comparison of ZEM/ZEV and optimization guidance at a fixed powered-descent duration derived from a published Falcon 9-based recovery model.**

This research benchmark has an explicit thrust-model extension. It does not reconstruct an operational SpaceX landing. [Source locations](SOURCES.md).

| Item / 항목 | Value / 값 | Provenance / 성격 |
|---|---|---|
| Powered duration | 83.0886 s | GS2021 Table 6 difference; fixing it is DESIGN |
| Initial r₀ = (E,N,U) | ≈ (6997.188, 0, 56043.088) m | COMPUTED from source preceding dynamics |
| Initial v₀ | ≈ (−262.811, 0, −1101.699) m/s | COMPUTED, same propagation |
| Initial m₀ | ≈ 47554.945 kg | COMPUTED, same propagation |
| Target r, v | (0,0,0) m; (0,0,0) m/s | Source target; zero vertical speed selected within source interval |
| Terminal vertical constraint | −0.5 ≤ vᵤ ≤ 0.5 m/s | GS2021 Eq. 69; zero above is a nominal aim, not an equality constraint |
| Dry mass; Iₛₚ | 25600 kg; 282 s | GS2021 Table 5 |
| Thrust maximum | 654000 N | GS2021 Eq. 73: 5886 kN ÷ 9 |
| Thrust minimum | **0 N** | **DESIGN extension; original landing thrust is fixed full thrust** |
| g; ρ₀; H; Cᴅ; diameter | 9.80665 m/s²; 1.225 kg/m³; 7500 m; 0.75; 3.66 m | GS2021 Table 5 |
| Guidance / planned plant step | 0.1 s / 0.01 s | DESIGN; native scheduling remains integration work |

The source's powered segment starts much higher and faster than a typical low-altitude terminal-landing illustration. This follows its simplified recovery model. The nominal case is planar, embedded in 3D; perturbations can later cover all three axes.

시작 고도·속도가 큰 것은 이 문헌 모델의 특성입니다. 실제 Falcon 9 저고도 최종 연소라고 표현하지 않습니다. 예전 5 km 사례에 새 시간만 붙이지 않고, 해당 문헌의 선행 구간을 함께 적분했습니다. 반올림값은 설명용이며 계산은 공통 설정과 적분값을 사용합니다.

Let r be position, v velocity, m total mass, T thrust force and g = (0,0,−g₀). With still air:

- ṙ = v
- v̇ = g + (T + D) / m
- ṁ = −‖T‖ / (Iₛₚg₀)
- ρ = ρ₀ exp(−U/H), A = πd²/4
- D = −½ρCᴅA‖v‖v

The independent checker includes drag and variable mass. Team 4's plant must later be configured consistently; do not silently mix its default engine/atmosphere values into this case. Differences between guidance prediction and plant are model mismatch and must be logged.

The source's fixed time and fixed thrust would make propellant consumption identical for both methods. The comparison prototype therefore permits 0 ≤ ‖T‖ ≤ 654 kN. This ideal controllable force removes minimum throttle, ignition/shutdown restrictions and engine lag. A physical-engine study must add sourced limits and recheck feasibility. The saved result cannot prove that stricter problem.

원문 그대로면 시간·추력이 모두 일정해 연료량이 자동 결정됩니다. 그래서 논문 사례와 비교 확장을 구분합니다. 보고서에서 ‘실제 Merlin 스로틀 제약을 만족했다’고 쓰면 안 됩니다. 나중에 최소 스로틀이나 자세 제한을 추가하면 기존 성공 결과를 다시 검증해야 합니다.

Record errors at the common terminal epoch, actual ground crossing, minimum altitude/mass, requested/applied thrust, constraint violations, propellant and runtime. ZEM/ZEV also logs ZEM and ZEV. Research scoring uses position/velocity error norms ≤ 2 m / 2 m/s. The reference additionally allows 0.05 m ground residual and 0.005 m/s vertical-bound residual as explicit numerical-solution tolerances. These are our choices, not source or flight limits. Retain failures; compare fuel among cases reaching comparable accuracy.

The reference has a small negative terminal altitude and a small violation of the literal source vertical-speed interval. It passes the declared numerical tolerances, not an exact feasibility certificate. Step refinement separates integration error from the remaining fitted-solution residual. The nominal case is near full thrust and has little control margin; robustness is not established.

기준 해의 종말 고도와 수직속도에는 작은 잔차가 있습니다. 원문 제약을 수학적으로 정확히 만족했다고 선언하지 않습니다. 설정한 수치해 허용값 내 통과이며 실제 잔차·최초 지면 통과 시각을 그대로 기록합니다. 정상 사례에서도 추력을 거의 모두 사용하므로 불확실성에 대한 여유가 충분하다고 볼 수 없습니다.

지면에 닿았다고 위치·속도를 0으로 덮어쓰지 않습니다. 현재 저장 결과는 독립 기준 모델 확인이며, 항법 오차가 있는 폐루프 GNC 시험은 후속 작업입니다.
