# Final landing burn: corrected literature review / 최종 착륙 연소 문헌 재검토

Reviewed 2026-11-23. **No replacement fixed-time benchmark is approved yet.**

## 결론과 철회 범위

우리가 비교할 구간은 **최종 착륙용 엔진 점화부터 접지 직전까지**이다. 부스트백, 재진입 연소, 그 뒤의 무추력 하강은 비교 구간에서 제외한다. 점화 직전 상태를 두 유도의 동일한 시작 상태로 사용해야 한다.

기존 GS2021 전파 결과의 시작 고도 약 56 km, 하강 속력 약 1.1 km/s, 지속시간 83.0886 s는 이 범위의 실제 Falcon 9 최종 착륙 연소를 대표하지 않는다. 이 숫자가 논문 사건 시각의 차이라는 사실만으로 구간 적합성이 입증되지는 않는다. **이 사례와 최소 추력 0 N 확장을 공통 기준에서 철회했다.** 기존 결과는 `artifacts/project3/withdrawn_gs2021/`에 보존하며 새로운 유도의 성능 증거로 사용하지 않는다.

## 1. 실제 Falcon 9의 구간을 판단할 근거: KIM_RYU2021

김현준·유철성 (2021), 「스페이스X사의 팔컨 9 비행데이터 분석」, 한국항공우주학회지 49(12), 997–1010. 연구진 소속: 한국항공우주연구원.

- [논문 원문, 학회](https://journal2.ksas.or.kr/UPFILE/PUBLICATION_FILE/J2021049/491205.pdf)
- [DOI](https://doi.org/10.5139/JKSAS.2021.49.12.997)
- 확인 위치: **§2.3.5, 인쇄면 1007–1008, Fig. 22**.

저자들이 공개 비행자료를 분석한 결과, 착륙 점화는 대략 **고도 1.5–5 km**, **속력 200–350 m/s**, **마하수 0.75–1**에서 이루어진다. 여기서 속력은 수직 속도 성분과 구분해야 한다. 이 자료에서 Starlink 임무는 비교적 낮은 약 1.5–2 km에 분포한다. 이는 관측된 여러 임무의 범위이며, 모든 Falcon 9 임무에 적용되는 점화 규칙이나 SpaceX가 공개한 요구조건이 아니다.

이 논문은 최종 연소 구간의 적합성을 판단하는 근거로 유용하지만, 하나의 특정 사례에 대한 정확한 3차원 점화 상태·질량·최적 연소시간을 모두 표로 제공하지는 않는다. 범위의 중간값을 골라 '논문 벤치마크'라고 부르면 안 된다.

## 2. 최종 착륙 유도 연구의 우선 후보: JUNG2024

Jung, K.-W., Lee, S.-D., Jung, C.-G., & Lee, C.-H. (2024), *Model Predictive Guidance for Fuel-Optimal Landing of Reusable Launch Vehicles*, arXiv:2405.01264v1.

- [공개 PDF](https://arxiv.org/pdf/2405.01264v1)
- [서지·판본 확인](https://arxiv.org/abs/2405.01264)
- 관련 학술지판: *Optimal Landing Guidance of Reusable Launch Vehicles With Dual-convex Optimization*, IJ Control, Automation, and Systems 23, 2198–2218 (2025), [DOI](https://doi.org/10.1007/s12555-024-0628-3).
- 아래 수치와 표 번호는 **직접 확인한 arXiv PDF v1** 기준이다. HTML 변환본은 표 번호가 다를 수 있다. 학술지판의 동일 수치라고 확인 없이 단정하지 않는다.

선정 이유: §V.A는 **Falcon 9 1단과 유사한 기체**, **착륙용 엔진 1개**, 점화 전 RCS·핀과 점화 후 TVC를 명시한다. 논문 자체가 최종 착륙을 위한 연료 최적 궤적을 만들며, §V.B/Fig. 8에서 GPOPS-II 결과와 비교한다. 56 km 회수 사례보다 비행 단계와 물리적 제약이 우리 과제에 가깝다. 다만 실제 Falcon 9 비행자료를 그대로 재현한 사례는 아니다.

| 확인 항목 | 원문 수치 | 해석과 주의 |
|---|---|---|
| 착륙용 엔진 수 | 1 | §V.A |
| 질량 m₀ | 36,079 kg | PDF Table 1. 점화 전 무추력 하강에서 질량 일정 가정 |
| Iₛₚ | 282 s | PDF Table 1 |
| 표의 추력 한계 | Tₘᵢₙ = 419 kN, Tₘₐₓ = 816 kN | PDF Table 1. 아래 압력 보정식과 함께 사용 |
| 노즐 출구 면적 Aₑ | 0.6648 m² | PDF Table 1 |
| 계획 단계 추력 여유 μₜ | 0.05 | PDF Table 2, Eq. (13) |
| IC 1의 점화 전 위치, NED | (−700, −700, −6000) m | PDF Table 4. **점화 순간의 상태가 아님** |
| IC 2의 점화 전 위치, NED | (−780, −590, −6000) m | PDF Table 4 |
| 점화 전 속도, NED | (58.8, 58.8, 391) m/s | PDF Table 4. 두 IC에 공통 |
| 목표 위치·속도 | r(tₑ) = 0, v(tₑ) = 0 | Eq. (9)의 종말 조건. 여기서 tₑ는 종말 시각 |
| IC 2 비교의 최적 점화 지연 | 3.88 s | §V.B, PDF p.26. **총 연소시간이 아님** |
| 정확한 최종 연소시간 | 미확인 | 최적화 변수이며 공개 본문에서 정확한 수치를 찾지 못함. 그래프 끝점 판독을 정확한 논문값으로 쓰지 않음 |
| 정확한 점화 순간 3차원 상태 | 미확보 | Eq. (8)의 하강 전파/근사 계수가 필요. 6 km 초기 상태를 점화 상태로 바꿔 부르지 않음 |

### 최소 추력의 의미

논문 Eq. (13)의 계획 단계 한계는 다음과 같다. F는 기체에 실제 작용하는 추력 벡터, p(h)는 고도 h에서의 대기압이다.

**419,000 × 1.05 − p(h)Aₑ ≤ ‖F‖ ≤ 816,000 × 0.95 − p(h)Aₑ  [N]**

추적 단계 Eq. (22)는 계획 단계의 5% 여유를 제외한 한계를 사용한다.

**419,000 − p(h)Aₑ ≤ ‖F‖ ≤ 816,000 − p(h)Aₑ  [N]**

따라서 표의 419 kN을 해수면 순추력 하한으로 바로 넣으면 원문과 달라진다. Eq. (2)의 질량 감소도 ‖F‖ + p(h)Aₑ를 사용하므로 같은 기준으로 구현해야 한다. 419 kN을 현재 Merlin의 SpaceX 공식 최소 추력이라고 주장하지 않는다.

## 3. SpaceX 공식 사양을 통한 외부 점검: SPACEX2025

SpaceX (2025-05-09), *Falcon User's Guide*, **Table 2-1, 인쇄면 9, PDF 20번째 페이지**.

- [SpaceX 공식 PDF](https://www.spacex.com/assets/media/falcon-users-guide-2025-05-09.pdf)
- M1D의 해수면 스로틀 범위: **108,300–190,000 lbf**.
- 1 lbf = 4.4482216152605 N으로 환산하면 **약 481.742–845.162 kN**, 즉 **57–100%**.

이는 공개된 엔진의 스로틀 능력이며 특정 임무에서 사용한 착륙 추력 이력이나 최소 운용값을 뜻하지 않는다. 착륙에 사용하는 엔진이 1개인 경우 이 1개 엔진의 한계를 검토해야 하며 1단 전체 9개 엔진의 합을 적용하지 않는다.

이 수치는 JUNG2024의 419–816 kN 및 압력 보정 관례와 별도이다. 서로 다른 판본·모델의 사양을 말없이 섞지 않는다. 공식 사양에 맞춰 한계를 바꾼 경우 **새로운 프로젝트 수정 사례**이며 그 한계로 시간과 도달 가능성을 다시 계산해야 한다. 착륙 전 연속 연소 비교에서 0부터 최소 추력까지를 임의로 허용하지 않는다. 점화 전 엔진 꺼짐과 접지 시 종료는 별도의 상태 전환이다.

## 4. 추가 후보를 확정하지 않은 이유

- Jeong et al. (2026), [CEAS-GNC-2026-035](https://eurognc.ceas.org/archive/EuroGNC2026/pdf/CEAS-GNC-2026-035.pdf), §2/Fig. 2는 최적 궤적에서 LB를 74–119 s로 표시한다. 차이는 45 s이다. 그러나 본문에서 LB 점화의 전체 수치 상태와 양의 최소 스로틀 한계를 함께 확보하지 못했다. **45 s를 새 공통값으로 채택하지 않는다.**
- Jang et al. (2026), [CEAS-GNC-2026-032](https://eurognc.ceas.org/archive/EuroGNC2026/pdf/CEAS-GNC-2026-032.pdf)는 최종 착륙과 52% 최소 스로틀을 명시하지만, 본문에서 Falcon 9 기체 사례임을 확인하지 못했다. Falcon 9 기준으로 바꿔 부르지 않는다.
- Yang et al. (2025), [저자 기관 원고](https://ira.lib.polyu.edu.hk/bitstream/10397/115753/1/Yang_Biased_Proportional_Navigation.pdf), §VI는 26,000 kg, 160–400 kN 기체를 사용한다. Falcon 9가 서론에 등장한다는 이유로 이 수치 사례를 Falcon 9로 채택하지 않는다.
- Blackmore의 *Autonomous Precision Landing of Space Rockets*는 유도·제약조건의 배경 설명용이다. 이 자료에서 완결된 Falcon 9 수치 사례나 고정 연소시간을 가져왔다고 주장하지 않는다.

## 5. 아직 필요한 근거와 코드 상태

사용자가 선택한 원칙은 **Falcon 9 기반을 유지하고 문헌의 최적 연소시간을 공통 고정값으로 채택**하는 것이다. 그 원칙을 충족하는 완결된 숫자 묶음은 이번 재검토에서 아직 확보하지 못했다.

JUNG2024를 공통 기준으로 확정하려면 동일 IC·모델에 대한 점화 순간 상태와 정확한 최적 연소시간, 공력·대기 모델 자료를 추가로 확보해야 한다. 공개 자료로 재계산한다면 결과는 **우리의 수치 재현값**으로 표시하고, 논문에 인쇄된 시간이라고 부르면 안 된다. 현재는 새 시간을 임의로 넣지 않았다.

- Team 4 원본, 좌표 변환, 유도 인터페이스는 유지했다.
- 기본 설정은 `pending_literature_case`이며 시작 상태와 종말 시각은 `null`이다.
- `audit`은 미완료 상태와 필요한 근거를 보여준다.
- `verify`와 기준 궤적 생성은 승인되지 않은 사례를 사용하지 못하도록 중단한다. 이 중단은 문헌에 맞는 성공 궤적을 확보했다는 뜻이 아니다.
- ZEM/ZEV 및 최적화 유도의 인터페이스 개발은 가능하나 공통 사례의 착륙 성능 비교는 아직 준비되지 않았다.

## English handoff

The common comparison covers final landing-engine ignition to touchdown, excluding boostback, entry burn and unpowered descent. The former 56 km / 83.0886 s case and its zero-thrust-floor extension are withdrawn.

Kim and Ryu (2021), §2.3.5/Fig. 22, analyze actual Falcon 9 flight data and report approximate landing-ignition ranges of 1.5–5 km and 200–350 m/s. These are observed ranges across missions, not one complete numerical benchmark.

Jung et al., arXiv:2405.01264v1, is the preferred research candidate because it explicitly models a Falcon-9-like first stage landing on one engine, with nonzero thrust limits and GPOPS-II comparison. The PDF gives table bounds of 419–816 kN, nozzle area 0.6648 m², mass 36,079 kg and Iₛₚ = 282 s. Ambient-pressure corrections and the separate planning margin must be preserved. Its 6 km initial conditions precede ignition; 3.88 s is the IC 2 ignition delay, not the burn duration. An exact published burn duration and complete ignition state have not been established.

SpaceX's 2025 guide independently lists a sea-level M1D throttle capability of 108,300–190,000 lbf (about 481.742–845.162 kN). This is not interchangeable with Jung's model convention or a measured landing thrust history. Updating a research case to these specifications requires a new feasibility calculation.

No replacement time or flight-ready benchmark is claimed. The shared interfaces remain available; default performance verification is disabled until the provenance gaps are resolved.
