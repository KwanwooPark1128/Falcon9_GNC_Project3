# Workflow and roles / 워크플로우와 역할

## 한국어

**Team 4를 쓰는 이유:** 로켓 운동을 계산하는 부분, 가상 센서·항법, 유도, 자세 제어가 나뉘어 있어 유도만 바꾸기 좋습니다. C++ 동역학과 Python GNC를 함께 사용합니다. 다른 팀 시뮬레이터를 합치지 않고 같은 로켓·항법으로 두 유도를 비교합니다. 다른 팀의 실험 아이디어는 이후 공통 평가기에 옮깁니다.

**현재 준비된 것:** 문제 정의·출처·공통 파라미터·유도 입출력·좌표 변환·Team 4 파라미터 매핑·저장된 3-DOF 실현 가능성 검증. 팀원은 README의 그림과 저장 결과부터 보면 됩니다. 각자 기존 예제를 반복 실행할 필요는 없습니다.

### 순서

| 단계 | 구체적으로 할 일 | 완료 판단과 결과물 |
|---|---|---|
| 1. 공통 문제 고정 | PROBLEM/SOURCES와 benchmark.json 확인 | 같은 시작 상태·33초·목표·양의 최소 추력 사용. 준비 완료 |
| 2. 연결 규약 고정 | Estimate → GuidanceCommand; ENU/SI/공통 시계 사용 | 타입·좌표·시각 검사 및 기준 해 독립 적분. 준비 완료 |
| 3. 네 작업 병행 | 아래 개인 담당 구현; 기존 자세 제어는 공통 사용 | 두 유도 모듈, Team 4 실행기, 공통 평가기 |
| 4. 정상 사례 통합 | 같은 센서·항법·구동기로 유도 선택만 변경 | 위치·속도·추력·연료·계산시간 비교. 실패도 기록 |
| 5. 불확실성 비교 | 초기 위치·속도, 항법 오차, 질량·추력·항력 불일치 | 같은 난수 시드의 쌍별 실험; 범위의 출처 또는 시험용 가정 표시 |
| 6. 보고서·발표 | 알고리즘 수식, 제한, 실패 원인과 개선 제안 | 공통 표·그래프, 재현 명령, 12–15분 발표 |

### 4명 역할

| 담당 | 직접 할 일 | 만들 결과물 |
|---|---|---|
| **Kwanwoo — ZEM/ZEV** | project3/zem_zev.py 구현. 추정 위치·속도와 τ로 ZEM/ZEV 계산, 중력 보상, 추력 하한·상한·기울기 처리, 종말 가드 | 작동하는 유도 클래스, 수식 설명, ZEM/ZEV 및 요청·적용 추력 그래프, 정상 사례 결과 |
| **Anand — 최적화 유도** | project3/optimization.py 구현. Team 4 solve_pdg 검토, 33초 종말 조건과 같은 제약으로 정식화, 재계획·실패 처리 | 목적함수·제약 설명, 온라인 유도 클래스, 해 상태·제약 잔차·계산시간 기록 |
| **Jaehyun — 시뮬레이터·항법 통합** | team4_config.py/adapter.py를 이용한 공통 실행기 작성. synthetic_eskf 선택, 공통 파라미터 적용, 두 유도 교체, 요청 힘과 실제 힘 차이 검사 | 한 실행기에서 방법 선택, 공통 실행 설정, 항법 추정/실제값 비교, 모델 차이 설명 |
| **Phillipp — 평가·실험·보고서** | 공통 로그·평가기 구성. 정확도·연료·제약 위반·계산시간 계산, 같은 조건/시드로 반복 시험, 실패 포함 | CSV/JSON, 비교 표·그래프, 불확실성 실험 설정, 보고서와 발표 그림 취합 |

최적화 담당과 ZEM/ZEV 담당은 서로의 구현을 기다리지 않습니다. Jaehyun은 더미 명령으로 연결을 점검하고, Phillipp은 저장된 reference_rollout.csv로 로그 처리 형식을 먼저 만듭니다. 두 유도가 들어오면 같은 실행기에서 비교합니다.

기준 해는 오프라인 **문제 실현 가능성 확인용**입니다. Anand의 온라인 유도 구현이나 Team 4 전체 폐루프 통합이 끝났다는 뜻은 아닙니다.
공통 JSON을 바꾸면 변경 이유와 출처를 함께 수정하고 기준 결과를 다시 생성합니다. 알고리즘 내부에 서로 다른 기체 상수를 숨겨 넣지 않습니다.

## English

**Why Team 4:** its plant, sensors/navigation, guidance and attitude control have clear interfaces. Native C++ dynamics coexist with Python GNC. Replacing guidance while retaining one vehicle and one navigation system makes the comparison manageable. Import other teams' independent experiment ideas into the common evaluator later.

**Already supplied:** sourced problem definition, shared parameters, typed guidance contract, frame adapter, Team 4 parameter mapping and a saved independently checked 3-DOF feasibility witness. Start with the README figure and saved outputs; repeating legacy examples is unnecessary.

### Order

1. **Freeze the problem — supplied.** Adopt the documented initial state, target, 33 s epoch and positive engine floor.
2. **Freeze interfaces — supplied.** Use Estimate → GuidanceCommand, ENU, SI and one clock; inspect saved contract/replay checks.
3. **Develop four parts in parallel.** Both laws, common Team 4 runner, and evaluator.
4. **Integrate nominal runs.** Switch only the guidance law; compare errors, thrust, fuel, runtime and failures.
5. **Test uncertainties.** Pair initial-state dispersions, navigation errors and model mismatch with identical seeds. Source each range or label it as an experiment design.
6. **Write and present.** Explain formulation, derivations, results, limitations, likely failure modes and redesign; prepare a 12–15 minute presentation.

### Owners and deliverables

| Owner | Specific work | Deliverables |
|---|---|---|
| **Kwanwoo — ZEM/ZEV** | Implement zem_zev.py; ZEM/ZEV, gravity compensation, common force/cone limits and terminal guard | Working class, derivation, ZEM/ZEV and force histories, nominal results |
| **Anand — optimization** | Implement optimization.py; inspect Team 4 solve_pdg, enforce common fixed epoch/constraints, replan and report infeasibility | Formulation, online guidance, solver/residual/runtime logs |
| **Jaehyun — integration** | Use team4_config.py and adapter.py; build one method-selecting runner with synthetic_eskf and common plant/control; check requested versus applied force | Runner/configuration, navigation truth/estimate plots, documented model differences |
| **Phillipp — evaluation** | Build common logging/scoring; paired uncertainty runs; retain failures; assemble comparison | CSV/JSON, tables/figures, experiment definitions, report/presentation figures |

The law developers work independently. Jaehyun can check connections with a dummy law; Phillipp can develop log processing from the saved reference CSV. The offline witness does not replace online optimization or certify native integration.
