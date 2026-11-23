> **Benchmark pending / 공통 수치 사례 미확정.** 인터페이스 개발은 가능하지만 83.0886 s 기준 성능 비교는 중단했습니다. 압력에 따른 추력 한계 연결도 새 기준과 함께 검토해야 합니다. [현재 문헌 검토](LITERATURE_REVIEW.md).

# Team B handoff / 4명 개발 분담

The pinned Team 4 foundation, common problem/configuration, typed interfaces, checked frame adapter and independent reference checker are provided. The two laws raise `NotImplementedError`. Full native simulator/navigation integration and closed-loop trials remain later work. The offline reference is not a completed optimization-guidance submission.

각자 예제를 다시 돌리는 대신 README와 저장 보고서를 먼저 읽으면 됩니다. 공통 계약을 기준으로 다음 작업을 병행합니다.

| Owner | Work / 구체적 작업 | Deliverable / 결과물 |
|---|---|---|
| Anand | Implement `project3/optimization.py`; inspect Team 4 `solve_pdg`; retain common time/constraints; document prediction model, objective, infeasibility and relaxation checks. / 최적화 정식화·명령 생성 | Working law, formulation, force/state plots, constraints and runtime results |
| Kwanwoo | Implement `project3/zem_zev.py`; derive ZEM/ZEV and gravity compensation; handle near-zero τ and declared saturation; log raw/applied commands. / 해석 유도·종말 시각 처리 | Working law, ZEM/ZEV histories and nominal targeting results |
| Jaehyun | Own `team4_adapter.py`; configure native plant from common parameters; document attitude/actuator assumptions; select synthetic ESKF and verify clock/mass channels. / 시뮬레이터·센서·항법 연결 | Shared method-switching runner, navigation truth/estimate plots, model-difference record |
| Phillipp | Own common evaluator; pair random seeds; retain failures; test initial dispersions, navigation error and model mismatch. / 공통 지표·실험·보고서 | CSV/JSON logs, comparison plots/tables, reproducible scenarios and report figures |

1. Read the problem and its **ideal-throttle limitation** together. / 비교 대상과 가정을 먼저 맞춥니다.
2. Implement both laws against the same contract while connecting Team 4 and preparing scoring. / 네 작업을 병행합니다.
3. Check the common 3-DOF problem, then use the **same Team 4 plant and navigation** for both methods. / 동일 환경으로 통합합니다.
4. Compare nominal accuracy, constraints, fuel and runtime before uncertainty tests. / 정상 사례부터 비교합니다.
5. Run paired uncertainty cases. Source their ranges or mark them as stress-test designs. Explain failures. / 불확실성 시험과 보고서를 완성합니다.

Changes to the common configuration require a documented rationale and regenerated evidence; do not hide constants inside a guidance law.

**Why Team 4:** separate plant/navigation/guidance/control seams allow guidance replacement without merging several simulators. Its native C++ core and Python guidance coexist. Choosing its architecture does not validate its old vehicle constants as Falcon 9 flight data.

**팀4 선정 이유:** 기능 사이의 연결 지점이 있어 시뮬레이터·항법을 하나로 유지하며 유도만 바꾸기 좋습니다. 다른 팀의 좋은 실험 구성은 이후 공통 평가기에 옮길 수 있습니다. 선정 이유는 통합 편의성이며 예전 임의 파라미터까지 정답으로 취급하지 않습니다.
