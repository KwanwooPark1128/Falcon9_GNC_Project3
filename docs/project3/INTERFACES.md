> **Benchmark pending / 공통 수치 사례 미확정.** 인터페이스 개발은 가능하지만 83.0886 s 기준 성능 비교는 중단했습니다. 압력에 따른 추력 한계 연결도 새 기준과 함께 검토해야 합니다. [현재 문헌 검토](LITERATURE_REVIEW.md).

# Common interface / 공통 입력·출력

Both developers implement `Guidance` in `project3/contracts.py`:

```python
guidance.initialize(problem)
command = guidance.update(estimate)
```

`Estimate` contains navigation time, estimated position/velocity and auxiliary estimated mass. `LandingProblem` supplies target, absolute terminal epoch, gravity, thrust bounds and source IDs. `GuidanceCommand.thrust_enu_n` is inertial thrust FORCE in N. It is not net acceleration, throttle or body force.

`LandingProblem.terminal_vertical_speed_bounds_mps` supplies the source's permitted interval. Use it as the vertical terminal constraint; zero velocity is the nominal aim. The evaluator reports the signed final speed, literal-bound violation and numerical tolerance separately.

유도는 추정값만 받습니다. 추력 가속도 aₜ를 계산했다면 T = m̂aₜ로 출력합니다. 실제 운동 가속도에는 중력·공력이 별도로 더해집니다. 중력을 두 번 보상하지 않습니다.

| Quantity / 변수 | Convention / 약속 |
|---|---|
| r, v, T | Right-handed local ENU; target origin; up positive |
| Plane alignment | DESIGN: source downrange = local East; North = 0 nominally; no measured geographic heading |
| Units | m, s, kg, N, m/s²; angles rad in interfaces |
| Episode clock | Landing ignition = 0; paper recovery clock is a documented offset |
| Terminal epoch | tₑ = 83.0886 s, fixed throughout one episode |
| Time to go | τ = tₑ − t; never reset at an update |
| Mass | Auxiliary estimate; identify ideal mass channels explicitly |
| Saturation | Log requested/applied forces separately; never silently hide clipping |

At t ≥ tₑ, stop and report terminal/overrun status. Do not extend the epoch or divide by zero. Each law owns a visible terminal guard. Shorten the last update/integration interval to reach the exact terminal epoch.

Team 4 uses NED. `frames.py` maps (N,E,D) → (E,N,−D), inversely (E,N,U) → (N,E,−U). This is a proper rotation preserving cross products. A vertical sign flip without swapping horizontal axes would be a reflection.

`team4_adapter.py` wraps the existing `(x_hat,t,memory) → (thrust_ned,memory)` seam. Pass navigation output, never `PlantState`; timestamps must agree. It does not convert quaternions, replace attitude control or configure the native plant. Team 4's scalar-first body-to-NED quaternion remains its convention.

팀4의 실제 자세 제어·엔진 연결은 다음 통합 단계에서 확인합니다. 기존 틸트 제한 등이 명령을 바꾸면 반드시 기록합니다. 원문 병진 모델에 없는 초기 자세·엔진 지연 값을 문헌값처럼 채우지 않습니다.

At each update log t, r̂, v̂, m̂, target, τ, requested/applied force, status and compute time. Truth may be logged separately by the evaluator, never supplied to guidance. Store configuration hash, method version, source IDs, seed and solver status. Both methods share initial states, disturbances, navigation, timing and actuators.
