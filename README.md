# Team B · Project 3

CRS-11 공개 비행자료와 Falcon 9 공개 사양을 이용해 **ZEM/ZEV와 최적화 유도**를 같은 조건에서 비교합니다.
Compare **ZEM/ZEV and optimization-based guidance** using one Team 4 simulator/navigation foundation.

| Read first / 먼저 볼 것 | Content / 내용 |
|---|---|
| [Problem](docs/project3/PROBLEM.md) | 시작·종말 상태, 33초의 근거, 공통 제약 / boundaries, time basis and constraints |
| [Sources](docs/project3/SOURCES.md) | 공개자료·계산값·설계 가정 구분 / evidence versus adopted assumptions |
| [Workflow & roles](docs/project3/DEVELOPMENT.md) | 4명별 작업과 결과물, 진행 순서 / owners, deliverables and order |
| [Interface](docs/project3/INTERFACES.md) | 유도 입력·출력, 좌표계·단위·시각 / guidance contract |
| [Code guide](docs/project3/CODE.md) | 파일별 역할과 실행 방법 / code map and commands |

**Stage 1–2 supplied:** shared configuration, typed contracts, Team 4 adapters, saved offline feasibility check.
**Next:** implement both guidance laws and integrate the common Team 4 plant/sensors/navigation. The algorithm entry points intentionally raise `NotImplementedError`.

33 s comes from the dataset's landing-event annotations. It is a **project-fixed comparison time**, not a published fuel-optimal burn time. Mass and other unpublished flight quantities are declared modelling assumptions.

![Saved offline check](artifacts/project3/reference_check.png)

The figure verifies the **3-DOF research model**, not a complete native GNC landing or an exact flight reconstruction.
The saved [summary](artifacts/project3/reference_summary.json) and [CSV](artifacts/project3/reference_rollout.csv) can be reviewed without running examples.

Optional replay from the repository root; Python 3.10+, no extra packages:

```console
python -m project3 audit
python -m project3 verify
python -m unittest discover -s project3/tests -v
```

Team 4 foundation: [tiel2/RLV-Sim-2026](https://github.com/tiel2/RLV-Sim-2026), commit `30fa6c4696d9e8093e4029ada0976e01e1ce546e`.
Its C++ plant and Python GNC are retained. Project 3 settings are in [one configuration](project3/config/benchmark.json); original Team 4 defaults are separate.
