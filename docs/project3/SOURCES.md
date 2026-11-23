> **WITHDRAWN / 아래 수치 기준 철회.** 56 km / 83.0886 s 및 최소 추력 0 N은 공통 기준에서 제외했습니다. 아래는 변경 이력입니다. [현재 문헌 검토](LITERATURE_REVIEW.md).

# Sources and provenance / 출처와 값의 성격

## GS2021: numerical case

Garrido, J., & Sagliano, M. (2021). *Ascent and Descent Guidance of Multistage Rockets via Pseudospectral Methods*. AIAA SciTech 2021 Forum, AIAA 2021-0859.

- [DOI](https://doi.org/10.2514/6.2021-0859)
- [DLR author repository](https://elib.dlr.de/140558/)
- [Open manuscript](https://elib.dlr.de/140558/1/Ascent_descent_guidance_for_reusable_rockets.pdf)
- Check **§IV.D, Eqs. (55)–(73), Tables 5–6, Figs. 20–25**, manuscript pp. 19–23.

Table 6 gives SPARTAN event times 220.4583 s and 303.5469 s. Their difference is **83.0886 s**. They use the recovery epoch after stage separation, not launch. Fixing that reported optimized segment duration is our comparison decision. It is not a universal or measured Falcon 9 landing-burn time.

시간은 논문 표에서 가져왔고, 이를 두 유도에 고정해 주는 것은 우리 설계입니다. 시작 상태는 원문이 정한 부스트백·무추력 구간을 재점화 시각까지 적분한 **계산값**입니다. 시간이나 시작 상태를 보간으로 정하지 않습니다.

The paper does not publish its numerical SPARTAN control history. Our saved control history is independently computed for the declared extension, not represented as a SPARTAN reproduction. Rounded event times limit reproducibility precision.

## BLACKMORE2016: physical motivation

Blackmore, L. (2016). *Autonomous Precision Landing of Space Rockets*. **The Bridge, 46**(4), 15–20. Reprinted in the National Academy of Engineering's 2017 *Frontiers of Engineering* volume.

- [Publisher-hosted chapter](https://www.nationalacademies.org/read/23659/chapter/10), especially printed pp. 37–39.

Use for divert, hardware constraints, navigation and onboard convex optimization motivation. **It provides no complete Falcon 9 state/engine/time benchmark.** Its dispersion discussion is not a universal touchdown pass/fail rule. Do not relabel numerical Mars cases from other Blackmore papers as Falcon 9 data.

교수님 권고에 따라 물리적 배경과 설계 논리의 참고문헌으로 사용합니다. 이 글에 특정 고정 착륙시간이 나온다고 인용하지 않습니다.

## CRANFIELD2025: research scoring only

Zaragoza Prous, G., Grustan-Gutierrez, E., & Felicetti, L. (2025). *A Decreasing Horizon Model Predictive Control for Landing Reusable Launch Vehicles*. Aerospace, 12(2), 111.

- [Article and DOI](https://doi.org/10.3390/aerospace12020111), **§4.2.1**.

The 2 m and 2 m/s margins inform research scoring. Euclidean error norms are our convention. These are not certified Falcon 9 safety limits. This paper supplies neither the current initial state nor the selected time.

## TEAM4: code foundation

[Pinned source](https://github.com/tiel2/RLV-Sim-2026/tree/30fa6c4696d9e8093e4029ada0976e01e1ce546e). Interfaces: `src/core/interfaces.py`, `src/core/frames.py`, `src/gnc/guidance/template.py`, `src/gnc/navigation/synthetic_eskf.py`.

Native plant/navigation behavior still needs integrated validation. The default identity navigation passes truth through; select and verify synthetic ESKF for navigation-error experiments. An ideal auxiliary mass channel must be declared.

## Withdrawn 36 s / 철회한 36초

36 s was our cubic interpolation/peak-thrust selection, not a published time. It is not active. A curve connecting endpoints cannot establish constrained landing feasibility. MPC prediction horizon PH, terminal horizon TH, and actual flight duration are different quantities.

## Design decisions / 우리 설계

`project3/config/benchmark.json` is the numerical source of truth; its `sources` map classifies parameter groups. Project decisions include fixing the sourced duration, ENU embedding, zero as the nominal vertical-speed aim within the source interval, ideal variable thrust down to zero, computational resolution, Euclidean scoring and numerical residual tolerances. They do not establish real-engine capability.

## Course assignment / 교안

The user-supplied `RSLV_GNC_Project3.pdf`, pp. 4–6, defines the course scope: analytical ZEM/ZEV, constrained fixed-time powered-descent optimization, estimated-state input and common verification. It is an assignment requirement, not a source of Falcon 9 vehicle/time parameters. The supplied document is not redistributed here.
